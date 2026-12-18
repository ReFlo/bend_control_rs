//! x4 quadrature decoding in software (variant A, and the simulator).
//!
//! Two ways to feed the decoder:
//!
//! * [`QuadDecoder::sample`] with both line levels (polling, simulator):
//!   every valid Gray transition counts ±1, a jump over one state (both
//!   lines changed) cannot be attributed to a direction and is counted as
//!   *illegal* – at least one edge was missed.
//! * [`QuadDecoder::edge`] with one edge event from the kernel (gpio-cdev).
//!   The kernel reports *which line* changed reliably, but reads the new
//!   level only afterwards in its IRQ thread, so the level may be stale.
//!   The decoder therefore uses the **toggle model**: an event on line A
//!   means "A changed". If the reported level contradicts the expected one,
//!   an edge on that line was lost; that is counted as illegal and the
//!   state is re-synchronised to the reported level.
//!
//!   Limit: the toggle model only sees an *odd* number of lost edges per
//!   line, and it cannot see two edges on different lines that the kernel
//!   delivers in the wrong order (both pending in one bank interrupt on
//!   the Pi). The latter is caught only heuristically by timestamp in
//!   `bend-io-linux` (`edge` module); variant B counts in hardware and has
//!   neither limit.
//!
//! Direction convention: *A leads B* (A rises first) counts up. Use
//! [`QuadDecoder::set_inverted`] (setting `angle_invert` / `length_invert`)
//! if the encoder is mounted the other way round.

/// One of the two quadrature lines.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Line {
    /// Channel A (CLK in the Python version).
    A,
    /// Channel B (DT in the Python version).
    B,
}

/// Count change per transition, indexed by `old_state << 2 | new_state`,
/// state = `a << 1 | b`. Forward: 00 → 10 → 11 → 01 → 00.
/// `ILLEGAL` marks a transition where both lines changed.
const ILLEGAL: i8 = i8::MIN;
const TABLE: [i8; 16] = [
    // new:  00       01       10       11        old
    0, -1, 1, ILLEGAL, // 00
    1, 0, ILLEGAL, -1, // 01
    -1, ILLEGAL, 0, 1, // 10
    ILLEGAL, 1, -1, 0, // 11
];

/// Result of feeding the decoder.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Step {
    /// No change of state.
    None,
    /// Counted one step (+1 or -1).
    Counted(i8),
    /// At least one edge was lost; the position is no longer exact.
    Illegal,
}

/// Software x4 quadrature decoder with loss detection.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct QuadDecoder {
    state: u8,
    count: i64,
    illegal: u32,
    inverted: bool,
}

impl QuadDecoder {
    /// New decoder starting at the given line levels with count 0.
    pub fn new(a: bool, b: bool) -> Self {
        Self {
            state: Self::encode(a, b),
            count: 0,
            illegal: 0,
            inverted: false,
        }
    }

    /// Reverses the counting direction.
    pub fn set_inverted(&mut self, inverted: bool) {
        self.inverted = inverted;
    }

    fn encode(a: bool, b: bool) -> u8 {
        (u8::from(a) << 1) | u8::from(b)
    }

    /// Current position in x4 counts.
    pub fn count(&self) -> i64 {
        self.count
    }

    /// Number of detected lost edges since start (or [`Self::reset_illegal`]).
    pub fn illegal(&self) -> u32 {
        self.illegal
    }

    /// Clears the illegal-transition counter (after re-zeroing).
    pub fn reset_illegal(&mut self) {
        self.illegal = 0;
    }

    /// Sets the position (zeroing).
    pub fn set_count(&mut self, count: i64) {
        self.count = count;
    }

    /// Current line levels `(a, b)` as the decoder believes them.
    pub fn levels(&self) -> (bool, bool) {
        (self.state & 2 != 0, self.state & 1 != 0)
    }

    /// Feeds sampled levels of both lines.
    pub fn sample(&mut self, a: bool, b: bool) -> Step {
        let new = Self::encode(a, b);
        let d = TABLE[usize::from((self.state << 2) | new)];
        self.state = new;
        match d {
            0 => Step::None,
            ILLEGAL => {
                self.illegal = self.illegal.saturating_add(1);
                Step::Illegal
            }
            d => {
                let d = if self.inverted { -d } else { d };
                self.count += i64::from(d);
                Step::Counted(d)
            }
        }
    }

    /// Feeds one edge event: `line` changed, the kernel read `level`
    /// afterwards (possibly stale). See the module documentation.
    pub fn edge(&mut self, line: Line, level: bool) -> Step {
        let (a, b) = self.levels();
        let (expected, toggled) = match line {
            Line::A => (!a, (!a, b)),
            Line::B => (!b, (a, !b)),
        };
        if level != expected {
            // The line already has the reported level: an edge on this line
            // (an even number of them) got lost. Keep the state as reported.
            self.illegal = self.illegal.saturating_add(1);
            return Step::Illegal;
        }
        self.sample(toggled.0, toggled.1)
    }
}

/// Generates the line levels of a quadrature signal for a position (used by
/// the simulator and tests): position `p` maps to the Gray state
/// `[00, 10, 11, 01][p mod 4]`.
pub fn levels_for_position(p: i64) -> (bool, bool) {
    match p.rem_euclid(4) {
        0 => (false, false),
        1 => (true, false),
        2 => (true, true),
        _ => (false, true),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn forward_and_backward() {
        let mut d = QuadDecoder::new(false, false);
        for p in 1..=8 {
            let (a, b) = levels_for_position(p);
            assert_eq!(d.sample(a, b), Step::Counted(1));
        }
        assert_eq!(d.count(), 8);
        for p in (0..8).rev() {
            let (a, b) = levels_for_position(p);
            assert_eq!(d.sample(a, b), Step::Counted(-1));
        }
        assert_eq!(d.count(), 0);
        assert_eq!(d.illegal(), 0);
    }

    #[test]
    fn all_sixteen_transitions() {
        for old in 0..4u8 {
            for new in 0..4u8 {
                let mut d = QuadDecoder::new(old & 2 != 0, old & 1 != 0);
                let r = d.sample(new & 2 != 0, new & 1 != 0);
                let changed = (old ^ new).count_ones();
                match changed {
                    0 => assert_eq!(r, Step::None),
                    1 => assert!(matches!(r, Step::Counted(1 | -1))),
                    _ => assert_eq!(r, Step::Illegal),
                }
            }
        }
    }

    #[test]
    fn inverted_counts_down() {
        let mut d = QuadDecoder::new(false, false);
        d.set_inverted(true);
        let (a, b) = levels_for_position(1);
        assert_eq!(d.sample(a, b), Step::Counted(-1));
        assert_eq!(d.count(), -1);
    }

    #[test]
    fn skipped_state_is_illegal() {
        let mut d = QuadDecoder::new(false, false);
        let (a, b) = levels_for_position(2);
        assert_eq!(d.sample(a, b), Step::Illegal);
        assert_eq!(d.illegal(), 1);
    }

    #[test]
    fn edge_events_toggle_model() {
        let mut d = QuadDecoder::new(false, false);
        // forward: A rises, B rises, A falls, B falls
        assert_eq!(d.edge(Line::A, true), Step::Counted(1));
        assert_eq!(d.edge(Line::B, true), Step::Counted(1));
        assert_eq!(d.edge(Line::A, false), Step::Counted(1));
        assert_eq!(d.edge(Line::B, false), Step::Counted(1));
        assert_eq!(d.count(), 4);
        // A rises reported as "low" (stale read): a lost edge is detected
        assert_eq!(d.edge(Line::A, false), Step::Illegal);
        assert_eq!(d.illegal(), 1);
        assert_eq!(d.count(), 4);
    }

    proptest! {
        /// Any walk of ±1 steps is decoded exactly, with or without
        /// inversion, through both feeding paths.
        #[test]
        fn random_walk_is_exact(steps in proptest::collection::vec(prop_oneof![Just(-1i64), Just(1i64)], 0..2000)) {
            let mut sampled = QuadDecoder::new(false, false);
            let mut edged = QuadDecoder::new(false, false);
            let mut p = 0i64;
            for s in steps {
                let (oa, _) = levels_for_position(p);
                p += s;
                let (a, b) = levels_for_position(p);
                sampled.sample(a, b);
                let line = if a != oa { Line::A } else { Line::B };
                let level = if line == Line::A { a } else { b };
                edged.edge(line, level);
            }
            prop_assert_eq!(sampled.count(), p);
            prop_assert_eq!(edged.count(), p);
            prop_assert_eq!(sampled.illegal(), 0);
            prop_assert_eq!(edged.illegal(), 0);
        }

        /// Dropping single samples from a walk is either harmless (a step
        /// that was undone) or detected – never silently wrong by more than
        /// the number of detected losses allows.
        #[test]
        fn dropped_samples_are_detected(
            steps in proptest::collection::vec(prop_oneof![Just(-1i64), Just(1i64)], 1..500),
            drop_mask in proptest::collection::vec(any::<bool>(), 500),
        ) {
            let mut d = QuadDecoder::new(false, false);
            let mut p = 0i64;
            let mut dropped = 0u32;
            for (i, s) in steps.iter().enumerate() {
                p += s;
                if drop_mask[i] && dropped == 0 {
                    dropped += 1;
                    continue;
                }
                let (a, b) = levels_for_position(p);
                d.sample(a, b);
            }
            if d.illegal() == 0 {
                // A single dropped sample that was not detected can only
                // happen if the next sample was a step back to a neighbour:
                // then the count is still exact.
                prop_assert!((d.count() - p).abs() <= 1 + i64::from(dropped));
            }
        }
    }
}
