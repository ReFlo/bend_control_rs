//! Extending a wrapping hardware counter to a 64-bit position.
//!
//! The STM32 timers in encoder mode count in 16 bit. As long as the counter
//! is read more often than every 32 767 counts, the signed difference
//! between two reads is the exact movement.

/// Extends a 16-bit wrapping counter to `i64`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Unwrap16 {
    last: u16,
    position: i64,
}

impl Unwrap16 {
    /// Starts at position 0 with the current raw counter value.
    pub const fn new(raw: u16) -> Self {
        Self {
            last: raw,
            position: 0,
        }
    }

    /// Feeds a new raw counter value and returns the position.
    pub fn update(&mut self, raw: u16) -> i64 {
        let delta = raw.wrapping_sub(self.last) as i16;
        self.last = raw;
        self.position += i64::from(delta);
        self.position
    }

    /// Current position.
    pub const fn position(&self) -> i64 {
        self.position
    }

    /// Sets the position, keeping the raw reference (zeroing).
    pub fn set_position(&mut self, position: i64) {
        self.position = position;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn wraps_forward_and_backward() {
        let mut u = Unwrap16::new(65_530);
        assert_eq!(u.update(4), 10);
        assert_eq!(u.update(65_534), 4);
        assert_eq!(u.update(65_000), -530);
    }

    proptest! {
        #[test]
        fn tracks_any_walk(start in any::<u16>(), deltas in proptest::collection::vec(-32_000i64..32_000, 0..200)) {
            let mut u = Unwrap16::new(start);
            let mut raw = i64::from(start);
            let mut pos = 0i64;
            for d in deltas {
                raw += d;
                pos += d;
                prop_assert_eq!(u.update(raw.rem_euclid(65_536) as u16), pos);
            }
        }
    }
}
