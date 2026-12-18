//! Mapping of gpio-cdev edge events onto [`bend_ctl::InputEvent`]s,
//! including loss detection by sequence numbers.
//!
//! Platform independent so it is unit tested on every CI host; the Linux
//! reactor feeds it with the fields of the kernel's
//! `struct gpio_v2_line_event`.
//!
//! # Loss detection
//!
//! The kernel numbers the events of a line request (`seqno`, starting at 1)
//! and of each line (`line_seqno`, starting at 1). When its event FIFO is
//! full it drops the *oldest* event, so the numbers of the events that
//! reach user space have a gap. Every event whose request or line sequence
//! number is not the expected successor is reported with `gap = true`
//! (encoders) – the control loop treats that as a lost edge.
//!
//! # Reordered A/B edges (known limit of variant A)
//!
//! On the Raspberry Pi all encoder lines are in GPIO bank 0. If an edge on
//! B and then one on A are both pending before the bank interrupt handler
//! runs, the kernel dispatches them by bit number (lowest GPIO first), so
//! the two events get request sequence numbers and timestamps in the
//! *wrong* order, and each IRQ thread reads a correct level for its own
//! line. The toggle model accepts both events, the sequence numbers have
//! no gap – and the count is off by 4 without any error. This cannot be
//! detected reliably. As a heuristic, two consecutive events of one
//! request on *different* lines whose kernel timestamps are less than
//! [`PinConfig::encoder_reorder_window_ns`] apart (or go backwards) come
//! from the same interrupt dispatch, their order is unknown, and the
//! second one is reported with `gap = true` (angle: encoder fault, length:
//! no longer zeroed). Real A/B edges at full speed are much further apart
//! (length stop at 80 000 edges/s: 12.5 µs). Counted separately in
//! [`EdgeStats::reordered`]. Variant B (hardware counters) does not have
//! this limit.
//!
//! The remote inputs live in a request of their own. A gap there means a
//! START or STOP edge may have been dropped; because a lost STOP must never
//! be ignored, the mapper then inserts a synthetic
//! [`EventKind::RemoteStop`] before the event (fail-safe direction).

use bend_core::quad::Line;
use bend_ctl::{Axis, EventKind, InputEvent};

use crate::pins::PinConfig;

/// The three input line requests of the Pi backend.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Angle encoder request (lines A and B, both edges).
    Angle = 0,
    /// Length encoder request (lines A and B, both edges).
    Length = 1,
    /// Remote START / STOP request (activating edge only).
    Remote = 2,
}

impl Source {
    /// All sources, in index order.
    pub const ALL: [Source; 3] = [Source::Angle, Source::Length, Source::Remote];

    fn index(self) -> usize {
        self as usize
    }
}

/// The fields of one kernel edge event that matter here.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RawEdge {
    /// Line offset.
    pub offset: u32,
    /// `true` = rising edge (`GPIO_V2_LINE_EVENT_RISING_EDGE`), `false` =
    /// falling edge.
    pub rising: bool,
    /// Kernel timestamp in ns (`CLOCK_MONOTONIC`).
    pub timestamp_ns: u64,
    /// Sequence number within the request.
    pub seqno: u32,
    /// Sequence number within the line.
    pub line_seqno: u32,
}

/// Converts a kernel timestamp to the µs clock of [`bend_ctl::Io::now_us`]
/// (never `0`, which means "unknown").
pub fn timestamp_to_us(timestamp_ns: u64) -> u64 {
    (timestamp_ns / 1000).max(1)
}

/// Checks that sequence numbers follow each other without gap.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SeqTracker {
    expected: u32,
}

impl Default for SeqTracker {
    fn default() -> Self {
        Self::new()
    }
}

impl SeqTracker {
    /// The kernel's first sequence number is 1.
    pub const fn new() -> Self {
        Self { expected: 1 }
    }

    /// Feeds the next sequence number; returns how many numbers are
    /// missing before it (`0` = none). A number that goes backwards is
    /// reported as a (huge) gap as well.
    pub fn check(&mut self, seqno: u32) -> u32 {
        let lost = seqno.wrapping_sub(self.expected);
        self.expected = seqno.wrapping_add(1);
        lost
    }
}

/// Counters of the mapper (for diagnosis and `enc-probe`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct EdgeStats {
    /// Kernel events received per [`Source`] (index = `Source as usize`).
    pub events: [u64; 3],
    /// Events missing according to the sequence numbers, per [`Source`].
    pub seq_lost: [u64; 3],
    /// Events received with a gap flag, per [`Source`].
    pub gaps: [u64; 3],
    /// Encoder events that followed an event on the other line of the
    /// same request within the reorder window (order ambiguous, reported
    /// as a gap as well), per [`Source`].
    pub reordered: [u64; 3],
}

impl EdgeStats {
    /// Kernel events received from `source`.
    pub fn events(&self, source: Source) -> u64 {
        self.events[source.index()]
    }

    /// Events of `source` lost in the kernel (sequence number gaps).
    pub fn seq_lost(&self, source: Source) -> u64 {
        self.seq_lost[source.index()]
    }

    /// Number of gaps (events that arrived after at least one lost event,
    /// or whose order relative to the previous one is ambiguous).
    pub fn gaps(&self, source: Source) -> u64 {
        self.gaps[source.index()]
    }

    /// Encoder events of `source` whose order relative to the previous
    /// event (other line, within the reorder window) is ambiguous.
    pub fn reordered(&self, source: Source) -> u64 {
        self.reordered[source.index()]
    }
}

/// Line index into the per-line trackers.
const L_ANGLE_A: usize = 0;
const L_ANGLE_B: usize = 1;
const L_LENGTH_A: usize = 2;
const L_LENGTH_B: usize = 3;
const L_START: usize = 4;
const L_STOP: usize = 5;

/// Turns kernel edge events into [`InputEvent`]s. Allocation-free.
#[derive(Debug, Clone)]
pub struct EdgeMapper {
    lines: [u32; 6],
    remote_active_low: bool,
    request_seq: [SeqTracker; 3],
    line_seq: [SeqTracker; 6],
    /// Per encoder request (angle, length): line index and kernel
    /// timestamp of the previous event.
    last_encoder: [Option<(usize, u64)>; 2],
    reorder_window_ns: u64,
    stats: EdgeStats,
}

impl EdgeMapper {
    /// A mapper for the lines of `pins`.
    pub fn new(pins: &PinConfig) -> Self {
        Self {
            lines: [
                pins.angle_a,
                pins.angle_b,
                pins.length_a,
                pins.length_b,
                pins.remote_start,
                pins.remote_stop,
            ],
            remote_active_low: pins.remote_active_low,
            request_seq: [SeqTracker::new(); 3],
            line_seq: [SeqTracker::new(); 6],
            last_encoder: [None; 2],
            reorder_window_ns: u64::from(pins.encoder_reorder_window_ns),
            stats: EdgeStats::default(),
        }
    }

    /// Counters so far.
    pub fn stats(&self) -> EdgeStats {
        self.stats
    }

    fn line_index(&self, source: Source, offset: u32) -> Option<usize> {
        let candidates = match source {
            Source::Angle => [L_ANGLE_A, L_ANGLE_B],
            Source::Length => [L_LENGTH_A, L_LENGTH_B],
            Source::Remote => [L_START, L_STOP],
        };
        candidates.into_iter().find(|&i| self.lines[i] == offset)
    }

    /// Maps one kernel event of `source`; calls `push` for every resulting
    /// event (zero, one or – remote gap – two).
    pub fn map(&mut self, source: Source, raw: &RawEdge, mut push: impl FnMut(InputEvent)) {
        let si = source.index();
        self.stats.events[si] = self.stats.events[si].saturating_add(1);
        let request_lost = self.request_seq[si].check(raw.seqno);
        let line = self.line_index(source, raw.offset);
        let line_lost = match line {
            Some(i) => self.line_seq[i].check(raw.line_seqno),
            None => 0,
        };
        // A dropped event leaves a gap in the request sequence at once and in
        // its line's sequence at that line's next event; either is a gap.
        // The request-wide numbers count every lost event exactly once.
        let seq_gap = request_lost != 0 || line_lost != 0;
        let reordered = match (source, line) {
            (Source::Angle | Source::Length, Some(i)) => {
                let prev = self.last_encoder[si].replace((i, raw.timestamp_ns));
                matches!(prev, Some((pl, pt))
                    if pl != i && raw.timestamp_ns.saturating_sub(pt) < self.reorder_window_ns)
            }
            _ => false,
        };
        if reordered {
            self.stats.reordered[si] = self.stats.reordered[si].saturating_add(1);
        }
        let gap = seq_gap || reordered;
        if gap {
            self.stats.seq_lost[si] =
                self.stats.seq_lost[si].saturating_add(u64::from(request_lost));
            self.stats.gaps[si] = self.stats.gaps[si].saturating_add(1);
        }
        let t_us = timestamp_to_us(raw.timestamp_ns);
        let Some(line) = line else {
            // Not one of ours (cannot happen with a correct request); the
            // gap, if any, is still reported for remote inputs.
            if gap && source == Source::Remote {
                push(InputEvent {
                    t_us,
                    kind: EventKind::RemoteStop,
                });
            }
            return;
        };
        match source {
            Source::Angle | Source::Length => {
                let axis = if source == Source::Angle {
                    Axis::Angle
                } else {
                    Axis::Length
                };
                let line = if line == L_ANGLE_A || line == L_LENGTH_A {
                    Line::A
                } else {
                    Line::B
                };
                push(InputEvent {
                    t_us,
                    kind: EventKind::Encoder {
                        axis,
                        line,
                        level: raw.rising,
                        gap,
                    },
                });
            }
            Source::Remote => {
                if gap {
                    push(InputEvent {
                        t_us,
                        kind: EventKind::RemoteStop,
                    });
                }
                let activating = raw.rising != self.remote_active_low;
                if !activating {
                    return;
                }
                let kind = if line == L_STOP {
                    EventKind::RemoteStop
                } else {
                    EventKind::RemoteStart
                };
                // A gap already produced a STOP for this very edge.
                if !(gap && kind == EventKind::RemoteStop) {
                    push(InputEvent { t_us, kind });
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn raw(offset: u32, rising: bool, t_ns: u64, seqno: u32, line_seqno: u32) -> RawEdge {
        RawEdge {
            offset,
            rising,
            timestamp_ns: t_ns,
            seqno,
            line_seqno,
        }
    }

    fn collect(m: &mut EdgeMapper, s: Source, r: RawEdge) -> Vec<InputEvent> {
        let mut v = Vec::new();
        m.map(s, &r, |e| v.push(e));
        v
    }

    fn enc(axis: Axis, line: Line, level: bool, gap: bool) -> EventKind {
        EventKind::Encoder {
            axis,
            line,
            level,
            gap,
        }
    }

    #[test]
    fn seq_tracker_detects_gaps_and_wraps() {
        let mut t = SeqTracker::new();
        assert_eq!(t.check(1), 0);
        assert_eq!(t.check(2), 0);
        assert_eq!(t.check(5), 2);
        assert_eq!(t.check(6), 0);
        // Events lost before the very first read.
        let mut t = SeqTracker::new();
        assert_eq!(t.check(4), 3);
        // Wrap-around of the u32 counter is not a gap.
        let mut t = SeqTracker { expected: u32::MAX };
        assert_eq!(t.check(u32::MAX), 0);
        assert_eq!(t.check(0), 0);
        assert_eq!(t.check(1), 0);
        // Going backwards is a gap.
        assert_ne!(t.check(1), 0);
    }

    #[test]
    fn timestamps_are_microseconds_and_never_zero() {
        assert_eq!(timestamp_to_us(1_234_567), 1234);
        assert_eq!(timestamp_to_us(0), 1);
        assert_eq!(timestamp_to_us(999), 1);
    }

    #[test]
    fn encoder_events_map_to_axis_line_and_level() {
        let p = PinConfig::default();
        let mut m = EdgeMapper::new(&p);
        let v = collect(&mut m, Source::Angle, raw(15, true, 10_000, 1, 1));
        assert_eq!(
            v,
            [InputEvent {
                t_us: 10,
                kind: enc(Axis::Angle, Line::A, true, false)
            }]
        );
        let v = collect(&mut m, Source::Angle, raw(18, false, 20_000, 2, 1));
        assert_eq!(v[0].kind, enc(Axis::Angle, Line::B, false, false));
        let v = collect(&mut m, Source::Length, raw(13, true, 30_000, 1, 1));
        assert_eq!(v[0].kind, enc(Axis::Length, Line::A, true, false));
        let v = collect(&mut m, Source::Length, raw(19, true, 40_000, 2, 1));
        assert_eq!(v[0].kind, enc(Axis::Length, Line::B, true, false));
        let s = m.stats();
        assert_eq!(s.events(Source::Angle), 2);
        assert_eq!(s.events(Source::Length), 2);
        assert_eq!(s.seq_lost(Source::Angle), 0);
    }

    #[test]
    fn request_seqno_gap_sets_gap_flag() {
        let mut m = EdgeMapper::new(&PinConfig::default());
        collect(&mut m, Source::Angle, raw(15, true, 1000, 1, 1));
        // seqno 2 and 3 (on line B) were dropped by the kernel.
        let v = collect(&mut m, Source::Angle, raw(15, false, 5000, 4, 2));
        assert_eq!(v[0].kind, enc(Axis::Angle, Line::A, false, true));
        assert_eq!(m.stats().seq_lost(Source::Angle), 2);
        assert_eq!(m.stats().gaps(Source::Angle), 1);
        // Line B's next event shows its own line gap as well (its two
        // dropped events), but it is no new request gap.
        let v = collect(&mut m, Source::Angle, raw(18, true, 6000, 5, 3));
        assert_eq!(v[0].kind, enc(Axis::Angle, Line::B, true, true));
        assert_eq!(m.stats().seq_lost(Source::Angle), 2);
        // Back in sequence.
        let v = collect(&mut m, Source::Angle, raw(18, false, 7000, 6, 4));
        assert_eq!(v[0].kind, enc(Axis::Angle, Line::B, false, false));
        // The length axis is not affected.
        let v = collect(&mut m, Source::Length, raw(13, true, 8000, 1, 1));
        assert_eq!(v[0].kind, enc(Axis::Length, Line::A, true, false));
    }

    #[test]
    fn line_seqno_gap_alone_sets_gap_flag() {
        let mut m = EdgeMapper::new(&PinConfig::default());
        collect(&mut m, Source::Length, raw(19, true, 1000, 1, 1));
        let v = collect(&mut m, Source::Length, raw(19, false, 2000, 2, 3));
        assert_eq!(v[0].kind, enc(Axis::Length, Line::B, false, true));
        assert_eq!(m.stats().gaps(Source::Length), 1);
        assert_eq!(m.stats().seq_lost(Source::Length), 0);
    }

    #[test]
    fn remote_inputs_active_low() {
        let mut m = EdgeMapper::new(&PinConfig::default());
        let v = collect(&mut m, Source::Remote, raw(23, false, 1000, 1, 1));
        assert_eq!(
            v,
            [InputEvent {
                t_us: 1,
                kind: EventKind::RemoteStart
            }]
        );
        let v = collect(&mut m, Source::Remote, raw(24, false, 2000, 2, 1));
        assert_eq!(v[0].kind, EventKind::RemoteStop);
        // A releasing (rising) edge produces nothing.
        assert!(collect(&mut m, Source::Remote, raw(24, true, 3000, 3, 2)).is_empty());
    }

    #[test]
    fn remote_inputs_active_high() {
        let p = PinConfig {
            remote_active_low: false,
            ..PinConfig::default()
        };
        let mut m = EdgeMapper::new(&p);
        let v = collect(&mut m, Source::Remote, raw(24, true, 1000, 1, 1));
        assert_eq!(v[0].kind, EventKind::RemoteStop);
        assert!(collect(&mut m, Source::Remote, raw(23, false, 2000, 2, 1)).is_empty());
    }

    #[test]
    fn remote_gap_inserts_a_stop_first() {
        let mut m = EdgeMapper::new(&PinConfig::default());
        collect(&mut m, Source::Remote, raw(23, false, 1000, 1, 1));
        // An event was lost, then START: STOP (fail-safe) before START.
        let v = collect(&mut m, Source::Remote, raw(23, false, 9000, 3, 2));
        let kinds: Vec<_> = v.iter().map(|e| e.kind).collect();
        assert_eq!(kinds, [EventKind::RemoteStop, EventKind::RemoteStart]);
        // A STOP after a gap is reported once.
        let v = collect(&mut m, Source::Remote, raw(24, false, 9500, 5, 1));
        let kinds: Vec<_> = v.iter().map(|e| e.kind).collect();
        assert_eq!(kinds, [EventKind::RemoteStop]);
        assert_eq!(m.stats().gaps(Source::Remote), 2);
    }

    #[test]
    fn near_simultaneous_a_b_events_are_ambiguous() {
        let mut m = EdgeMapper::new(&PinConfig::default());
        // Length A then B only 1 µs apart: same bank IRQ dispatch, the
        // real order is unknown.
        let v = collect(&mut m, Source::Length, raw(13, true, 1_000_000, 1, 1));
        assert_eq!(v[0].kind, enc(Axis::Length, Line::A, true, false));
        let v = collect(&mut m, Source::Length, raw(19, true, 1_001_000, 2, 1));
        assert_eq!(v[0].kind, enc(Axis::Length, Line::B, true, true));
        assert_eq!(m.stats().reordered(Source::Length), 1);
        assert_eq!(m.stats().gaps(Source::Length), 1);
        assert_eq!(m.stats().seq_lost(Source::Length), 0);
        // 30 µs apart: a real quadrature step.
        let v = collect(&mut m, Source::Length, raw(13, false, 1_031_000, 3, 2));
        assert_eq!(v[0].kind, enc(Axis::Length, Line::A, false, false));
        // Timestamps going backwards are ambiguous as well.
        let v = collect(&mut m, Source::Length, raw(19, false, 1_030_000, 4, 2));
        assert_eq!(v[0].kind, enc(Axis::Length, Line::B, false, true));
        assert_eq!(m.stats().reordered(Source::Length), 2);
        // The angle request is tracked on its own.
        let v = collect(&mut m, Source::Angle, raw(15, true, 1_030_500, 1, 1));
        assert_eq!(v[0].kind, enc(Axis::Angle, Line::A, true, false));
        assert_eq!(m.stats().reordered(Source::Angle), 0);
    }

    #[test]
    fn same_line_events_close_together_are_not_ambiguous() {
        let mut m = EdgeMapper::new(&PinConfig::default());
        collect(&mut m, Source::Angle, raw(15, true, 1_000_000, 1, 1));
        let v = collect(&mut m, Source::Angle, raw(15, false, 1_000_500, 2, 2));
        assert_eq!(v[0].kind, enc(Axis::Angle, Line::A, false, false));
        assert_eq!(m.stats().reordered(Source::Angle), 0);
    }

    #[test]
    fn reorder_window_is_configurable_and_can_be_disabled() {
        let p = PinConfig {
            encoder_reorder_window_ns: 0,
            ..PinConfig::default()
        };
        let mut m = EdgeMapper::new(&p);
        collect(&mut m, Source::Angle, raw(15, true, 1_000_000, 1, 1));
        let v = collect(&mut m, Source::Angle, raw(18, true, 1_000_000, 2, 1));
        assert_eq!(v[0].kind, enc(Axis::Angle, Line::B, true, false));
        let p = PinConfig {
            encoder_reorder_window_ns: 50_000,
            ..PinConfig::default()
        };
        let mut m = EdgeMapper::new(&p);
        collect(&mut m, Source::Angle, raw(15, true, 1_000_000, 1, 1));
        let v = collect(&mut m, Source::Angle, raw(18, true, 1_030_000, 2, 1));
        assert_eq!(v[0].kind, enc(Axis::Angle, Line::B, true, true));
    }

    #[test]
    fn unknown_offsets_are_ignored() {
        let mut m = EdgeMapper::new(&PinConfig::default());
        assert!(collect(&mut m, Source::Angle, raw(13, true, 1000, 1, 1)).is_empty());
        assert_eq!(m.stats().events(Source::Angle), 1);
    }
}
