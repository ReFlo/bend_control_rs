//! Lock-free publication of the [`Snapshot`] (a seqlock built from atomics
//! only, so it needs no `unsafe`).
//!
//! The control thread is the single writer; any number of threads may read
//! at any time. The writer never waits for readers. A reader retries while
//! a write is in progress, so it always gets a snapshot that was published
//! as a whole (never a mix of two).
//!
//! The snapshot is packed into a few `u64` words:
//!
//! | word | content |
//! |---|---|
//! | 0 | angle |
//! | 1 | length |
//! | 2 | target |
//! | 3 | lost edges angle (low 32 bits), length (high 32 bits) |
//! | 4 | max latency (low 32 bits), firmware version (high 32 bits) |
//! | 5 | relays, phase, fault, last result, backend, flags (one byte each) |

use core::hint::spin_loop;
use std::sync::atomic::{AtomicU64, Ordering, fence};

use bend_api::{Backend, BendResult, PhaseKind, Relays, Snapshot};

const WORDS: usize = 6;

/// Single-writer, multi-reader cell holding a [`Snapshot`].
#[derive(Debug, Default)]
pub struct SnapshotCell {
    /// Even: stable; odd: write in progress. `version / 2` = number of
    /// published snapshots.
    version: AtomicU64,
    words: [AtomicU64; WORDS],
}

impl SnapshotCell {
    /// Empty cell (reads return a default snapshot with `seq == 0`).
    pub fn new() -> Self {
        Self::default()
    }

    /// Publishes `s` (its `seq` field is ignored and replaced by the
    /// publication counter). Wait-free, allocation-free.
    ///
    /// Must only be called by one thread at a time (the control thread).
    pub fn write(&self, s: &Snapshot) {
        let w = encode(s);
        let v = self.version.load(Ordering::Relaxed);
        self.version.store(v.wrapping_add(1), Ordering::Relaxed);
        // Orders the "odd" version before the data stores (Boehm, "Can
        // seqlocks get along with programming language memory models?").
        fence(Ordering::Release);
        for (a, x) in self.words.iter().zip(w) {
            a.store(x, Ordering::Relaxed);
        }
        self.version.store(v.wrapping_add(2), Ordering::Release);
    }

    /// Reads a consistent snapshot. Lock-free: spins (then yields) only
    /// while the writer is in the middle of [`Self::write`].
    pub fn read(&self) -> Snapshot {
        let mut spins = 0u32;
        loop {
            let v1 = self.version.load(Ordering::Acquire);
            if v1 & 1 == 0 {
                let mut w = [0u64; WORDS];
                for (x, a) in w.iter_mut().zip(&self.words) {
                    *x = a.load(Ordering::Relaxed);
                }
                fence(Ordering::Acquire);
                let v2 = self.version.load(Ordering::Relaxed);
                if v1 == v2 {
                    let mut s = decode(&w);
                    s.seq = v1 / 2;
                    return s;
                }
            }
            spins = spins.saturating_add(1);
            if spins < 64 {
                spin_loop();
            } else {
                std::thread::yield_now();
            }
        }
    }
}

pub(crate) fn result_code(r: Option<BendResult>) -> u8 {
    match r {
        None => 0,
        Some(BendResult::Done) => 1,
        Some(BendResult::Stopped) => 2,
        Some(BendResult::Stall) => 3,
        Some(BendResult::Timeout) => 4,
        Some(BendResult::EncoderFault) => 5,
        Some(BendResult::Overtravel) => 6,
        Some(BendResult::WrongDirection) => 7,
        Some(BendResult::LinkLost) => 8,
        Some(BendResult::Watchdog) => 9,
    }
}

pub(crate) fn result_from_code(c: u8) -> Option<BendResult> {
    Some(match c {
        1 => BendResult::Done,
        2 => BendResult::Stopped,
        3 => BendResult::Stall,
        4 => BendResult::Timeout,
        5 => BendResult::EncoderFault,
        6 => BendResult::Overtravel,
        7 => BendResult::WrongDirection,
        8 => BendResult::LinkLost,
        9 => BendResult::Watchdog,
        _ => return None,
    })
}

fn relays_code(r: Relays) -> u8 {
    match r {
        Relays::Off => 0,
        Relays::Up => 1,
        Relays::Down => 2,
    }
}

fn relays_from_code(c: u8) -> Relays {
    match c {
        1 => Relays::Up,
        2 => Relays::Down,
        _ => Relays::Off,
    }
}

fn phase_code(p: PhaseKind) -> u8 {
    match p {
        PhaseKind::Idle => 0,
        PhaseKind::MovingUp => 1,
        PhaseKind::Dwell => 2,
        PhaseKind::MovingDown => 3,
    }
}

fn backend_code(b: Option<Backend>) -> u8 {
    match b {
        None => 0,
        Some(Backend::Gpio) => 1,
        Some(Backend::Mcu) => 2,
        Some(Backend::Sim) => 3,
    }
}

fn backend_from_code(c: u8) -> Option<Backend> {
    match c {
        1 => Some(Backend::Gpio),
        2 => Some(Backend::Mcu),
        3 => Some(Backend::Sim),
        _ => None,
    }
}

const F_ANGLE_ZEROED: u8 = 1;
const F_LENGTH_ZEROED: u8 = 2;
const F_REMOTE_START: u8 = 4;
const F_REMOTE_STOP: u8 = 8;
const F_LINK_OK: u8 = 16;
const F_START_INHIBITED: u8 = 32;
const FW_PRESENT: u32 = 1 << 24;

fn encode(s: &Snapshot) -> [u64; WORDS] {
    let fw = match s.firmware {
        Some((a, b, c)) => FW_PRESENT | (u32::from(a) << 16) | (u32::from(b) << 8) | u32::from(c),
        None => 0,
    };
    let mut flags = 0u8;
    for (on, bit) in [
        (s.angle_zeroed, F_ANGLE_ZEROED),
        (s.length_zeroed, F_LENGTH_ZEROED),
        (s.remote_start, F_REMOTE_START),
        (s.remote_stop, F_REMOTE_STOP),
        (s.link_ok, F_LINK_OK),
        (s.start_inhibited, F_START_INHIBITED),
    ] {
        if on {
            flags |= bit;
        }
    }
    let bytes = [
        relays_code(s.relays),
        phase_code(s.phase),
        result_code(s.fault),
        result_code(s.last_result),
        backend_code(s.backend),
        flags,
        0,
        0,
    ];
    [
        s.angle as u64,
        s.length as u64,
        s.target as u64,
        u64::from(s.lost_edges_angle) | (u64::from(s.lost_edges_length) << 32),
        u64::from(s.max_latency_us) | (u64::from(fw) << 32),
        u64::from_le_bytes(bytes),
    ]
}

fn decode(w: &[u64; WORDS]) -> Snapshot {
    let b = w[5].to_le_bytes();
    let fw = (w[4] >> 32) as u32;
    let flags = b[5];
    Snapshot {
        backend: backend_from_code(b[4]),
        angle: w[0] as i64,
        length: w[1] as i64,
        relays: relays_from_code(b[0]),
        phase: PhaseKind::from_code(b[1]),
        angle_zeroed: flags & F_ANGLE_ZEROED != 0,
        length_zeroed: flags & F_LENGTH_ZEROED != 0,
        fault: result_from_code(b[2]),
        last_result: result_from_code(b[3]),
        target: w[2] as i64,
        remote_start: flags & F_REMOTE_START != 0,
        remote_stop: flags & F_REMOTE_STOP != 0,
        start_inhibited: flags & F_START_INHIBITED != 0,
        lost_edges_angle: w[3] as u32,
        lost_edges_length: (w[3] >> 32) as u32,
        link_ok: flags & F_LINK_OK != 0,
        max_latency_us: w[4] as u32,
        firmware: if fw & FW_PRESENT != 0 {
            Some(((fw >> 16) as u8, (fw >> 8) as u8, fw as u8))
        } else {
            None
        },
        seq: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::Arc;
    use std::sync::atomic::AtomicBool;

    fn sample(n: u64) -> Snapshot {
        let i = n as i64;
        Snapshot {
            backend: Some(Backend::Sim),
            angle: i,
            length: -i,
            relays: [Relays::Off, Relays::Up, Relays::Down][(n % 3) as usize],
            phase: PhaseKind::from_code((n % 4) as u8),
            angle_zeroed: n.is_multiple_of(2),
            length_zeroed: n % 2 == 1,
            fault: result_from_code((n % 10) as u8),
            last_result: result_from_code(((n + 1) % 10) as u8),
            target: i.wrapping_mul(3),
            remote_start: n.is_multiple_of(5),
            remote_stop: n.is_multiple_of(7),
            start_inhibited: n.is_multiple_of(3),
            lost_edges_angle: n as u32,
            lost_edges_length: (n as u32).wrapping_add(1),
            link_ok: true,
            max_latency_us: (n as u32).wrapping_mul(2),
            firmware: Some((1, 2, n as u8)),
            seq: 0,
        }
    }

    #[test]
    fn roundtrip_all_fields() {
        let cell = SnapshotCell::new();
        assert_eq!(cell.read(), Snapshot::default());
        for n in [0u64, 1, 2, 3, 17, 1_000_003, u64::MAX / 3] {
            let s = sample(n);
            cell.write(&s);
            let r = cell.read();
            assert_eq!(Snapshot { seq: 0, ..r }, s);
        }
        assert_eq!(cell.read().seq, 7);
        let neg = Snapshot {
            angle: i64::MIN,
            length: -1,
            target: i64::MAX,
            firmware: None,
            backend: None,
            ..Snapshot::default()
        };
        cell.write(&neg);
        assert_eq!(
            Snapshot {
                seq: 0,
                ..cell.read()
            },
            neg
        );
    }

    #[test]
    fn result_codes_roundtrip() {
        for c in 0..=10u8 {
            let r = result_from_code(c);
            if c <= 9 {
                assert_eq!(result_code(r), c);
            } else {
                assert_eq!(r, None);
            }
        }
    }

    /// A writer publishes snapshots whose fields are all derived from one
    /// counter; concurrent readers must never see a mix of two.
    #[test]
    fn concurrent_reads_are_consistent() {
        let cell = Arc::new(SnapshotCell::new());
        let done = Arc::new(AtomicBool::new(false));
        let readers: Vec<_> = (0..3)
            .map(|_| {
                let cell = Arc::clone(&cell);
                let done = Arc::clone(&done);
                std::thread::spawn(move || {
                    let mut last_seq = 0;
                    let mut reads = 0u64;
                    while !done.load(Ordering::Relaxed) || reads < 1000 {
                        let r = cell.read();
                        assert!(r.seq >= last_seq, "seq went backwards");
                        last_seq = r.seq;
                        if r.seq > 0 {
                            let n = r.angle as u64;
                            assert_eq!(Snapshot { seq: 0, ..r }, sample(n), "torn read");
                        }
                        reads += 1;
                    }
                    reads
                })
            })
            .collect();
        for n in 0..200_000u64 {
            cell.write(&sample(n));
        }
        done.store(true, Ordering::Relaxed);
        for r in readers {
            assert!(r.join().expect("reader panicked") >= 1000);
        }
        assert_eq!(cell.read().seq, 200_000);
    }
}
