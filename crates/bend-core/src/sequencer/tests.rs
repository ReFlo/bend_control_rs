//! Port of `BendControllerTests` from the Python version plus tests for the
//! new safety checks. Angles in the tests are in degrees and converted with
//! the default scaling (10 x1 counts per degree, x4 decoding = 40 counts/°).

extern crate std;
use std::vec::Vec;

use super::*;
use crate::settings::defaults;

const CPD: f64 = 40.0; // counts per degree

fn c(deg: f64) -> i64 {
    crate::units::round_half_away(deg * CPD)
}

fn params() -> SeqParams {
    SeqParams {
        tolerance: c(defaults::TOLERANCE_DEG),
        home: c(defaults::HOME_ANGLE_DEG),
        dwell_us: 1_000_000,
        stall_timeout_us: 1_000_000,
        stall_min: c(defaults::STALL_MIN_ANGLE_DEG),
        max_move_us: 30_000_000,
        reverse_deadtime_us: 50_000,
        max_angle: c(120.0),
        overtravel_margin: c(defaults::OVERTRAVEL_MARGIN_DEG),
        wrong_direction_margin: c(defaults::WRONG_DIRECTION_MARGIN_DEG),
        min_plausible: c(defaults::MIN_PLAUSIBLE_ANGLE_DEG),
    }
}

/// Relays + angle encoder; every step advances simulated time by `dt_us`
/// and moves the beam according to the relays.
struct FakeMachine {
    t: u64,
    angle: f64,
    speed: f64, // degrees per second
    stuck: bool,
    dt_us: u64,
    seq: BendSequencer,
    log: Vec<(u64, Relays)>,
    peak: f64,
}

impl FakeMachine {
    fn new(p: SeqParams) -> Self {
        let mut seq = BendSequencer::new(p);
        assert!(seq.set_zeroed(true));
        Self {
            t: 0,
            angle: 0.0,
            speed: 50.0,
            stuck: false,
            dt_us: 10_000,
            seq,
            log: Vec::new(),
            peak: 0.0,
        }
    }

    fn counts(&self) -> i64 {
        c(self.angle)
    }

    fn record(&mut self) {
        let r = self.seq.relays();
        if self.log.last().map(|(_, l)| *l) != Some(r) {
            self.log.push((self.t, r));
        }
    }

    fn start(&mut self, target_deg: f64) -> Result<(), StartError> {
        let r = self.seq.start(c(target_deg), self.counts(), self.t);
        self.record();
        r
    }

    /// One simulation step; `hook` may change the machine before the
    /// sequencer sees the new angle.
    fn step(&mut self, hook: &mut impl FnMut(&mut FakeMachine)) -> Option<BendResult> {
        self.t += self.dt_us;
        if !self.stuck {
            let d = self.speed * self.dt_us as f64 / 1e6;
            match self.seq.relays() {
                Relays::Up => self.angle += d,
                Relays::Down => self.angle -= d,
                Relays::Off => {}
            }
        }
        self.peak = self.peak.max(self.angle);
        hook(self);
        let r = self.seq.update(self.counts(), self.t);
        self.record();
        r
    }

    fn run_with(&mut self, target_deg: f64, mut hook: impl FnMut(&mut FakeMachine)) -> BendResult {
        self.start(target_deg).expect("start refused");
        if let Some(r) = self.seq.last_result() {
            return r;
        }
        for _ in 0..1_000_000 {
            if let Some(r) = self.step(&mut hook) {
                return r;
            }
        }
        panic!("bend did not finish");
    }

    fn run(&mut self, target_deg: f64) -> BendResult {
        self.run_with(target_deg, |_| {})
    }

    fn assert_all_off(&self) {
        assert_eq!(self.seq.relays(), Relays::Off);
        assert_eq!(self.seq.phase(), Phase::Idle);
    }
}

#[test]
fn full_cycle() {
    let mut m = FakeMachine::new(params());
    assert_eq!(m.run(90.0), BendResult::Done);
    m.assert_all_off();
    assert!(m.angle <= 1.0);
    let seq: Vec<Relays> = m.log.iter().map(|(_, r)| *r).collect();
    assert_eq!(seq, [Relays::Up, Relays::Off, Relays::Down, Relays::Off]);
}

#[test]
fn reaches_target_within_tolerance() {
    let mut m = FakeMachine::new(params());
    m.run(45.0);
    assert!(m.peak >= 45.0 - 0.9, "peak {}", m.peak);
    assert!(m.peak < 45.0 + 1.0, "peak {}", m.peak);
}

#[test]
fn dwell_between_up_and_down() {
    let mut m = FakeMachine::new(params());
    m.run(30.0);
    let off = m.log.iter().find(|(_, r)| *r == Relays::Off).unwrap().0;
    let down = m.log.iter().find(|(_, r)| *r == Relays::Down).unwrap().0;
    assert!(down - off >= 1_000_000);
}

#[test]
fn reverse_deadtime_when_dwell_is_zero() {
    let mut p = params();
    p.dwell_us = 0;
    let mut m = FakeMachine::new(p);
    m.dt_us = 1_000;
    assert_eq!(m.run(30.0), BendResult::Done);
    let off = m.log.iter().find(|(_, r)| *r == Relays::Off).unwrap().0;
    let down = m.log.iter().find(|(_, r)| *r == Relays::Down).unwrap().0;
    assert!(down - off >= 50_000, "deadtime {}", down - off);
}

#[test]
fn set_params_refuses_too_short_reverse_deadtime() {
    let mut seq = BendSequencer::new(params());
    let mut p = params();
    p.dwell_us = 0;
    p.reverse_deadtime_us = 0;
    assert!(!seq.set_params(p));
    p.reverse_deadtime_us = MIN_REVERSE_DEADTIME_US - 1;
    assert!(!p.is_safe());
    assert!(!seq.set_params(p));
    assert_eq!(seq.params().reverse_deadtime_us, 50_000);
    p.reverse_deadtime_us = MIN_REVERSE_DEADTIME_US;
    assert!(seq.set_params(p));
    assert_eq!(seq.params().dwell_us, 0);
}

#[test]
fn new_raises_too_short_reverse_deadtime() {
    let mut p = params();
    p.dwell_us = 0;
    p.reverse_deadtime_us = 0;
    let seq = BendSequencer::new(p);
    assert_eq!(seq.params().reverse_deadtime_us, MIN_REVERSE_DEADTIME_US);
    // ... and the dead time is really kept between UP and DOWN.
    let mut m = FakeMachine::new(p);
    m.dt_us = 1_000;
    assert_eq!(m.run(30.0), BendResult::Done);
    let off = m.log.iter().find(|(_, r)| *r == Relays::Off).unwrap().0;
    let down = m.log.iter().find(|(_, r)| *r == Relays::Down).unwrap().0;
    assert!(
        down - off >= MIN_REVERSE_DEADTIME_US,
        "deadtime {}",
        down - off
    );
}

#[test]
fn stop_during_up_movement() {
    let mut m = FakeMachine::new(params());
    m.start(90.0).unwrap();
    while m.angle < 20.0 {
        assert_eq!(m.step(&mut |_| {}), None);
    }
    assert_eq!(m.seq.stop(), Some(BendResult::Stopped));
    m.assert_all_off();
    for _ in 0..100 {
        assert_eq!(m.step(&mut |_| {}), None);
    }
    assert!(m.angle < 25.0);
    assert!(!m.log.iter().any(|(_, r)| *r == Relays::Down));
    assert_eq!(m.seq.last_result(), Some(BendResult::Stopped));
}

#[test]
fn stop_during_dwell() {
    let mut m = FakeMachine::new(params());
    m.start(30.0).unwrap();
    while !matches!(m.seq.phase(), Phase::Dwell { .. }) {
        m.step(&mut |_| {});
    }
    assert_eq!(m.seq.stop(), Some(BendResult::Stopped));
    m.assert_all_off();
}

#[test]
fn stop_during_down_movement() {
    let mut m = FakeMachine::new(params());
    m.start(30.0).unwrap();
    while !matches!(m.seq.phase(), Phase::MovingDown { .. }) {
        m.step(&mut |_| {});
    }
    m.step(&mut |_| {});
    assert_eq!(m.seq.stop(), Some(BendResult::Stopped));
    m.assert_all_off();
}

#[test]
fn stop_when_idle_is_harmless() {
    let mut m = FakeMachine::new(params());
    assert_eq!(m.seq.stop(), None);
    m.assert_all_off();
}

#[test]
fn stall_detection_when_encoder_dead() {
    let mut m = FakeMachine::new(params());
    m.stuck = true;
    assert_eq!(m.run(90.0), BendResult::Stall);
    m.assert_all_off();
    assert!(m.t < 1_500_000);
}

#[test]
fn stall_detected_by_deadline_without_angle_events() {
    // Event-driven runtime: no angle change at all, only the deadline.
    let mut seq = BendSequencer::new(params());
    seq.set_zeroed(true);
    seq.start(c(90.0), 0, 0).unwrap();
    assert_eq!(seq.relays(), Relays::Up);
    let d = seq.next_deadline().unwrap();
    assert_eq!(d, 1_000_001);
    assert_eq!(seq.update(0, d - 1), None);
    assert_eq!(seq.update(0, d), Some(BendResult::Stall));
    assert_eq!(seq.relays(), Relays::Off);
}

#[test]
fn next_deadline_moves_on_after_stall_check() {
    let mut seq = BendSequencer::new(params());
    seq.set_zeroed(true);
    seq.start(c(90.0), 0, 0).unwrap();
    // angle passed stall_min in time
    assert_eq!(seq.update(c(10.0), 1_000_001), None);
    assert_eq!(seq.next_deadline(), Some(30_000_001));
}

#[test]
fn timeout_when_too_slow() {
    let mut p = params();
    p.max_move_us = 10_000_000;
    p.stall_min = c(0.5);
    let mut m = FakeMachine::new(p);
    m.speed = 1.0;
    assert_eq!(m.run(90.0), BendResult::Timeout);
    m.assert_all_off();
}

#[test]
fn timeout_on_down_movement() {
    let mut p = params();
    p.max_move_us = 5_000_000;
    let mut m = FakeMachine::new(p);
    // beam stuck on the way down: the hook undoes the movement
    let r = m.run_with(30.0, |mm| {
        if mm.seq.relays() == Relays::Down {
            mm.angle += mm.speed * mm.dt_us as f64 / 1e6;
        }
    });
    assert_eq!(r, BendResult::Timeout);
    m.assert_all_off();
}

#[test]
fn target_already_reached() {
    let mut m = FakeMachine::new(params());
    m.angle = 0.5;
    assert_eq!(m.run(1.0), BendResult::Done);
    m.assert_all_off();
    assert!(!m.log.iter().any(|(_, r)| *r == Relays::Up));
}

/// A sequencer in `MovingDown` at t = 2.4 s, angle 20°.
fn in_moving_down() -> BendSequencer {
    let mut seq = BendSequencer::new(params());
    seq.set_zeroed(true);
    seq.start(c(30.0), 0, 0).unwrap();
    assert_eq!(seq.relays(), Relays::Up);
    // Target reached at 1 s: dwell until 2 s.
    assert_eq!(seq.update(c(30.0), 1_000_000), None);
    assert_eq!(seq.relays(), Relays::Off);
    assert_eq!(seq.update(c(30.0), 2_000_000), None);
    assert_eq!(seq.relays(), Relays::Down);
    assert_eq!(seq.update(c(20.0), 2_400_000), None);
    assert!(matches!(seq.phase(), Phase::MovingDown { .. }));
    seq
}

#[derive(Debug, Clone, Copy)]
enum DownEnd {
    Stop,
    Done,
    Timeout,
    WrongDirection,
    AbortEncoder,
    AbortLinkLost,
}

/// Ends the down movement of [`in_moving_down`]; returns the time of the
/// switch-off (for stop/abort: the next time the sequencer sees).
fn end_down(seq: &mut BendSequencer, how: DownEnd) -> u64 {
    let t = match how {
        DownEnd::Stop => {
            assert_eq!(seq.stop(), Some(BendResult::Stopped));
            2_400_000
        }
        DownEnd::Done => {
            assert_eq!(seq.update(c(0.5), 2_500_000), Some(BendResult::Done));
            2_500_000
        }
        DownEnd::Timeout => {
            let t = 2_000_000 + 30_000_001;
            assert_eq!(seq.update(c(20.0), t), Some(BendResult::Timeout));
            t
        }
        DownEnd::WrongDirection => {
            let a = c(20.0) + params().wrong_direction_margin + 1;
            assert_eq!(seq.update(a, 2_500_000), Some(BendResult::WrongDirection));
            assert!(seq.acknowledge());
            2_500_000
        }
        DownEnd::AbortEncoder => {
            assert_eq!(
                seq.abort(BendResult::EncoderFault),
                BendResult::EncoderFault
            );
            assert!(seq.set_zeroed(true));
            2_400_000
        }
        DownEnd::AbortLinkLost => {
            assert_eq!(seq.abort(BendResult::LinkLost), BendResult::LinkLost);
            assert!(seq.acknowledge());
            2_400_000
        }
    };
    assert_eq!(seq.relays(), Relays::Off);
    assert_eq!(seq.phase(), Phase::Idle);
    t
}

#[test]
fn reverse_deadtime_after_every_end_of_the_down_movement() {
    use DownEnd::*;
    for how in [
        Stop,
        Done,
        Timeout,
        WrongDirection,
        AbortEncoder,
        AbortLinkLost,
    ] {
        // Start at the very moment DOWN went off.
        let mut seq = in_moving_down();
        let t = end_down(&mut seq, how);
        seq.start(c(30.0), c(10.0), t)
            .unwrap_or_else(|e| panic!("{how:?}: {e:?}"));
        assert_eq!(seq.relays(), Relays::Off, "{how:?}");
        assert!(matches!(seq.phase(), Phase::MovingUp { .. }), "{how:?}");
        assert_eq!(seq.next_deadline(), Some(t + 50_000), "{how:?}");
        // The beam still coasts down: no wrong-direction fault while the
        // relays are off.
        assert_eq!(seq.update(c(8.0), t + 20_000), None, "{how:?}");
        assert_eq!(seq.update(c(6.0), t + 49_999), None, "{how:?}");
        assert_eq!(seq.relays(), Relays::Off, "{how:?}");
        // Exactly after the dead time UP switches on.
        assert_eq!(seq.update(c(6.0), t + 50_000), None, "{how:?}");
        assert_eq!(seq.relays(), Relays::Up, "{how:?}");
        // Stall / timeout count from the real begin of the movement.
        assert_eq!(seq.next_deadline(), Some(t + 50_000 + 1_000_001), "{how:?}");

        // Start 49 ms later: still 1 ms to wait.
        let mut seq = in_moving_down();
        let t = end_down(&mut seq, how);
        assert_eq!(seq.update(c(10.0), t), None); // idle tick at the switch-off
        seq.start(c(30.0), c(10.0), t + 49_000).unwrap();
        assert_eq!(seq.relays(), Relays::Off, "{how:?}");
        assert_eq!(seq.next_deadline(), Some(t + 50_000), "{how:?}");
        assert_eq!(seq.update(c(10.0), t + 49_999), None);
        assert_eq!(seq.relays(), Relays::Off, "{how:?}");
        assert_eq!(seq.update(c(10.0), t + 50_000), None);
        assert_eq!(seq.relays(), Relays::Up, "{how:?}");

        // Start 50 ms later: UP at once.
        let mut seq = in_moving_down();
        let t = end_down(&mut seq, how);
        assert_eq!(seq.update(c(10.0), t), None);
        seq.start(c(30.0), c(10.0), t + 50_000).unwrap();
        assert_eq!(seq.relays(), Relays::Up, "{how:?}");
    }
}

#[test]
fn stop_without_time_counts_dead_time_from_the_next_time_seen() {
    let mut seq = in_moving_down();
    assert_eq!(seq.stop(), Some(BendResult::Stopped));
    // No update in between: the switch-off time is unknown, the start's
    // time is used (conservative).
    seq.start(c(30.0), c(10.0), 2_430_000).unwrap();
    assert_eq!(seq.relays(), Relays::Off);
    assert_eq!(seq.next_deadline(), Some(2_480_000));
}

#[test]
fn stop_while_waiting_for_dead_time_never_switches_up() {
    let mut seq = in_moving_down();
    let t = end_down(&mut seq, DownEnd::Done);
    seq.start(c(30.0), c(10.0), t).unwrap();
    assert_eq!(seq.stop(), Some(BendResult::Stopped));
    assert_eq!(seq.relays(), Relays::Off);
    assert_eq!(seq.update(c(10.0), t + 60_000), None);
    assert_eq!(seq.relays(), Relays::Off);
    assert_eq!(seq.phase(), Phase::Idle);
}

#[test]
fn target_reached_while_waiting_goes_down_without_up() {
    let mut seq = in_moving_down();
    let t = end_down(&mut seq, DownEnd::Stop);
    // Beam is still at 20°, target 15°: no UP at all, dwell then down.
    seq.start(c(15.0), c(20.0), t).unwrap();
    assert!(matches!(seq.phase(), Phase::Dwell { .. }));
    assert_eq!(seq.relays(), Relays::Off);
    assert_eq!(seq.update(c(20.0), t + 1_000_000), None);
    assert_eq!(seq.relays(), Relays::Down);
}

#[test]
fn restart_in_the_same_direction_needs_no_dead_time() {
    let mut seq = BendSequencer::new(params());
    seq.set_zeroed(true);
    seq.start(c(30.0), 0, 0).unwrap();
    assert_eq!(seq.update(c(5.0), 200_000), None);
    assert_eq!(seq.stop(), Some(BendResult::Stopped));
    seq.start(c(30.0), c(5.0), 200_000).unwrap();
    assert_eq!(seq.relays(), Relays::Up);
}

#[test]
fn start_refused_when_not_zeroed() {
    let mut seq = BendSequencer::new(params());
    assert_eq!(seq.start(c(30.0), 0, 0), Err(StartError::NotZeroed));
    assert_eq!(seq.relays(), Relays::Off);
}

#[test]
fn start_refused_when_busy_or_out_of_range() {
    let mut seq = BendSequencer::new(params());
    seq.set_zeroed(true);
    assert_eq!(seq.start(c(121.0), 0, 0), Err(StartError::TargetOutOfRange));
    assert_eq!(seq.start(-1, 0, 0), Err(StartError::TargetOutOfRange));
    assert_eq!(
        seq.start(c(30.0), c(-40.0), 0),
        Err(StartError::AngleImplausible)
    );
    seq.start(c(30.0), 0, 0).unwrap();
    assert_eq!(seq.start(c(30.0), 0, 0), Err(StartError::Busy));
    assert!(
        !seq.set_zeroed(false),
        "zeroing must be refused while moving"
    );
    assert!(!seq.set_params(params()));
}

#[test]
fn overtravel_is_latched() {
    let mut m = FakeMachine::new(params());
    let r = m.run_with(90.0, |mm| {
        if mm.angle > 50.0 {
            mm.angle = 130.0; // encoder jump / beam runs away
        }
    });
    assert_eq!(r, BendResult::Overtravel);
    m.assert_all_off();
    assert_eq!(m.seq.fault(), Some(BendResult::Overtravel));
    m.angle = 0.0;
    assert_eq!(
        m.start(30.0),
        Err(StartError::Faulted(BendResult::Overtravel))
    );
    assert!(m.seq.acknowledge());
    assert_eq!(m.run(30.0), BendResult::Done);
}

#[test]
fn wrong_direction_up() {
    let mut m = FakeMachine::new(params());
    // relay wired the wrong way round: "up" moves the beam down
    m.angle = 20.0;
    let r = m.run_with(90.0, |mm| {
        if mm.seq.relays() == Relays::Up {
            mm.angle -= 2.0 * mm.speed * mm.dt_us as f64 / 1e6;
        }
    });
    assert_eq!(r, BendResult::WrongDirection);
    m.assert_all_off();
    assert!(m.seq.fault().is_some());
}

#[test]
fn wrong_direction_down() {
    let mut m = FakeMachine::new(params());
    let r = m.run_with(30.0, |mm| {
        if mm.seq.relays() == Relays::Down {
            mm.angle += 2.0 * mm.speed * mm.dt_us as f64 / 1e6;
        }
    });
    assert_eq!(r, BendResult::WrongDirection);
    m.assert_all_off();
}

#[test]
fn encoder_fault_requires_zeroing() {
    let mut m = FakeMachine::new(params());
    m.start(90.0).unwrap();
    m.step(&mut |_| {});
    assert_eq!(
        m.seq.abort(BendResult::EncoderFault),
        BendResult::EncoderFault
    );
    m.assert_all_off();
    assert!(!m.seq.zeroed());
    assert_eq!(m.seq.fault(), None);
    assert_eq!(m.start(30.0), Err(StartError::NotZeroed));
    assert!(m.seq.set_zeroed(true));
    assert!(m.start(30.0).is_ok());
}

#[test]
fn implausible_angle_while_moving_is_encoder_fault() {
    let mut m = FakeMachine::new(params());
    let r = m.run_with(30.0, |mm| {
        if mm.seq.relays() == Relays::Down {
            mm.angle = -50.0;
        }
    });
    assert_eq!(r, BendResult::EncoderFault);
    assert!(!m.seq.zeroed());
}

#[test]
fn link_lost_when_idle_latches() {
    let mut seq = BendSequencer::new(params());
    seq.set_zeroed(true);
    assert_eq!(seq.abort(BendResult::LinkLost), BendResult::LinkLost);
    assert_eq!(seq.fault(), Some(BendResult::LinkLost));
    assert_eq!(
        seq.start(c(30.0), 0, 0),
        Err(StartError::Faulted(BendResult::LinkLost))
    );
}

mod props {
    use super::*;
    use proptest::prelude::*;

    #[derive(Debug, Clone)]
    enum Ev {
        Move(i16),
        Wait(u32),
        Start(u8),
        Stop,
        Abort(u8),
        Ack,
        Zero,
    }

    fn ev() -> impl Strategy<Value = Ev> {
        prop_oneof![
            8 => (-200i16..200).prop_map(Ev::Move),
            4 => (0u32..3_000_000).prop_map(Ev::Wait),
            2 => (0u8..130).prop_map(Ev::Start),
            1 => Just(Ev::Stop),
            1 => (0u8..9).prop_map(Ev::Abort),
            1 => Just(Ev::Ack),
            1 => Just(Ev::Zero),
        ]
    }

    const RESULTS: [BendResult; 9] = [
        BendResult::Done,
        BendResult::Stopped,
        BendResult::Stall,
        BendResult::Timeout,
        BendResult::EncoderFault,
        BendResult::Overtravel,
        BendResult::WrongDirection,
        BendResult::LinkLost,
        BendResult::Watchdog,
    ];

    proptest! {
        #![proptest_config(ProptestConfig::with_cases(512))]
        /// Whatever happens: relays are off whenever the sequencer is idle,
        /// up only while moving up, down only while moving down, and every
        /// finished bend leaves the relays off.
        #[test]
        fn relay_invariants(events in proptest::collection::vec(ev(), 1..300)) {
            let mut seq = BendSequencer::new(params());
            let mut t = 0u64;
            let mut angle = 0i64;
            // Observed relay history for the reverse dead time check.
            let mut prev = Relays::Off;
            let mut last_dir = Relays::Off;
            let mut off_at = 0u64;
            for e in events {
                let finished = match e {
                    Ev::Move(d) => { t += 1_000; angle += i64::from(d); seq.update(angle, t) }
                    Ev::Wait(us) => { t += u64::from(us); seq.update(angle, t) }
                    Ev::Start(deg) => { let _ = seq.start(c(f64::from(deg)), angle, t); seq.last_result() }
                    Ev::Stop => seq.stop(),
                    Ev::Abort(i) => Some(seq.abort(RESULTS[usize::from(i)])),
                    Ev::Ack => { seq.acknowledge(); None }
                    Ev::Zero => { if seq.set_zeroed(true) { angle = 0; } None }
                };
                let r = seq.relays();
                if r != prev {
                    if r == Relays::Off {
                        last_dir = prev;
                        off_at = t;
                    } else {
                        prop_assert_eq!(prev, Relays::Off, "direct reversal");
                        if last_dir != Relays::Off && last_dir != r {
                            prop_assert!(
                                t >= off_at + 50_000,
                                "{:?} after {:?} with only {} µs off", r, last_dir, t - off_at
                            );
                        }
                    }
                    prev = r;
                }
                match (seq.phase(), seq.relays()) {
                    (Phase::Idle, r) => prop_assert_eq!(r, Relays::Off),
                    // Off only while the reverse dead time runs.
                    (Phase::MovingUp { start_us, .. }, r) => {
                        if start_us > t {
                            prop_assert_eq!(r, Relays::Off);
                        } else {
                            prop_assert_eq!(r, Relays::Up);
                        }
                    }
                    (Phase::Dwell { .. }, r) => prop_assert_eq!(r, Relays::Off),
                    (Phase::MovingDown { .. }, r) => prop_assert_eq!(r, Relays::Down),
                }
                if finished.is_some() && !seq.phase().is_active() {
                    prop_assert_eq!(seq.relays(), Relays::Off);
                }
                if let Some(d) = seq.next_deadline() {
                    prop_assert!(seq.phase().is_active());
                    let _ = d;
                }
            }
        }
    }
}

#[test]
fn start_error_texts_are_german() {
    use std::string::ToString;
    assert_eq!(StartError::StopActive.to_string(), "STOPP ist gedrückt");
    assert_eq!(
        StartError::Inhibited.to_string(),
        "Einstellungen oder Dialog geöffnet"
    );
    assert_eq!(StartError::NotZeroed.to_string(), "Winkel nicht genullt");
}
