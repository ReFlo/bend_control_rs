//! Bend scenarios through the real control loop and the simulated machine
//! (virtual clock, stepped on the test thread).

mod common;

use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use bend_api::{Cmd, PhaseKind};
use bend_core::{BendResult, Relays, StartError};
use bend_ctl::sim::{SimConfig, SimIo, SimKill, SimWaker};
use bend_ctl::{
    Axis, ControlLoop, CtlEvent, Flow, InputEvent, InputLevels, Io, IoError, WaitUntil,
};
use common::{CPD, Rig, ctl_config, params, virtual_sim};

#[test]
fn full_cycle_done() {
    let mut r = Rig::virt();
    r.collect();
    assert!(r.has_event(&CtlEvent::Started));
    let t_start = r.sim.now_us();
    r.start_bend(90);
    assert_eq!(r.sim.relays(), Relays::Up);
    assert_eq!(r.snap().phase, PhaseKind::MovingUp);
    assert_eq!(r.snap().target, 90 * CPD);

    let mut last = Relays::Up;
    let (mut t_off, mut t_down) = (0, 0);
    let mut peak = 0;
    let end = t_start + 20_000_000;
    while r.finished().is_none() && r.sim.now_us() < end {
        r.step();
        let rl = r.sim.relays();
        let s = r.snap();
        assert_eq!(s.relays, rl);
        if rl != last {
            match (last, rl) {
                (Relays::Up, Relays::Off) => t_off = r.sim.now_us(),
                (Relays::Off, Relays::Down) => t_down = r.sim.now_us(),
                (Relays::Down, Relays::Off) => {}
                other => panic!("unexpected relay transition {other:?}"),
            }
            last = rl;
        }
        peak = peak.max(s.angle);
    }
    assert_eq!(r.finished(), Some(BendResult::Done));
    // Switched off exactly at target - tolerance (0.9° = 36 counts).
    assert_eq!(peak, 90 * CPD - 36);
    // 90° at 30 °/s = 3 s up.
    assert!(
        (2_960_000..3_010_000).contains(&(t_off - t_start)),
        "{t_off}"
    );
    // Dwell of 1 s with relays off before reversing.
    assert!(t_down - t_off >= 1_000_000);
    assert!(t_down - t_off < 1_011_000);
    let s = r.snap();
    assert_eq!(s.phase, PhaseKind::Idle);
    assert_eq!(s.relays, Relays::Off);
    assert_eq!(s.last_result, Some(BendResult::Done));
    assert!(s.angle <= CPD, "home at or below 1°: {}", s.angle);
    assert!(s.angle_zeroed);
    assert_eq!(s.lost_edges_angle, 0);
    assert_eq!(s.fault, None);
    assert!(s.link_ok);
    assert!(s.seq > 0);
}

#[test]
fn full_cycle_with_inertia() {
    let mut cfg = virtual_sim();
    cfg.inertia_tau_s = 0.05;
    let mut r = Rig::with(params(), cfg);
    r.start_bend(60);
    let (res, _) = r.run_to_finish(30_000_000);
    assert_eq!(res, Some(BendResult::Done));
    assert_eq!(r.snap().lost_edges_angle, 0);
}

#[test]
fn stall_when_beam_does_not_move() {
    let mut r = Rig::virt();
    r.sim.set_beam_jammed(true);
    let t0 = r.sim.now_us();
    r.start_bend(90);
    let (res, phase) = r.run_to_finish(5_000_000);
    assert_eq!(res, Some(BendResult::Stall));
    assert_eq!(phase, PhaseKind::MovingUp);
    let dt = r.sim.now_us() - t0;
    assert!((1_000_000..1_020_000).contains(&dt), "stall after {dt} µs");
    assert_eq!(r.sim.relays(), Relays::Off);
}

#[test]
fn timeout_moving_up() {
    let mut p = params();
    p.seq.max_move_us = 2_000_000;
    let mut r = Rig::with(p, virtual_sim());
    r.sim.set_beam_speed(10.0, 10.0);
    r.start_bend(90);
    let (res, phase) = r.run_to_finish(10_000_000);
    assert_eq!(res, Some(BendResult::Timeout));
    assert_eq!(phase, PhaseKind::MovingUp);
    assert_eq!(r.sim.relays(), Relays::Off);
    let a = r.snap().angle;
    assert!((19 * CPD..=21 * CPD).contains(&a), "angle {a}");
}

#[test]
fn timeout_moving_down() {
    let mut p = params();
    p.seq.max_move_us = 2_000_000;
    let mut r = Rig::with(p, virtual_sim());
    r.sim.set_beam_speed(10.0, 1.0);
    r.start_bend(10);
    let (res, phase) = r.run_to_finish(20_000_000);
    assert_eq!(res, Some(BendResult::Timeout));
    assert_eq!(phase, PhaseKind::MovingDown);
    assert_eq!(r.sim.relays(), Relays::Off);
}

#[test]
fn stop_in_every_phase_via_command_and_remote_edge() {
    for phase in [PhaseKind::MovingUp, PhaseKind::Dwell, PhaseKind::MovingDown] {
        for remote in [false, true] {
            let mut r = Rig::virt();
            r.start_bend(30);
            assert!(
                r.run_until(10_000_000, |s| s.phase == phase),
                "{phase:?} not reached"
            );
            // Let the phase run a little.
            for _ in 0..5 {
                r.step();
            }
            assert_eq!(r.snap().phase, phase);
            if remote {
                r.sim.press_remote_stop(Some(1_000));
            } else {
                r.send(Cmd::Stop);
            }
            r.step();
            // Off within the very same iteration.
            assert_eq!(r.sim.relays(), Relays::Off, "{phase:?} remote={remote}");
            let s = r.snap();
            assert_eq!(s.phase, PhaseKind::Idle);
            assert_eq!(s.relays, Relays::Off);
            assert_eq!(s.last_result, Some(BendResult::Stopped));
            assert_eq!(r.finished(), Some(BendResult::Stopped));
            if remote {
                assert!(s.remote_stop);
            }
            // Stays off.
            for _ in 0..10 {
                r.step();
                assert_eq!(r.sim.relays(), Relays::Off);
            }
        }
    }
}

#[test]
fn start_in_same_iteration_as_stop_is_rejected() {
    let mut r = Rig::virt();
    r.send(Cmd::ZeroAngle);
    r.send(Cmd::SetTarget(20 * CPD));
    r.send(Cmd::Stop);
    r.send(Cmd::Start);
    r.step();
    assert!(r.has_event(&CtlEvent::CommandRejected(Cmd::Start)));
    assert_eq!(r.sim.relays(), Relays::Off);
    assert_eq!(r.snap().phase, PhaseKind::Idle);
    // The next start works.
    r.send(Cmd::Start);
    r.step();
    assert_eq!(r.snap().phase, PhaseKind::MovingUp);
}

#[test]
fn remote_start_glitch_is_ignored_and_held_start_uses_target() {
    let mut r = Rig::virt();
    r.send(Cmd::ZeroAngle);
    r.send(Cmd::SetTarget(10 * CPD));
    r.step();
    // 100 µs glitch: shorter than the 300 µs re-check.
    r.sim.press_remote_start(Some(100));
    let t0 = r.sim.now_us();
    while r.sim.now_us() < t0 + 5_000 {
        r.step();
        assert_eq!(r.snap().phase, PhaseKind::Idle);
        assert_eq!(r.sim.relays(), Relays::Off);
    }
    assert!(r.has_event(&CtlEvent::RemoteStartIgnored));

    // Held for 2 ms: starts 300 µs after the edge with the stored target.
    let t1 = r.sim.now_us();
    r.sim.press_remote_start(Some(2_000));
    assert!(r.run_until(5_000, |s| s.phase == PhaseKind::MovingUp));
    let dt = r.sim.now_us() - t1;
    assert!((300..400).contains(&dt), "started after {dt} µs");
    assert_eq!(r.sim.relays(), Relays::Up);
    let (res, _) = r.run_to_finish(10_000_000);
    assert_eq!(res, Some(BendResult::Done));
}

#[test]
fn remote_start_cancelled_by_remote_stop() {
    let mut r = Rig::virt();
    r.send(Cmd::ZeroAngle);
    r.send(Cmd::SetTarget(10 * CPD));
    r.step();
    r.sim.press_remote_start(None);
    r.step(); // edge seen, re-check pending
    r.sim.press_remote_stop(Some(50));
    r.step();
    let t0 = r.sim.now_us();
    while r.sim.now_us() < t0 + 2_000 {
        r.step();
        assert_eq!(r.snap().phase, PhaseKind::Idle);
    }
    assert!(r.has_event(&CtlEvent::RemoteStartIgnored));
}

#[test]
fn lost_angle_edge_while_moving_is_encoder_fault() {
    for report_gap in [false, true] {
        let mut r = Rig::virt();
        r.start_bend(90);
        assert!(r.run_until(5_000_000, |s| s.angle > 10 * CPD));
        r.sim.inject_lost_edges(Axis::Angle, 1, report_gap);
        let (res, _) = r.run_to_finish(1_000_000);
        assert_eq!(res, Some(BendResult::EncoderFault), "gap={report_gap}");
        let s = r.snap();
        assert!(!s.angle_zeroed);
        assert!(s.lost_edges_angle >= 1);
        assert_eq!(r.sim.relays(), Relays::Off);
        // Not zeroed: start refused until zeroed again.
        r.send(Cmd::Start);
        r.step();
        assert!(r.has_event(&CtlEvent::StartRejected(StartError::NotZeroed)));
        r.send(Cmd::ZeroAngle);
        r.step();
        let s = r.snap();
        assert!(s.angle_zeroed);
        assert_eq!(s.lost_edges_angle, 0);
        assert_eq!(s.angle, 0);
        // Zeroing re-synchronised the decoder: the next bend is clean.
        r.send(Cmd::Start);
        let (res, _) = r.run_to_finish(20_000_000);
        assert_eq!(res, Some(BendResult::Done), "gap={report_gap}");
        assert_eq!(r.snap().lost_edges_angle, 0);
    }
}

#[test]
fn lost_angle_edge_while_idle_clears_zeroed() {
    let mut r = Rig::virt();
    r.send(Cmd::ZeroAngle);
    r.step();
    assert!(r.snap().angle_zeroed);
    r.sim.inject_lost_edges(Axis::Angle, 1, true);
    r.sim.move_beam_to(Some(5.0));
    assert!(r.run_until(2_000_000, |s| !s.angle_zeroed));
    assert!(r.has_event(&CtlEvent::EdgesLost(Axis::Angle)));
    assert_eq!(r.finished(), None);
    assert_eq!(r.snap().last_result, None);
}

#[test]
fn lost_length_edge_clears_length_zeroed() {
    let mut r = Rig::virt();
    r.send(Cmd::ZeroAngle);
    r.send(Cmd::ZeroLength);
    r.step();
    assert!(r.snap().length_zeroed);
    // Without a gap flag: found by the decoder.
    r.sim.inject_lost_edges(Axis::Length, 1, false);
    r.sim.move_stop_to(50.0);
    assert!(r.run_until(2_000_000, |s| !s.length_zeroed));
    assert!(r.has_event(&CtlEvent::EdgesLost(Axis::Length)));
    let s = r.snap();
    assert!(s.lost_edges_length >= 1);
    // The angle axis is unaffected.
    assert!(s.angle_zeroed);
    // Zeroing the length again clears it.
    r.send(Cmd::ZeroLength);
    r.step();
    let s = r.snap();
    assert!(s.length_zeroed);
    assert_eq!(s.lost_edges_length, 0);
    assert_eq!(s.length, 0);
}

#[test]
fn length_follows_the_stop() {
    let mut r = Rig::virt();
    r.send(Cmd::ZeroLength);
    r.step();
    r.sim.move_stop_to(123.0);
    assert!(r.run_until(5_000_000, |s| s.length == 123 * 80));
    r.sim.move_stop_to(100.5);
    assert!(r.run_until(5_000_000, |s| s.length == 8040));
    assert!(r.snap().length_zeroed);
}

#[test]
fn wrong_relay_wiring_is_wrong_direction() {
    let mut r = Rig::virt();
    r.sim.set_relays_reversed(true);
    r.start_bend(90);
    let (res, _) = r.run_to_finish(5_000_000);
    assert_eq!(res, Some(BendResult::WrongDirection));
    let s = r.snap();
    assert_eq!(s.fault, Some(BendResult::WrongDirection));
    assert_eq!(r.sim.relays(), Relays::Off);
    // Latched until acknowledged.
    r.send(Cmd::Start);
    r.step();
    assert!(r.has_event(&CtlEvent::StartRejected(StartError::Faulted(
        BendResult::WrongDirection
    ))));
    r.send(Cmd::Acknowledge);
    r.step();
    assert_eq!(r.snap().fault, None);
}

#[test]
fn zeroing_and_params_refused_while_moving() {
    let mut r = Rig::virt();
    r.start_bend(90);
    assert!(r.run_until(5_000_000, |s| s.angle > 5 * CPD));
    r.send(Cmd::ZeroAngle);
    r.send(Cmd::ZeroLength);
    r.send(Cmd::SetParams(params()));
    r.send(Cmd::Acknowledge);
    r.step();
    for c in [
        Cmd::ZeroAngle,
        Cmd::ZeroLength,
        Cmd::SetParams(params()),
        Cmd::Acknowledge,
    ] {
        assert!(r.has_event(&CtlEvent::CommandRejected(c)), "{c:?}");
    }
    let s = r.snap();
    assert!(s.angle > 5 * CPD);
    assert_eq!(s.phase, PhaseKind::MovingUp);
    assert_eq!(r.sim.relays(), Relays::Up);
}

#[test]
fn set_params_applies_encoder_inversion() {
    let mut r = Rig::virt();
    let mut p = params();
    p.angle_invert = true;
    p.length_invert = true;
    r.send(Cmd::SetParams(p));
    r.send(Cmd::ZeroAngle);
    r.send(Cmd::ZeroLength);
    r.step();
    r.sim.move_beam_to(Some(5.0));
    r.sim.move_stop_to(10.0);
    assert!(r.run_until(2_000_000, |s| s.angle == -5 * CPD && s.length == -800));
    assert!(
        r.events
            .iter()
            .all(|e| !matches!(e, CtlEvent::CommandRejected(_)))
    );
}

#[test]
fn shutdown_event_exits_with_relays_off() {
    let mut r = Rig::virt();
    r.start_bend(90);
    assert!(r.run_until(5_000_000, |s| s.angle > CPD));
    assert_eq!(r.sim.relays(), Relays::Up);
    r.sim.signal_shutdown();
    assert_eq!(r.step(), Flow::Exit);
    assert_eq!(r.sim.relays(), Relays::Off);
    let reader = r.lp.reader();
    assert!(reader.is_running());
    drop(r.lp);
    assert!(!reader.is_running());
    assert!(!reader.read().link_ok);
    let mut ev = Vec::new();
    while let Some(e) = r.h.try_event() {
        ev.push(e);
    }
    assert!(ev.contains(&CtlEvent::Exited));
}

#[test]
fn dropping_the_handle_exits() {
    let mut r = Rig::virt();
    r.start_bend(90);
    r.step();
    assert_eq!(r.sim.relays(), Relays::Up);
    let Rig { mut lp, h, sim, .. } = r;
    drop(h);
    assert_eq!(lp.iterate().expect("iterate"), Flow::Exit);
    assert_eq!(sim.relays(), Relays::Off);
}

/// Io wrapper that panics in `wait` when armed.
struct PanicIo {
    inner: SimIo,
    armed: Arc<AtomicBool>,
}

impl Io for PanicIo {
    type Waker = SimWaker;
    type Kill = SimKill;
    fn now_us(&self) -> u64 {
        self.inner.now_us()
    }
    fn set_relays(&mut self, relays: Relays) -> Result<(), IoError> {
        self.inner.set_relays(relays)
    }
    fn wait(&mut self, until: WaitUntil, events: &mut [InputEvent]) -> Result<usize, IoError> {
        assert!(!self.armed.load(Ordering::Relaxed), "injected panic");
        self.inner.wait(until, events)
    }
    fn read_levels(&mut self) -> Result<InputLevels, IoError> {
        self.inner.read_levels()
    }
    fn waker(&self) -> Result<SimWaker, IoError> {
        self.inner.waker()
    }
    fn relay_kill(&self) -> Result<SimKill, IoError> {
        self.inner.relay_kill()
    }
}

#[test]
fn panic_unwinding_switches_relays_off() {
    let (inner, sim) = SimIo::new(SimConfig {
        clock: bend_ctl::sim::SimClock::Virtual,
        ..SimConfig::default()
    });
    let armed = Arc::new(AtomicBool::new(false));
    let io = PanicIo {
        inner,
        armed: Arc::clone(&armed),
    };
    let (mut lp, mut h) = ControlLoop::new(io, params(), ctl_config()).expect("loop");
    h.send(Cmd::ZeroAngle).expect("send");
    h.send(Cmd::SetTarget(90 * CPD)).expect("send");
    h.send(Cmd::Start).expect("send");
    for _ in 0..10 {
        lp.iterate().expect("iterate");
    }
    assert_eq!(sim.relays(), Relays::Up);
    armed.store(true, Ordering::Relaxed);
    let res = catch_unwind(AssertUnwindSafe(move || -> Result<Flow, IoError> {
        loop {
            lp.iterate()?;
        }
    }));
    assert!(res.is_err());
    assert_eq!(sim.relays(), Relays::Off);
    let mut exited = false;
    while let Some(e) = h.try_event() {
        exited |= e == CtlEvent::Exited;
    }
    assert!(exited);
}
