//! The control loop on its own thread behind `bend_api::Machine`:
//! concurrent snapshot reads, supervisor, real-time simulator.

mod common;

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use bend_api::{Backend, Cmd, Machine, MachineEvent, PhaseKind};
use bend_core::{BendResult, Relays};
use bend_ctl::sim::{SimClock, SimConfig, SimIo, spawn_sim_with};
use bend_ctl::{ControlMachine, CtlConfig, Io};
use common::{CPD, ctl_config, params, virtual_sim};

/// Polls events until `pred` matches one (or the real-time timeout).
fn wait_event(m: &dyn Machine, timeout: Duration, pred: impl Fn(&MachineEvent) -> bool) -> bool {
    let end = Instant::now() + timeout;
    while Instant::now() < end {
        match m.try_event() {
            Some(e) if pred(&e) => return true,
            Some(_) => {}
            None => thread::sleep(Duration::from_millis(1)),
        }
    }
    false
}

fn wait_snapshot(
    m: &dyn Machine,
    timeout: Duration,
    pred: impl Fn(&bend_api::Snapshot) -> bool,
) -> bool {
    let end = Instant::now() + timeout;
    while Instant::now() < end {
        if pred(&m.snapshot()) {
            return true;
        }
        thread::sleep(Duration::from_millis(1));
    }
    false
}

#[test]
fn snapshots_are_consistent_under_concurrent_reads() {
    let (machine, _sim) = spawn_sim_with(params(), virtual_sim(), ctl_config()).expect("spawn");
    let reader = machine.reader();
    let done = Arc::new(AtomicBool::new(false));
    let readers: Vec<_> = (0..3)
        .map(|_| {
            let reader = reader.clone();
            let done = Arc::clone(&done);
            thread::spawn(move || {
                let mut last_seq = 0;
                let mut reads = 0u64;
                while !done.load(Ordering::Relaxed) {
                    let s = reader.read();
                    assert!(s.seq >= last_seq, "seq went backwards");
                    last_seq = s.seq;
                    // Relays and phase are published together.
                    match s.relays {
                        Relays::Up => assert_eq!(s.phase, PhaseKind::MovingUp, "{s:?}"),
                        Relays::Down => assert_eq!(s.phase, PhaseKind::MovingDown, "{s:?}"),
                        Relays::Off => {}
                    }
                    if s.phase == PhaseKind::MovingUp {
                        assert!(s.angle_zeroed);
                    }
                    assert_eq!(s.backend, Some(Backend::Sim));
                    reads += 1;
                }
                reads
            })
        })
        .collect();
    for _ in 0..3 {
        machine.send(Cmd::ZeroAngle);
        machine.send(Cmd::SetTarget(30 * CPD));
        machine.send(Cmd::Start);
        assert!(wait_event(&machine, Duration::from_secs(20), |e| {
            *e == MachineEvent::Finished(BendResult::Done)
        }));
    }
    done.store(true, Ordering::Relaxed);
    for r in readers {
        assert!(r.join().expect("reader panicked") > 0);
    }
    let s = machine.snapshot();
    assert_eq!(s.last_result, Some(BendResult::Done));
    assert!(s.link_ok);
}

#[test]
fn supervisor_switches_relays_off_when_the_loop_stalls() {
    // A bend that runs "forever": jammed beam, no stall / timeout limits.
    let mut p = params();
    p.seq.stall_timeout_us = 1_000_000_000_000;
    p.seq.max_move_us = 1_000_000_000_000;
    let (io, sim) = SimIo::new(virtual_sim());
    sim.set_beam_jammed(true);
    let kill = io.relay_kill().expect("kill");
    let fired = Arc::new(AtomicU32::new(0));
    let fired2 = Arc::clone(&fired);
    let policy = move |_stale: Duration| {
        fired2.fetch_add(1, Ordering::SeqCst);
        bend_ctl::RelayKill::relays_off(&kill);
    };
    let cfg = CtlConfig {
        supervisor_timeout_us: Some(50_000),
        ..ctl_config()
    };
    let mut machine =
        ControlMachine::spawn_with(io, p, cfg, Box::new(policy), Box::new(|| {})).expect("spawn");
    machine.send(Cmd::ZeroAngle);
    machine.send(Cmd::SetTarget(90 * CPD));
    machine.send(Cmd::Start);
    assert!(wait_snapshot(&machine, Duration::from_secs(5), |s| {
        s.phase == PhaseKind::MovingUp
    }));
    assert_eq!(sim.relays(), Relays::Up);
    let kills_before = sim.relay_kills();

    // The control thread hangs for 500 ms.
    sim.freeze(Duration::from_millis(500));
    let end = Instant::now() + Duration::from_secs(5);
    while fired.load(Ordering::SeqCst) == 0 && Instant::now() < end {
        thread::sleep(Duration::from_millis(1));
    }
    assert!(fired.load(Ordering::SeqCst) >= 1, "supervisor did not fire");
    // Switched off by the independent path, even though the loop hangs.
    assert_eq!(sim.relays(), Relays::Off);
    assert!(sim.relay_kills() > kills_before);

    // When the loop runs again it latches the watchdog fault.
    assert!(wait_event(&machine, Duration::from_secs(5), |e| {
        *e == MachineEvent::Finished(BendResult::Watchdog)
    }));
    let s = machine.snapshot();
    assert_eq!(s.fault, Some(BendResult::Watchdog));
    assert_eq!(s.relays, Relays::Off);
    assert_eq!(sim.relays(), Relays::Off);

    machine.send(Cmd::Acknowledge);
    assert!(wait_snapshot(&machine, Duration::from_secs(5), |s| s
        .fault
        .is_none()));
    machine.shutdown();
    assert_eq!(sim.relays(), Relays::Off);
    assert!(!machine.snapshot().link_ok);
}

#[test]
fn real_time_simulator_runs_a_bend() {
    let mut p = params();
    p.seq.dwell_us = 50_000;
    let sim_cfg = SimConfig {
        clock: SimClock::RealTime,
        up_speed_deg_s: 60.0,
        down_speed_deg_s: 60.0,
        ..SimConfig::default()
    };
    let (machine, sim) = spawn_sim_with(p, sim_cfg, ctl_config()).expect("spawn");
    let mut machine: Box<dyn Machine> = Box::new(machine);
    assert!(wait_event(machine.as_ref(), Duration::from_secs(5), |e| {
        *e == MachineEvent::LinkUp
    }));
    machine.send(Cmd::ZeroAngle);
    machine.send(Cmd::SetTarget(3 * CPD));
    machine.send(Cmd::Start);
    assert!(wait_event(machine.as_ref(), Duration::from_secs(10), |e| {
        *e == MachineEvent::Finished(BendResult::Done)
    }));
    let s = machine.snapshot();
    assert_eq!(s.phase, PhaseKind::Idle);
    assert!(s.angle <= CPD);
    assert!(s.angle_zeroed);
    assert_eq!(s.backend, Some(Backend::Sim));

    // Remote STOP while moving (held: the GUI panel button).
    machine.send(Cmd::SetTarget(100 * CPD));
    machine.send(Cmd::Start);
    assert!(wait_snapshot(
        machine.as_ref(),
        Duration::from_secs(5),
        |s| { s.angle > 2 * CPD }
    ));
    sim.press_remote_stop(Some(5_000));
    assert!(wait_event(machine.as_ref(), Duration::from_secs(5), |e| {
        *e == MachineEvent::Finished(BendResult::Stopped)
    }));
    assert_eq!(sim.relays(), Relays::Off);

    machine.shutdown();
    assert_eq!(sim.relays(), Relays::Off);
    assert!(wait_event(machine.as_ref(), Duration::from_secs(1), |e| {
        *e == MachineEvent::LinkDown
    }));
    // Commands after shutdown are rejected, STOP still switches off.
    machine.send(Cmd::Start);
    assert!(wait_event(machine.as_ref(), Duration::from_secs(1), |e| {
        *e == MachineEvent::CommandRejected(Cmd::Start)
    }));
    machine.send(Cmd::Stop);
    assert_eq!(sim.relays(), Relays::Off);
}

#[test]
fn spawn_sim_default_and_drop_switches_off() {
    let (machine, sim) = bend_ctl::sim::spawn_sim(params()).expect("spawn");
    assert_eq!(machine.snapshot().backend, Some(Backend::Sim));
    machine.send(Cmd::ZeroAngle);
    machine.send(Cmd::SetTarget(90 * CPD));
    machine.send(Cmd::Start);
    // Default configuration includes the 50 ms supervisor; a loaded CI
    // machine may trip it, so only wait for the bend to start or a fault.
    assert!(wait_snapshot(&machine, Duration::from_secs(5), |s| {
        s.phase == PhaseKind::MovingUp || s.fault.is_some()
    }));
    drop(machine);
    assert_eq!(sim.relays(), Relays::Off);
}
