//! McuLink against the fake MCU over an in-memory pipe.

mod common;

use std::thread;
use std::time::{Duration, Instant};

use bend_api::{Backend, BendResult, Cmd, Machine, MachineEvent, PhaseKind, Relays, StartError};
use bend_link::{LinkConfig, McuLink, SerialConnector, link_params};
use bend_proto::{HostMsg, PROTO_VERSION, UART_BAUD};
use common::*;

fn is_diag(e: &MachineEvent, needle: &str) -> bool {
    matches!(e, MachineEvent::Diagnostic(t) if t.contains(needle))
}

#[test]
fn handshake_sends_hello_then_params() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    let s = r.link.snapshot();
    assert_eq!(s.backend, Some(Backend::Mcu));
    assert_eq!(s.firmware, Some((0, 1, 0)));
    assert!(wait_until(SOON, || r.fake.view().params_set));
    let log = r.fake.log();
    assert_eq!(
        log[0],
        HostMsg::Hello {
            proto: PROTO_VERSION
        }
    );
    assert!(log.contains(&HostMsg::SetParams(link_params(&machine_params()))));
    // No target set yet: none sent.
    assert!(!log.iter().any(|m| matches!(m, HostMsg::SetTarget { .. })));
    // Status frames keep arriving and the gap between them is measured.
    let seq0 = r.link.snapshot().seq;
    assert!(wait_snapshot(&r.link, SOON, |s| s.seq > seq0 + 10 && s.max_latency_us > 0));
    assert!(r.link.snapshot().link_ok);
    assert_eq!(r.link.stats().connects, 1);
}

#[test]
fn full_bend_runs_to_done() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    prepare(&mut r, 400);
    r.link.send(Cmd::Start);
    let mut max_angle = 0;
    let mut saw_up = false;
    let mut saw_down = false;
    let until = Instant::now() + SOON;
    let done = loop {
        let s = r.link.snapshot();
        max_angle = max_angle.max(s.angle);
        saw_up |= s.phase == PhaseKind::MovingUp && s.relays == Relays::Up;
        saw_down |= s.phase == PhaseKind::MovingDown && s.relays == Relays::Down;
        if let Some(e) = r.events.wait_for(&r.link, Duration::ZERO, |e| {
            matches!(e, MachineEvent::Finished(_))
        }) {
            break Some(e);
        }
        if Instant::now() >= until {
            break None;
        }
        thread::sleep(Duration::from_millis(2));
    };
    assert_eq!(done, Some(MachineEvent::Finished(BendResult::Done)));
    assert!(saw_up && saw_down);
    assert!(max_angle >= 396, "max angle {max_angle}");
    assert!(wait_snapshot(&r.link, SOON, |s| s.relays == Relays::Off
        && s.phase == PhaseKind::Idle
        && s.last_result == Some(BendResult::Done)));
    assert_eq!(r.link.snapshot().target, 400);
    assert!(r.fake.log().contains(&HostMsg::Start { target: 400 }));
}

#[test]
fn stop_ends_a_running_bend() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    prepare(&mut r, 4000);
    r.link.send(Cmd::Start);
    assert!(wait_snapshot(&r.link, SOON, |s| s.phase
        == PhaseKind::MovingUp
        && s.angle > 50));
    r.link.send(Cmd::Stop);
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| matches!(e, MachineEvent::Finished(_)));
    assert_eq!(e, Some(MachineEvent::Finished(BendResult::Stopped)));
    assert_eq!(r.fake.view().relays, Relays::Off);
    assert!(wait_snapshot(&r.link, SOON, |s| s.relays == Relays::Off));
    assert!(r.fake.log().contains(&HostMsg::Stop));
}

#[test]
fn start_is_rejected_without_zeroing_or_target() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    // No target stored yet: nothing to start.
    r.link.send(Cmd::Start);
    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(e, MachineEvent::CommandRejected(_))
    });
    assert_eq!(e, Some(MachineEvent::CommandRejected(Cmd::Start)));

    r.link.send(Cmd::SetTarget(400));
    r.link.send(Cmd::Start);
    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(e, MachineEvent::StartRejected(_))
    });
    assert_eq!(e, Some(MachineEvent::StartRejected(StartError::NotZeroed)));
    assert_eq!(r.fake.view().relays, Relays::Off);
}

#[test]
fn mcu_command_rejection_names_the_command() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    prepare(&mut r, 4000);
    r.link.send(Cmd::Start);
    assert!(wait_snapshot(&r.link, SOON, |s| s.phase.is_active()));
    r.link.send(Cmd::ZeroAngle);
    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(e, MachineEvent::CommandRejected(_))
    });
    assert_eq!(e, Some(MachineEvent::CommandRejected(Cmd::ZeroAngle)));
    r.link.send(Cmd::Stop);
    assert!(
        r.events
            .wait_for(&r.link, SOON, |e| *e
                == MachineEvent::Finished(BendResult::Stopped))
            .is_some()
    );
}

#[test]
fn missing_heartbeat_makes_the_mcu_stop_with_link_lost() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    prepare(&mut r, 4000);
    r.link.send(Cmd::Start);
    assert!(wait_snapshot(&r.link, SOON, |s| s.relays == Relays::Up));
    // Host → MCU direction dead, MCU → host still alive.
    r.ctl.mute_host_to_device(true);
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| matches!(e, MachineEvent::Finished(_)));
    assert_eq!(e, Some(MachineEvent::Finished(BendResult::LinkLost)));
    assert!(wait_snapshot(&r.link, SOON, |s| s.fault
        == Some(BendResult::LinkLost)
        && s.relays == Relays::Off));
    let v = r.fake.view();
    assert_eq!(v.relays, Relays::Off);
    assert_eq!(v.link_lost_count, 1);

    // Heartbeats come back; the latched fault can be acknowledged.
    r.ctl.mute_host_to_device(false);
    thread::sleep(Duration::from_millis(100));
    r.link.send(Cmd::Acknowledge);
    assert!(wait_snapshot(&r.link, SOON, |s| s.fault.is_none()));
}

#[test]
fn stop_overtakes_queued_commands_and_cancels_queued_start() {
    let fake = FakeConfig {
        // The writes are held back on purpose; do not trip the MCU timeout.
        link_timeout: Duration::from_secs(3),
        ..FakeConfig::default()
    };
    let mut r = rig(fake, link_config());
    up(&mut r);
    assert!(wait_until(SOON, || r.fake.view().params_set));
    let before = r.fake.log().len();
    // Block the link thread in a write (next heartbeat), then queue.
    r.ctl.hold_host_to_device(true);
    thread::sleep(Duration::from_millis(200));
    r.link.send(Cmd::SetTarget(100));
    r.link.send(Cmd::Start);
    r.link.send(Cmd::Stop);
    r.ctl.hold_host_to_device(false);

    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(e, MachineEvent::CommandRejected(_))
    });
    assert_eq!(e, Some(MachineEvent::CommandRejected(Cmd::Start)));
    assert!(wait_until(SOON, || r
        .fake
        .log()
        .contains(&HostMsg::SetTarget { target: 100 })));
    let log = r.fake.log()[before..].to_vec();
    let stop = log.iter().position(|m| *m == HostMsg::Stop);
    let target = log
        .iter()
        .position(|m| *m == HostMsg::SetTarget { target: 100 });
    assert!(stop.is_some() && stop < target, "log: {log:?}");
    assert!(
        !log.iter().any(|m| matches!(m, HostMsg::Start { .. })),
        "log: {log:?}"
    );
    // A start queued after the stop runs normally (here: not zeroed).
    r.link.send(Cmd::Start);
    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(e, MachineEvent::StartRejected(_))
    });
    assert_eq!(e, Some(MachineEvent::StartRejected(StartError::NotZeroed)));
}

#[test]
fn corrupted_bytes_are_skipped() {
    let fake = FakeConfig {
        garbage_every: Some(3),
        ..FakeConfig::default()
    };
    let mut r = rig(fake, link_config());
    up(&mut r);
    prepare(&mut r, 400);
    r.link.send(Cmd::Start);
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| matches!(e, MachineEvent::Finished(_)));
    assert_eq!(e, Some(MachineEvent::Finished(BendResult::Done)));
    assert!(r.link.stats().rx_errors > 0);
    assert!(r.link.snapshot().link_ok);
    let all = r.events.history(&r.link);
    assert!(!all.contains(&MachineEvent::LinkDown), "{all:?}");
    // The garbage frames were reported (rate-limited).
    assert!(
        all.iter().any(|e| is_diag(e, "Fehlerhafter Rahmen")),
        "{all:?}"
    );
}

#[test]
fn reconnects_after_the_pipe_breaks() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    r.link.send(Cmd::SetTarget(123));
    assert!(wait_until(SOON, || r
        .fake
        .log()
        .contains(&HostMsg::SetTarget { target: 123 })));

    r.ctl.break_link();
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| *e == MachineEvent::LinkDown);
    assert_eq!(e, Some(MachineEvent::LinkDown));
    assert!(!r.link.snapshot().link_ok);
    // While down: zeroing is refused, the target is kept.
    r.link.send(Cmd::ZeroAngle);
    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(e, MachineEvent::CommandRejected(_))
    });
    assert_eq!(e, Some(MachineEvent::CommandRejected(Cmd::ZeroAngle)));
    r.link.send(Cmd::SetTarget(124));

    // "Plug in" again.
    let (fake2, _ctl2) = attach(&r.feed, FakeConfig::default());
    up(&mut r);
    assert!(wait_until(SOON, || {
        let log = fake2.log();
        log.contains(&HostMsg::SetParams(link_params(&machine_params())))
            && log.contains(&HostMsg::SetTarget { target: 124 })
    }));
    assert_eq!(
        fake2.log()[0],
        HostMsg::Hello {
            proto: PROTO_VERSION
        }
    );
    assert_eq!(r.link.stats().connects, 2);
    assert_eq!(r.link.snapshot().target, 124);
}

#[test]
fn status_timeout_reports_link_down() {
    let cfg = LinkConfig {
        status_timeout: Duration::from_millis(100),
        ..LinkConfig::default()
    };
    let mut r = rig(FakeConfig::default(), cfg);
    up(&mut r);
    r.fake.pause_status(true);
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| *e == MachineEvent::LinkDown);
    assert_eq!(e, Some(MachineEvent::LinkDown));
    assert!(!r.link.snapshot().link_ok);
    let all = r.events.history(&r.link);
    let diag = all.iter().position(|e| is_diag(e, "Keine Statusmeldung"));
    let down = all.iter().position(|e| *e == MachineEvent::LinkDown);
    assert!(diag.is_some() && diag < down, "{all:?}");
    // No new status, no reconnect (no new device queued): stays down.
    thread::sleep(Duration::from_millis(300));
    assert!(!r.link.snapshot().link_ok);
}

#[test]
fn version_mismatch_is_reported_and_link_stays_down() {
    let fake = FakeConfig {
        proto: PROTO_VERSION + 1,
        ..FakeConfig::default()
    };
    let mut r = rig(fake, link_config());
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| is_diag(e, "Protokollversion"));
    assert!(e.is_some(), "events: {:?}", r.events.seen);
    thread::sleep(Duration::from_millis(300));
    let all = r.events.history(&r.link);
    assert!(!all.contains(&MachineEvent::LinkUp), "{all:?}");
    let s = r.link.snapshot();
    assert!(!s.link_ok);
    assert_eq!(s.firmware, Some((0, 1, 0)));
    assert!(
        !r.fake
            .log()
            .iter()
            .any(|m| matches!(m, HostMsg::SetParams(_)))
    );
    assert_eq!(r.link.stats().connects, 0);
}

#[test]
fn shutdown_sends_stop_and_rejects_later_commands() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    assert!(wait_until(SOON, || r.fake.view().params_set));
    r.link.shutdown();
    assert!(
        wait_until(SOON, || r.fake.log().last() == Some(&HostMsg::Stop)),
        "{:?}",
        r.fake.log()
    );
    assert!(!r.link.snapshot().link_ok);
    r.link.send(Cmd::ZeroAngle);
    r.link.send(Cmd::Stop);
    let all = r.events.all(&r.link).to_vec();
    assert!(all.contains(&MachineEvent::CommandRejected(Cmd::ZeroAngle)));
    assert!(!all.contains(&MachineEvent::CommandRejected(Cmd::Stop)));
}

#[test]
fn missing_serial_port_is_reported_once_and_retried() {
    let cfg = LinkConfig {
        backoff_min: Duration::from_millis(10),
        backoff_max: Duration::from_millis(20),
        ..LinkConfig::default()
    };
    let mut link = McuLink::spawn(
        SerialConnector::new("bend-link-no-such-port", UART_BAUD),
        machine_params(),
        cfg,
    )
    .expect("spawn");
    let mut events = Events::default();
    let e = events.wait_for(&link, SOON, |e| is_diag(e, "nicht erreichbar"));
    assert!(e.is_some(), "{:?}", events.seen);
    thread::sleep(Duration::from_millis(200));
    let all = events.all(&link).to_vec();
    assert!(
        !all.iter().any(|e| is_diag(e, "nicht erreichbar")),
        "reported again: {all:?}"
    );
    assert!(!link.snapshot().link_ok);
    link.send(Cmd::Start);
    link.send(Cmd::Stop);
    assert!(
        events
            .wait_for(&link, SOON, |e| *e
                == MachineEvent::CommandRejected(Cmd::Start))
            .is_some()
    );
    let t = Instant::now();
    link.shutdown();
    assert!(t.elapsed() < Duration::from_secs(2));
}

#[test]
fn lost_stop_frame_is_repeated_until_confirmed() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    prepare(&mut r, 4000);
    r.link.send(Cmd::Start);
    assert!(wait_snapshot(&r.link, SOON, |s| s.phase
        == PhaseKind::MovingUp
        && s.angle > 50));
    // The first `Stop` frame is lost on the line.
    r.fake.drop_stops(1);
    let t = Instant::now();
    r.link.send(Cmd::Stop);
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| matches!(e, MachineEvent::Finished(_)));
    assert_eq!(e, Some(MachineEvent::Finished(BendResult::Stopped)));
    // Repeated with the next heartbeat (50 ms), with slack for slow CI.
    assert!(t.elapsed() < Duration::from_secs(1), "{:?}", t.elapsed());
    let v = r.fake.view();
    assert_eq!(v.dropped_stops, 1);
    assert_eq!(v.relays, Relays::Off);
    // Once a status confirms the stop, it is no longer repeated.
    assert!(wait_until(SOON, || {
        let n = r.fake.view().stops;
        thread::sleep(Duration::from_millis(300));
        r.fake.view().stops == n
    }));
}

#[test]
fn start_right_after_stop_is_not_cancelled_by_stop_repeats() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    prepare(&mut r, 4000);
    r.link.send(Cmd::Start);
    assert!(wait_snapshot(&r.link, SOON, |s| s.phase
        == PhaseKind::MovingUp
        && s.angle > 50));
    r.link.send(Cmd::Stop);
    r.link.send(Cmd::Start);
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| matches!(e, MachineEvent::Finished(_)));
    assert_eq!(e, Some(MachineEvent::Finished(BendResult::Stopped)));
    // The new bend keeps running (a full move takes ~2 s).
    thread::sleep(Duration::from_millis(300));
    assert!(r.link.snapshot().phase.is_active());
    assert_eq!(r.fake.view().relays, Relays::Up);
    let all = r.events.all(&r.link).to_vec();
    assert!(
        !all.iter().any(|e| matches!(e, MachineEvent::Finished(_))),
        "{all:?}"
    );
    let log = r.fake.log();
    let last_stop = log.iter().rposition(|m| *m == HostMsg::Stop);
    let last_start = log
        .iter()
        .rposition(|m| *m == HostMsg::Start { target: 4000 });
    assert!(last_stop < last_start, "{log:?}");
    r.link.send(Cmd::Stop);
    assert!(
        r.events
            .wait_for(&r.link, SOON, |e| *e
                == MachineEvent::Finished(BendResult::Stopped))
            .is_some()
    );
}

#[test]
fn stop_pressed_while_link_is_down_is_sent_on_reconnect() {
    let cfg = LinkConfig {
        status_timeout: Duration::from_millis(100),
        backoff_min: Duration::from_millis(300),
        ..LinkConfig::default()
    };
    let mut r = rig(FakeConfig::default(), cfg);
    up(&mut r);
    // MCU → host stalls: the host gives the link up.
    r.fake.pause_status(true);
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| *e == MachineEvent::LinkDown);
    assert_eq!(e, Some(MachineEvent::LinkDown));
    // STOP during the reconnect back-off must not be discarded.
    r.link.send(Cmd::Stop);
    thread::sleep(Duration::from_millis(400));
    let (fake2, _ctl2) = attach(&r.feed, FakeConfig::default());
    up(&mut r);
    let log = fake2.log();
    assert_eq!(log.first(), Some(&HostMsg::Stop), "{log:?}");
    assert!(log.contains(&HostMsg::Hello {
        proto: PROTO_VERSION
    }));
}

#[test]
fn link_lost_during_a_bend_stops_the_mcu() {
    let cfg = LinkConfig {
        status_timeout: Duration::from_millis(100),
        ..LinkConfig::default()
    };
    let mut r = rig(FakeConfig::default(), cfg);
    up(&mut r);
    prepare(&mut r, 4000);
    r.link.send(Cmd::Start);
    assert!(wait_snapshot(&r.link, SOON, |s| s.relays == Relays::Up));
    // MCU → host stalls; heartbeats still reach the MCU, so it would
    // keep running on its own.
    r.fake.pause_status(true);
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| *e == MachineEvent::LinkDown);
    assert_eq!(e, Some(MachineEvent::LinkDown));
    let all = r.events.history(&r.link);
    assert!(
        all.iter().any(|e| is_diag(e, "wegen Verbindungsverlust")),
        "{all:?}"
    );
    assert!(wait_until(SOON, || r.fake.view().relays == Relays::Off));
    assert!(r.fake.log().contains(&HostMsg::Stop));
    // Not confirmed on the old connection: repeated first on the next.
    let (fake2, _ctl2) = attach(&r.feed, FakeConfig::default());
    up(&mut r);
    let log = fake2.log();
    assert_eq!(log.first(), Some(&HostMsg::Stop), "{log:?}");
}

#[test]
fn mcu_restart_without_link_loss_resends_params_and_target() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    prepare(&mut r, 400);
    assert!(wait_until(SOON, || r.fake.view().params_set));
    let n = r.fake.view().set_params;
    // Let the status sequence number grow a bit first.
    thread::sleep(Duration::from_millis(200));
    r.fake.restart();
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| is_diag(e, "neu gestartet"));
    assert!(e.is_some(), "{:?}", r.events.seen);
    assert!(wait_until(SOON, || {
        let v = r.fake.view();
        v.params_set && v.set_params > n
    }));
    assert!(wait_until(SOON, || r
        .fake
        .log()
        .iter()
        .filter(|m| **m == HostMsg::SetTarget { target: 400 })
        .count()
        >= 2));
    assert!(wait_snapshot(&r.link, SOON, |s| !s.angle_zeroed));
    let all = r.events.history(&r.link);
    assert!(!all.contains(&MachineEvent::LinkDown), "{all:?}");
    assert!(r.link.snapshot().link_ok);
    assert!(r.link.stats().status_lost < 100, "{:?}", r.link.stats());
    // After zeroing again the machine starts normally.
    r.link.send(Cmd::ZeroAngle);
    assert!(wait_snapshot(&r.link, SOON, |s| s.angle_zeroed));
    r.link.send(Cmd::Start);
    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(
            e,
            MachineEvent::Finished(_) | MachineEvent::StartRejected(_)
        )
    });
    assert_eq!(e, Some(MachineEvent::Finished(BendResult::Done)));
}

#[test]
fn rejected_session_params_are_sent_again() {
    let (connector, feed) = bend_link::mem::MemConnector::new();
    let (fake, _ctl) = attach(&feed, FakeConfig::default());
    // As if the MCU were still running a bend when the session starts.
    fake.reject_params(1);
    let mut link = McuLink::spawn(connector, machine_params(), link_config()).expect("spawn");
    let mut events = Events::default();
    assert!(
        events
            .wait_for(&link, SOON, |e| *e == MachineEvent::LinkUp)
            .is_some()
    );
    assert!(wait_until(SOON, || fake.view().params_set));
    let v = fake.view();
    assert_eq!(v.rejected_params, 1);
    assert!(v.set_params >= 2, "{v:?}");
    let sent = fake
        .log()
        .iter()
        .filter(|m| **m == HostMsg::SetParams(link_params(&machine_params())))
        .count();
    assert!(sent >= 2, "{:?}", fake.log());
    let all = events.history(&link);
    assert!(
        all.iter().any(|e| is_diag(e, "die Parameter abgelehnt")),
        "{all:?}"
    );
    // Sent by the link itself: not reported as an operator command.
    assert!(
        !all.iter()
            .any(|e| matches!(e, MachineEvent::CommandRejected(Cmd::SetParams(_)))),
        "{all:?}"
    );
    link.shutdown();
}

#[test]
fn start_inhibit_is_sent_at_session_start_on_change_and_on_reconnect() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    // Session start: Hello, SetParams, then the (cleared) inhibit.
    assert!(wait_until(SOON, || r
        .fake
        .log()
        .contains(&HostMsg::InhibitStart { on: false })));
    assert!(!r.fake.view().start_inhibited);
    let log = r.fake.log();
    let params = log.iter().position(|m| matches!(m, HostMsg::SetParams(_)));
    let inhibit = log
        .iter()
        .position(|m| *m == HostMsg::InhibitStart { on: false });
    assert!(params < inhibit, "{log:?}");
    // The snapshot shows what the MCU reports.
    assert!(wait_snapshot(&r.link, SOON, |s| !s.start_inhibited));

    // Every change goes out; a start is then refused by the MCU.
    prepare(&mut r, 400);
    r.link.send(Cmd::InhibitStart(true));
    assert!(wait_until(SOON, || r.fake.view().start_inhibited));
    assert!(wait_snapshot(&r.link, SOON, |s| s.start_inhibited));
    r.link.send(Cmd::Start);
    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(
            e,
            MachineEvent::StartRejected(_) | MachineEvent::Finished(_)
        )
    });
    assert_eq!(e, Some(MachineEvent::StartRejected(StartError::Inhibited)));
    // STOP is still sent and handled while inhibited.
    let stops = r.fake.view().stops;
    r.link.send(Cmd::Stop);
    assert!(wait_until(SOON, || r.fake.view().stops > stops));

    // Changed while the link is down: kept and sent on the next session.
    r.ctl.break_link();
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| *e == MachineEvent::LinkDown);
    assert_eq!(e, Some(MachineEvent::LinkDown));
    r.link.send(Cmd::InhibitStart(false));
    r.link.send(Cmd::InhibitStart(true));
    let (fake2, _ctl2) = attach(&r.feed, FakeConfig::default());
    up(&mut r);
    let all = r.events.history(&r.link);
    assert!(
        !all.iter()
            .any(|e| matches!(e, MachineEvent::CommandRejected(Cmd::InhibitStart(_)))),
        "{all:?}"
    );
    assert!(wait_until(SOON, || fake2
        .log()
        .contains(&HostMsg::InhibitStart { on: true })));
    assert!(fake2.view().start_inhibited);
    assert!(
        !fake2.log().contains(&HostMsg::InhibitStart { on: false }),
        "{:?}",
        fake2.log()
    );
    assert!(wait_snapshot(&r.link, SOON, |s| s.start_inhibited));
}

#[test]
fn a_lost_start_inhibit_frame_is_repaired_from_the_status() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    prepare(&mut r, 400);
    assert!(wait_until(SOON, || !r.fake.view().start_inhibited));
    assert!(wait_snapshot(&r.link, SOON, |s| !s.start_inhibited));

    // Stuck off: the operator opens a dialog, the frame is lost. The
    // status still shows the MCU uninhibited, so the host sends it again
    // and a start is refused.
    r.fake.drop_inhibits(1);
    r.link.send(Cmd::InhibitStart(true));
    assert!(wait_until(SOON, || r.fake.view().dropped_inhibits == 1));
    assert!(wait_until(SOON, || r.fake.view().start_inhibited));
    assert!(r.fake.log().contains(&HostMsg::InhibitStart { on: true }));
    assert!(wait_snapshot(&r.link, SOON, |s| s.start_inhibited));
    r.link.send(Cmd::Start);
    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(
            e,
            MachineEvent::StartRejected(_) | MachineEvent::Finished(_)
        )
    });
    assert_eq!(e, Some(MachineEvent::StartRejected(StartError::Inhibited)));
    assert_eq!(r.fake.view().relays, Relays::Off);

    // Stuck on: the dialog is closed, the frame is lost. Repaired as
    // well, and the next start runs.
    r.fake.drop_inhibits(1);
    r.link.send(Cmd::InhibitStart(false));
    assert!(wait_until(SOON, || r.fake.view().dropped_inhibits == 2));
    assert!(wait_until(SOON, || !r.fake.view().start_inhibited));
    assert!(wait_snapshot(&r.link, SOON, |s| !s.start_inhibited));
    r.link.send(Cmd::Start);
    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(
            e,
            MachineEvent::StartRejected(_) | MachineEvent::Finished(_)
        )
    });
    assert_eq!(e, Some(MachineEvent::Finished(BendResult::Done)));

    // Once the states agree, nothing is repeated.
    let sent = |r: &Rig| {
        r.fake
            .log()
            .iter()
            .filter(|m| matches!(m, HostMsg::InhibitStart { .. }))
            .count()
    };
    let before = sent(&r);
    thread::sleep(Duration::from_millis(300));
    assert_eq!(sent(&r), before, "{:?}", r.fake.log());
}

#[test]
fn start_inhibit_is_sent_again_after_an_mcu_restart() {
    let mut r = rig(FakeConfig::default(), link_config());
    up(&mut r);
    prepare(&mut r, 400);
    assert!(wait_until(SOON, || r
        .fake
        .log()
        .contains(&HostMsg::InhibitStart { on: false })));
    thread::sleep(Duration::from_millis(200));
    // The MCU comes back inhibited; the host must clear it again.
    r.fake.restart();
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| is_diag(e, "neu gestartet"));
    assert!(e.is_some(), "{:?}", r.events.seen);
    assert!(wait_until(SOON, || r
        .fake
        .log()
        .iter()
        .filter(|m| **m == HostMsg::InhibitStart { on: false })
        .count()
        >= 2));
    assert!(wait_until(SOON, || !r.fake.view().start_inhibited));
    r.link.send(Cmd::ZeroAngle);
    assert!(wait_snapshot(&r.link, SOON, |s| s.angle_zeroed));
    r.link.send(Cmd::Start);
    let e = r.events.wait_for(&r.link, SOON, |e| {
        matches!(
            e,
            MachineEvent::Finished(_) | MachineEvent::StartRejected(_)
        )
    });
    assert_eq!(e, Some(MachineEvent::Finished(BendResult::Done)));
}
