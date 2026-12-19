use super::*;
use bend_core::Phase;
use bend_proto::{FrameReader, HEARTBEAT_PERIOD_MS, LinkParams, MAX_FRAME, decode, encode};

const FW: (u8, u8, u8) = (0, 1, 0);

fn seq_params() -> SeqParams {
    SeqParams {
        tolerance: 36,
        home: 40,
        dwell_us: 1_000_000,
        stall_timeout_us: 1_000_000,
        stall_min: 200,
        max_move_us: 30_000_000,
        reverse_deadtime_us: 50_000,
        max_angle: 4800,
        overtravel_margin: 200,
        wrong_direction_margin: 80,
        min_plausible: -1200,
    }
}

fn link_params() -> LinkParams {
    LinkParams {
        seq: seq_params(),
        angle_invert: false,
        length_invert: false,
    }
}

/// Controller plus simulated hardware counters, inputs and a host that
/// sends heartbeats.
struct Rig {
    c: Controller,
    now: u64,
    raw_angle: u16,
    raw_length: u16,
    inputs: Inputs,
    host_alive: bool,
    last_heartbeat: u64,
}

impl Rig {
    fn new() -> Self {
        // Start close to the 16-bit wrap to exercise the unwrapping.
        let raw_angle = 65_500;
        let raw_length = 10;
        Self {
            c: Controller::new(raw_angle, raw_length, FW),
            now: 0,
            raw_angle,
            raw_length,
            inputs: Inputs::default(),
            host_alive: true,
            last_heartbeat: 0,
        }
    }

    fn tick(&mut self) -> Relays {
        self.now += TICK_US;
        if self.host_alive
            && self.now - self.last_heartbeat >= u64::from(HEARTBEAT_PERIOD_MS) * 1_000
        {
            self.last_heartbeat = self.now;
            self.c.on_frame(Ok(HostMsg::Heartbeat { seq: 0 }), self.now);
        }
        self.c
            .tick(self.now, self.raw_angle, self.raw_length, self.inputs)
    }

    fn ticks(&mut self, n: usize) -> Relays {
        let mut r = self.c.relays();
        for _ in 0..n {
            r = self.tick();
        }
        r
    }

    fn msg(&mut self, m: HostMsg) -> Relays {
        self.c.on_frame(Ok(m), self.now)
    }

    fn move_angle(&mut self, delta: i64) {
        self.raw_angle = (i64::from(self.raw_angle) + delta).rem_euclid(65_536) as u16;
    }

    fn move_length(&mut self, delta: i64) {
        self.raw_length = (i64::from(self.raw_length) + delta).rem_euclid(65_536) as u16;
    }

    /// Session start as the host does it: parameters, zeroing, start
    /// inhibit cleared (the operator is on the main page).
    fn ready(&mut self) {
        self.msg(HostMsg::SetParams(link_params()));
        self.msg(HostMsg::ZeroAngle);
        self.msg(HostMsg::InhibitStart { on: false });
        self.tick();
        assert!(self.events().is_empty());
    }

    fn events(&mut self) -> Vec<McuMsg> {
        core::iter::from_fn(|| self.c.pop_event()).collect()
    }

    /// Moves the beam with the relays like a real machine (10 counts per
    /// tick) until `done` (returns `true`) or the tick budget is used up
    /// (returns `false`).
    fn run_machine(&mut self, max_ticks: usize, mut done: impl FnMut(&Self) -> bool) -> bool {
        for _ in 0..max_ticks {
            match self.c.relays() {
                Relays::Up => self.move_angle(10),
                Relays::Down => self.move_angle(-10),
                Relays::Off => {}
            }
            self.tick();
            if done(self) {
                return true;
            }
        }
        false
    }

    /// Lets the machine move for `n` ticks.
    fn drive(&mut self, n: usize) {
        self.run_machine(n, |_| false);
    }
}

#[test]
fn version_parsing() {
    assert_eq!(parse_u8("0"), 0);
    assert_eq!(parse_u8("17"), 17);
    assert_eq!(parse_u8("255"), 255);
    assert_eq!(parse_u8("256"), 255);
    assert_eq!(parse_u8("3-beta"), 3);
    assert_eq!(parse_u8(""), 0);
    assert_eq!(firmware_version("1", "2", "3"), (1, 2, 3));
    const V: (u8, u8, u8) = firmware_version(
        env!("CARGO_PKG_VERSION_MAJOR"),
        env!("CARGO_PKG_VERSION_MINOR"),
        env!("CARGO_PKG_VERSION_PATCH"),
    );
    assert_eq!(
        std::format!("{}.{}.{}", V.0, V.1, V.2),
        env!("CARGO_PKG_VERSION")
    );
}

#[test]
fn link_watch_is_disarmed_until_first_frame_and_fires_once() {
    let mut w = LinkWatch::new();
    assert!(!w.is_up());
    assert!(!w.poll(10_000_000));
    w.feed(1_000);
    assert!(w.is_up());
    assert!(!w.poll(1_000 + LINK_TIMEOUT_US));
    assert!(w.poll(1_001 + LINK_TIMEOUT_US));
    assert!(!w.is_up());
    assert!(!w.poll(10 * LINK_TIMEOUT_US));
    w.feed(5_000_000);
    assert!(w.is_up());
    assert!(!w.poll(4_000_000), "time going backwards must not fire");
}

#[test]
fn start_debounce_needs_release_and_300us() {
    let mut d = StartDebounce::new();
    // Active from power-up: never fires.
    for t in 0..100 {
        assert!(!d.update(true, t * TICK_US));
    }
    assert!(!d.update(false, 10_000));
    assert!(!d.update(true, 10_100)); // first active sample
    assert!(!d.update(true, 10_200));
    assert!(!d.update(true, 10_300));
    assert!(d.update(true, 10_400)); // 300 µs active
    // Held: only one start per press.
    for t in 0..100 {
        assert!(!d.update(true, 10_500 + t * TICK_US));
    }
    assert!(!d.update(false, 30_000));
    assert!(!d.update(true, 30_100));
    assert!(d.update(true, 30_400));
}

#[test]
fn start_debounce_rejects_glitches() {
    let mut d = StartDebounce::new();
    d.update(false, 0);
    let mut t = 0;
    for _ in 0..50 {
        // 200 µs active, then a 100 µs gap: never 300 µs in one piece.
        for _ in 0..3 {
            t += TICK_US;
            assert!(!d.update(true, t));
        }
        t += TICK_US;
        assert!(!d.update(false, t));
    }
}

#[test]
fn event_queue_drops_oldest() {
    let mut q = EventQueue::new();
    assert!(q.is_empty());
    for i in 0..(EVENT_CAPACITY as u16 + 3) {
        q.push(McuMsg::Hello {
            proto: i,
            firmware: FW,
        });
    }
    assert_eq!(q.len(), EVENT_CAPACITY);
    assert_eq!(q.dropped(), 3);
    for i in 3..(EVENT_CAPACITY as u16 + 3) {
        assert_eq!(
            q.pop(),
            Some(McuMsg::Hello {
                proto: i,
                firmware: FW
            })
        );
    }
    assert_eq!(q.pop(), None);
}

#[test]
fn hello_is_answered_with_versions() {
    let mut r = Rig::new();
    r.msg(HostMsg::Hello {
        proto: PROTO_VERSION,
    });
    assert_eq!(
        r.events(),
        [McuMsg::Hello {
            proto: PROTO_VERSION,
            firmware: FW
        }]
    );
}

#[test]
fn start_refused_without_params_or_zeroing() {
    let mut r = Rig::new();
    r.tick();
    // Zeroed, but no parameters.
    r.msg(HostMsg::ZeroAngle);
    r.msg(HostMsg::Start { target: 1000 });
    assert_eq!(r.events(), [McuMsg::StartRejected(StartError::NotZeroed)]);
    assert_eq!(r.tick(), Relays::Off);

    // Parameters, but not zeroed (inhibit cleared, so the zeroing is
    // what refuses the start).
    let mut r = Rig::new();
    r.msg(HostMsg::SetParams(link_params()));
    r.msg(HostMsg::InhibitStart { on: false });
    r.msg(HostMsg::Start { target: 1000 });
    assert_eq!(r.events(), [McuMsg::StartRejected(StartError::NotZeroed)]);
    assert_eq!(r.tick(), Relays::Off);
    assert!(r.c.params_set());
}

#[test]
fn full_bend_across_counter_wrap() {
    let mut r = Rig::new();
    r.ready();
    assert_eq!(r.c.angle(), 0);
    assert_eq!(r.msg(HostMsg::Start { target: 2000 }), Relays::Up);
    assert_eq!(r.c.target(), Some(2000));

    assert!(r.run_machine(1_000, |r| r.c.relays() != Relays::Up));
    assert!(matches!(r.c.sequencer().phase(), Phase::Dwell { .. }));
    assert!(r.c.angle() >= 2000 - 36);
    // The raw counter wrapped from 65 500 past 0.
    assert!(r.raw_angle < 65_500);

    // Dwell 1 s, then down to home.
    assert!(r.run_machine(20_000, |r| r.c.relays() == Relays::Down));
    assert!(r.run_machine(1_000, |r| !r.c.sequencer().phase().is_active()));
    assert!(r.c.angle() <= 40);
    assert_eq!(r.events(), [McuMsg::Finished(BendResult::Done)]);
    assert_eq!(r.c.relays(), Relays::Off);
}

#[test]
fn length_axis_is_extended_inverted_and_zeroed() {
    let mut r = Rig::new();
    r.move_length(-30);
    r.tick();
    assert_eq!(r.c.length(), -30);
    r.msg(HostMsg::SetParams(LinkParams {
        length_invert: true,
        ..link_params()
    }));
    assert_eq!(r.c.length(), 30);
    r.msg(HostMsg::ZeroLength);
    assert_eq!(r.c.length(), 0);
    for _ in 0..100 {
        r.move_length(-1_000);
        r.tick();
    }
    assert_eq!(r.c.length(), 100_000);
    let st = r.c.status(r.now);
    assert!(st.length_zeroed);
    assert_eq!(st.length, 100_000);
}

#[test]
fn host_stop_switches_off_at_once() {
    let mut r = Rig::new();
    r.ready();
    r.msg(HostMsg::Start { target: 2000 });
    r.drive(10);
    assert_eq!(r.msg(HostMsg::Stop), Relays::Off);
    assert_eq!(r.events(), [McuMsg::Finished(BendResult::Stopped)]);
    assert_eq!(r.tick(), Relays::Off);
}

#[test]
fn remote_stop_edge_and_level() {
    let mut r = Rig::new();
    r.ready();
    r.msg(HostMsg::Start { target: 2000 });
    r.drive(10);
    // EXTI edge.
    assert_eq!(r.c.remote_stop(), Relays::Off);
    assert_eq!(r.events(), [McuMsg::Finished(BendResult::Stopped)]);
    // The edge counts as "STOP active" until the next tick samples the
    // released input again.
    assert_eq!(r.tick(), Relays::Off);

    // Level seen by the tick.
    r.msg(HostMsg::Start { target: 2000 });
    r.drive(10);
    r.inputs.remote_stop = true;
    assert_eq!(r.tick(), Relays::Off);
    assert_eq!(r.events(), [McuMsg::Finished(BendResult::Stopped)]);
    assert!(r.c.status(r.now).remote_stop);

    // Start while STOP is held: refused before the relays switch on.
    assert_eq!(r.msg(HostMsg::Start { target: 2000 }), Relays::Off);
    assert_eq!(r.events(), [McuMsg::StartRejected(StartError::StopActive)]);
    assert!(!r.c.sequencer().phase().is_active());
    r.inputs.remote_stop = false;
    r.tick();
    assert_eq!(r.msg(HostMsg::Start { target: 2000 }), Relays::Up);
}

#[test]
fn remote_start_refused_while_stop_held() {
    let mut r = Rig::new();
    r.ready();
    r.msg(HostMsg::SetTarget { target: 1500 });
    r.inputs.remote_stop = true;
    r.ticks(5);
    r.inputs.remote_start = true;
    assert_eq!(r.ticks(10), Relays::Off);
    assert_eq!(r.events(), [McuMsg::StartRejected(StartError::StopActive)]);
    assert!(!r.c.sequencer().phase().is_active());
}

#[test]
fn restart_after_stop_in_down_movement_waits_for_reverse_deadtime() {
    let mut r = Rig::new();
    r.ready();
    r.msg(HostMsg::Start { target: 500 });
    assert!(r.run_machine(30_000, |r| r.c.relays() == Relays::Down));
    r.drive(5);
    assert_eq!(r.msg(HostMsg::Stop), Relays::Off);
    assert_eq!(r.events(), [McuMsg::Finished(BendResult::Stopped)]);
    let t_off = r.now;
    // Immediate restart: accepted, but UP stays off for the dead time.
    assert_eq!(r.msg(HostMsg::Start { target: 500 }), Relays::Off);
    assert!(r.c.sequencer().phase().is_active());
    let mut t_up = None;
    for _ in 0..2_000 {
        if r.tick() == Relays::Up {
            t_up = Some(r.now);
            break;
        }
    }
    let dt = t_up.expect("UP after the dead time") - t_off;
    assert!(
        (50_000..=50_000 + TICK_US).contains(&dt),
        "UP after {dt} µs"
    );
    assert!(r.events().is_empty());
}

#[test]
fn remote_start_uses_stored_target() {
    let mut r = Rig::new();
    r.ready();
    r.ticks(5); // input released
    // No target yet.
    r.inputs.remote_start = true;
    r.ticks(5);
    assert_eq!(
        r.events(),
        [McuMsg::StartRejected(StartError::TargetOutOfRange)]
    );
    assert_eq!(r.c.relays(), Relays::Off);
    r.inputs.remote_start = false;
    r.ticks(2);

    r.msg(HostMsg::SetTarget { target: 1500 });
    assert_eq!(r.c.relays(), Relays::Off, "SetTarget must not start");
    r.inputs.remote_start = true;
    assert_eq!(r.ticks(3), Relays::Off, "debounce");
    assert_eq!(r.ticks(1), Relays::Up);
    match r.c.sequencer().phase() {
        Phase::MovingUp { target, .. } => assert_eq!(target, 1500),
        p => panic!("unexpected phase {p:?}"),
    }
    assert!(r.events().is_empty());
}

#[test]
fn remote_start_refused_when_not_ready() {
    let mut r = Rig::new();
    r.msg(HostMsg::SetTarget { target: 1500 });
    r.ticks(2);
    r.inputs.remote_start = true;
    r.ticks(5);
    assert_eq!(r.events(), [McuMsg::StartRejected(StartError::NotZeroed)]);
    assert_eq!(r.c.relays(), Relays::Off);
}

#[test]
fn link_loss_aborts_and_latches() {
    let mut r = Rig::new();
    // No host frame since reset: no link supervision yet.
    r.host_alive = false;
    r.ticks(5_000);
    assert!(r.c.sequencer().fault().is_none());

    r.host_alive = true;
    r.ready();
    assert!(r.c.link_up());
    r.msg(HostMsg::Start { target: 4000 });
    r.drive(10);
    r.host_alive = false;
    let lost_at = r.now;
    // The beam stands still (no stall before 1 s): only the link timeout
    // can switch off.
    let mut n = 0;
    while r.tick() != Relays::Off {
        n += 1;
        assert!(n < 10_000, "link loss not detected");
    }
    let elapsed = r.now - lost_at;
    assert!(elapsed > LINK_TIMEOUT_US - u64::from(HEARTBEAT_PERIOD_MS) * 1_000);
    assert!(elapsed <= LINK_TIMEOUT_US + TICK_US);
    assert_eq!(r.events(), [McuMsg::Finished(BendResult::LinkLost)]);
    assert_eq!(r.c.sequencer().fault(), Some(BendResult::LinkLost));
    assert!(!r.c.link_up());

    // Host is back: start refused until acknowledged.
    r.host_alive = true;
    r.tick();
    r.msg(HostMsg::Start { target: 1000 });
    assert_eq!(
        r.events(),
        [McuMsg::StartRejected(StartError::Faulted(
            BendResult::LinkLost
        ))]
    );
    r.msg(HostMsg::Acknowledge);
    assert_eq!(r.msg(HostMsg::Start { target: 1000 }), Relays::Up);
}

#[test]
fn link_loss_while_idle_latches_without_finished() {
    let mut r = Rig::new();
    r.ready();
    r.host_alive = false;
    r.ticks(3_000);
    assert_eq!(r.c.sequencer().fault(), Some(BendResult::LinkLost));
    assert!(r.events().is_empty());
}

#[test]
fn invalid_frames_count_but_do_not_feed_the_link() {
    let mut r = Rig::new();
    r.ready();
    r.host_alive = false;
    for _ in 0..30 {
        r.ticks(100);
        r.c.on_frame(Err(FrameError::Crc), r.now);
    }
    assert_eq!(r.c.rx_errors(), 30);
    assert_eq!(r.c.sequencer().fault(), Some(BendResult::LinkLost));
    r.c.rx_error();
    assert_eq!(r.c.status(r.now).rx_errors, 31);
}

#[test]
fn commands_rejected_while_running() {
    let mut r = Rig::new();
    r.ready();
    r.msg(HostMsg::Start { target: 2000 });
    r.drive(5);
    r.msg(HostMsg::SetParams(link_params()));
    r.msg(HostMsg::ZeroAngle);
    r.msg(HostMsg::Acknowledge);
    r.msg(HostMsg::Start { target: 2000 });
    assert_eq!(
        r.events(),
        [
            McuMsg::CommandRejected,
            McuMsg::CommandRejected,
            McuMsg::CommandRejected,
            McuMsg::StartRejected(StartError::Busy),
        ]
    );
    assert_eq!(r.c.relays(), Relays::Up);
    assert!(r.c.angle() > 0, "ZeroAngle while running must be ignored");
}

#[test]
fn set_params_with_too_short_reverse_deadtime_is_rejected() {
    let mut r = Rig::new();
    let mut p = link_params();
    p.seq.dwell_us = 0;
    p.seq.reverse_deadtime_us = 0;
    r.msg(HostMsg::SetParams(p));
    assert_eq!(r.events(), [McuMsg::CommandRejected]);
    assert!(!r.c.params_set(), "unsafe parameters must not count as set");
    p.seq.reverse_deadtime_us = bend_core::MIN_REVERSE_DEADTIME_US - 1;
    r.msg(HostMsg::SetParams(p));
    assert_eq!(r.events(), [McuMsg::CommandRejected]);
    assert!(r.c.sequencer().params().reverse_deadtime_us >= bend_core::MIN_REVERSE_DEADTIME_US);
    // A valid set afterwards is accepted.
    r.ready();
    assert!(r.c.params_set());
}

#[test]
fn watchdog_abort_latches() {
    let mut r = Rig::new();
    r.c.abort(BendResult::Watchdog);
    assert!(r.events().is_empty());
    r.ready();
    r.msg(HostMsg::Start { target: 1000 });
    assert_eq!(
        r.events(),
        [McuMsg::StartRejected(StartError::Faulted(
            BendResult::Watchdog
        ))]
    );
}

#[test]
fn inverted_angle_counts_the_other_way() {
    let mut r = Rig::new();
    r.msg(HostMsg::SetParams(LinkParams {
        angle_invert: true,
        ..link_params()
    }));
    r.msg(HostMsg::ZeroAngle);
    r.move_angle(-100);
    r.tick();
    assert_eq!(r.c.angle(), 100);
}

#[test]
fn outgoing_sends_events_then_status() {
    let mut r = Rig::new();
    r.ready();
    r.msg(HostMsg::Hello {
        proto: PROTO_VERSION,
    });
    r.msg(HostMsg::Start { target: 9999 });
    let b = r.c.outgoing(r.now);
    let msgs = b.as_slice();
    assert_eq!(msgs.len(), 3);
    assert!(matches!(msgs[0], McuMsg::Hello { .. }));
    assert_eq!(msgs[1], McuMsg::StartRejected(StartError::TargetOutOfRange));
    let McuMsg::Status(s0) = msgs[2] else {
        panic!("status expected")
    };
    assert!(s0.params_set && s0.angle_zeroed && !s0.length_zeroed);
    assert_eq!(s0.relays, Relays::Off);
    assert_eq!(s0.phase, 0);
    assert_eq!(s0.uptime_us, r.now);

    let b = r.c.outgoing(r.now);
    let [McuMsg::Status(s1)] = b.as_slice() else {
        panic!("only a status expected")
    };
    assert_eq!(s1.seq, s0.seq.wrapping_add(1));
}

#[test]
fn outgoing_is_bounded_and_every_message_fits_a_frame() {
    let mut r = Rig::new();
    for _ in 0..20 {
        r.msg(HostMsg::Hello { proto: 1 });
    }
    let b = r.c.outgoing(r.now);
    assert_eq!(b.as_slice().len(), EVENT_CAPACITY + 1);
    assert_eq!(r.c.events_dropped(), 20 - EVENT_CAPACITY as u32);
    let mut out = [0u8; MAX_FRAME];
    for m in b.as_slice() {
        assert!(encode(m, &mut out).is_ok());
    }
}

#[test]
fn frames_from_the_wire_are_dispatched() {
    let mut r = Rig::new();
    let mut wire = Vec::new();
    let mut out = [0u8; MAX_FRAME];
    for m in [
        HostMsg::SetParams(link_params()),
        HostMsg::ZeroAngle,
        HostMsg::InhibitStart { on: false },
        HostMsg::Start { target: 1200 },
    ] {
        wire.extend_from_slice(encode(&m, &mut out).unwrap());
    }
    // A corrupted frame in between.
    wire.extend_from_slice(&[7, 7, 7, 0]);
    let mut rx = FrameReader::new();
    for b in wire {
        if let Some(frame) = rx.push(b) {
            let msg = frame.and_then(decode::<HostMsg>);
            r.c.on_frame(msg, r.now);
        }
    }
    assert_eq!(r.c.relays(), Relays::Up);
    assert_eq!(r.c.rx_errors(), 1);
    assert!(r.c.link_up());
}

#[test]
fn time_never_runs_backwards() {
    let mut r = Rig::new();
    r.ready();
    r.ticks(10);
    let t = r.now;
    r.c.on_frame(Ok(HostMsg::Heartbeat { seq: 1 }), 0);
    assert_eq!(r.c.status(0).uptime_us, t);
}

#[test]
fn starts_inhibited_after_reset_until_the_host_clears_it() {
    let mut r = Rig::new();
    assert!(r.c.start_inhibited());
    // Reported in every status, so the host can repair a lost frame.
    assert!(r.c.status(r.now).start_inhibited);
    r.msg(HostMsg::SetParams(link_params()));
    r.msg(HostMsg::ZeroAngle);
    r.msg(HostMsg::Start { target: 1000 });
    assert_eq!(r.events(), [McuMsg::StartRejected(StartError::Inhibited)]);
    assert_eq!(r.tick(), Relays::Off);
    r.msg(HostMsg::InhibitStart { on: false });
    assert!(!r.c.start_inhibited());
    assert!(!r.c.status(r.now).start_inhibited);
    assert_eq!(r.msg(HostMsg::Start { target: 1000 }), Relays::Up);
    assert!(r.events().is_empty());
}

#[test]
fn inhibit_refuses_remote_and_host_start_but_never_stop() {
    let mut r = Rig::new();
    r.ready();
    r.msg(HostMsg::SetTarget { target: 1500 });
    r.msg(HostMsg::InhibitStart { on: true });
    r.ticks(5); // input released
    // Remote START: refused once per press, no relay.
    r.inputs.remote_start = true;
    assert_eq!(r.ticks(10), Relays::Off);
    assert_eq!(r.events(), [McuMsg::StartRejected(StartError::Inhibited)]);
    r.inputs.remote_start = false;
    r.ticks(2);
    // Host start: refused, too.
    assert_eq!(r.msg(HostMsg::Start { target: 1500 }), Relays::Off);
    assert_eq!(r.events(), [McuMsg::StartRejected(StartError::Inhibited)]);

    // Cleared: the next press starts.
    r.msg(HostMsg::InhibitStart { on: false });
    r.inputs.remote_start = true;
    assert_eq!(r.ticks(5), Relays::Up);
    r.inputs.remote_start = false;
    assert!(r.events().is_empty());

    // Inhibit while running: the bend continues, host STOP ends it.
    r.msg(HostMsg::InhibitStart { on: true });
    r.drive(5);
    assert_eq!(r.c.relays(), Relays::Up);
    assert_eq!(r.msg(HostMsg::Stop), Relays::Off);
    assert_eq!(r.events(), [McuMsg::Finished(BendResult::Stopped)]);

    // Remote STOP while inhibited, too.
    r.msg(HostMsg::InhibitStart { on: false });
    assert_eq!(r.msg(HostMsg::Start { target: 1500 }), Relays::Up);
    r.msg(HostMsg::InhibitStart { on: true });
    assert_eq!(r.c.remote_stop(), Relays::Off);
    assert_eq!(r.events(), [McuMsg::Finished(BendResult::Stopped)]);
}
