//! A fake STM32: runs the real `bend_core::BendSequencer` with a simple
//! beam model behind the serial protocol on an in-memory pipe.

#![allow(dead_code)]

use std::io::{self, Read, Write};
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use bend_api::{Cmd, Machine, MachineEvent, MachineParams, Snapshot};
use bend_core::{BendResult, BendSequencer, Relays, SeqParams, StartError};
use bend_link::mem::{PipeControl, PipeEnd, duplex};
use bend_link::{LinkConfig, McuLink, mem::MemConnector};
use bend_proto::{
    FrameReader, HostMsg, MAX_FRAME, McuMsg, PROTO_VERSION, STATUS_PERIOD_MS, Status, decode,
    encode,
};

/// Generous timeout for anything that should happen "soon" (slow CI).
pub const SOON: Duration = Duration::from_secs(5);

pub fn seq_params() -> SeqParams {
    SeqParams {
        tolerance: 4,
        home: 10,
        dwell_us: 50_000,
        stall_timeout_us: 2_000_000,
        stall_min: 20,
        max_move_us: 10_000_000,
        reverse_deadtime_us: 50_000,
        max_angle: 4800,
        overtravel_margin: 200,
        wrong_direction_margin: 80,
        min_plausible: -1200,
    }
}

pub fn machine_params() -> MachineParams {
    MachineParams {
        seq: seq_params(),
        angle_divisor: 10.0,
        length_divisor: 20.0,
        angle_invert: false,
        length_invert: true,
    }
}

/// Link timing for the tests: tolerant status timeout (slow CI runners).
pub fn link_config() -> LinkConfig {
    LinkConfig {
        status_timeout: Duration::from_secs(1),
        ..LinkConfig::default()
    }
}

#[derive(Debug, Clone, Copy)]
pub struct FakeConfig {
    /// Protocol version answered to `Hello`.
    pub proto: u16,
    /// Heartbeat timeout of the fake MCU.
    pub link_timeout: Duration,
    /// Beam speed: µs per count.
    pub us_per_count: u64,
    /// Inject garbage and a corrupted frame after every n-th status frame.
    pub garbage_every: Option<u32>,
}

impl Default for FakeConfig {
    fn default() -> Self {
        FakeConfig {
            proto: PROTO_VERSION,
            link_timeout: Duration::from_millis(u64::from(bend_proto::LINK_TIMEOUT_MS)),
            us_per_count: 500,
            garbage_every: None,
        }
    }
}

/// State of the fake MCU visible to the tests.
#[derive(Debug, Clone, Copy, Default)]
pub struct FakeView {
    pub angle: i64,
    pub relays: Relays,
    pub fault: Option<BendResult>,
    pub params_set: bool,
    pub link_lost_count: u32,
    pub rx_errors: u32,
    /// `Stop` frames swallowed by [`FakeMcu::drop_stops`].
    pub dropped_stops: u32,
    /// `SetParams` refused by [`FakeMcu::reject_params`].
    pub rejected_params: u32,
    /// `InhibitStart` frames swallowed by [`FakeMcu::drop_inhibits`].
    pub dropped_inhibits: u32,
    /// Number of `Stop` frames handled.
    pub stops: u32,
    /// Number of `SetParams` frames handled (accepted or rejected).
    pub set_params: u32,
    /// Starts inhibited (like the real MCU: `true` after a reset).
    pub start_inhibited: bool,
}

struct FakeShared {
    stop: AtomicBool,
    pause_status: AtomicBool,
    /// Swallow this many of the next `Stop` frames (lost on the line).
    drop_stops: AtomicU32,
    /// Swallow this many of the next `InhibitStart` frames.
    drop_inhibits: AtomicU32,
    /// Refuse this many of the next `SetParams` (as while a bend runs).
    reject_params: AtomicU32,
    /// Reset all state with the pipe left open (MCU reset button).
    restart: AtomicBool,
    log: Mutex<Vec<HostMsg>>,
    view: Mutex<FakeView>,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

pub struct FakeMcu {
    shared: Arc<FakeShared>,
    thread: Option<JoinHandle<()>>,
}

impl FakeMcu {
    pub fn spawn(end: PipeEnd, cfg: FakeConfig) -> FakeMcu {
        let shared = Arc::new(FakeShared {
            stop: AtomicBool::new(false),
            pause_status: AtomicBool::new(false),
            drop_stops: AtomicU32::new(0),
            drop_inhibits: AtomicU32::new(0),
            reject_params: AtomicU32::new(0),
            restart: AtomicBool::new(false),
            log: Mutex::new(Vec::new()),
            view: Mutex::new(FakeView::default()),
        });
        let s = shared.clone();
        let thread = thread::spawn(move || run(end, cfg, &s));
        FakeMcu {
            shared,
            thread: Some(thread),
        }
    }

    /// Every host message received except heartbeats.
    pub fn log(&self) -> Vec<HostMsg> {
        lock(&self.shared.log).clone()
    }

    pub fn view(&self) -> FakeView {
        *lock(&self.shared.view)
    }

    /// Stops / resumes the periodic status frames.
    pub fn pause_status(&self, on: bool) {
        self.shared.pause_status.store(on, Ordering::SeqCst);
    }

    /// The next `n` `Stop` frames are lost (not handled, not logged).
    pub fn drop_stops(&self, n: u32) {
        self.shared.drop_stops.store(n, Ordering::SeqCst);
    }

    /// The next `n` `InhibitStart` frames are lost (not handled, not
    /// logged).
    pub fn drop_inhibits(&self, n: u32) {
        self.shared.drop_inhibits.store(n, Ordering::SeqCst);
    }

    /// The next `n` `SetParams` are refused with `CommandRejected`.
    pub fn reject_params(&self, n: u32) {
        self.shared.reject_params.store(n, Ordering::SeqCst);
    }

    /// Resets the fake MCU as by its reset button: all state (parameters,
    /// zeroing, uptime, status sequence) starts again, the pipe stays open.
    pub fn restart(&self) {
        self.shared.restart.store(true, Ordering::SeqCst);
    }
}

impl Drop for FakeMcu {
    fn drop(&mut self) {
        self.shared.stop.store(true, Ordering::SeqCst);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

fn send(w: &mut impl Write, m: &McuMsg) -> io::Result<()> {
    let mut out = [0u8; MAX_FRAME];
    let f = encode(m, &mut out).expect("message fits");
    w.write_all(f)
}

/// Decrements `a` unless it is 0; whether it was decremented.
fn take_one(a: &AtomicU32) -> bool {
    let mut n = a.load(Ordering::SeqCst);
    while n > 0 {
        match a.compare_exchange(n, n - 1, Ordering::SeqCst, Ordering::SeqCst) {
            Ok(_) => return true,
            Err(v) => n = v,
        }
    }
    false
}

fn run(end: PipeEnd, cfg: FakeConfig, sh: &FakeShared) {
    let PipeEnd {
        mut reader,
        mut writer,
    } = end;
    let mut seq = BendSequencer::new(seq_params());
    let mut t0 = Instant::now();
    let mut frames = FrameReader::new();
    let mut buf = [0u8; 256];
    let mut angle: i64 = 0;
    let mut length: i64 = 0;
    let mut frac_us: u64 = 0;
    let mut last_us: u64 = 0;
    let mut last_rx = Instant::now();
    let mut link_alive = false;
    let mut next_status_us: u64 = 0;
    let mut status_seq: u16 = 0;
    let mut params_set = false;
    let mut length_zeroed = false;
    let mut rx_errors: u32 = 0;
    let mut link_lost_count = 0;
    let mut dropped_stops = 0;
    let mut rejected_params = 0;
    let mut dropped_inhibits = 0;
    let mut stops = 0;
    let mut set_params = 0;
    let mut start_inhibited = true;
    let mut out: Vec<McuMsg> = Vec::new();

    while !sh.stop.load(Ordering::SeqCst) {
        if sh.restart.swap(false, Ordering::SeqCst) {
            seq = BendSequencer::new(seq_params());
            t0 = Instant::now();
            angle = 0;
            length = 0;
            frac_us = 0;
            last_us = 0;
            next_status_us = 0;
            status_seq = 0;
            params_set = false;
            length_zeroed = false;
            start_inhibited = true;
            out.clear();
        }
        let mut msgs = Vec::new();
        match reader.read(&mut buf) {
            Ok(0) => break,
            Ok(n) => {
                for &b in &buf[..n] {
                    if let Some(r) = frames.push(b) {
                        match r.and_then(decode::<HostMsg>) {
                            Ok(m) => msgs.push(m),
                            Err(_) => rx_errors += 1,
                        }
                    }
                }
            }
            Err(e) if e.kind() == io::ErrorKind::TimedOut => {}
            Err(_) => break,
        }
        let now_us = u64::try_from(t0.elapsed().as_micros()).unwrap_or(u64::MAX);

        for m in msgs {
            if m == HostMsg::Stop && take_one(&sh.drop_stops) {
                // Lost on the line: as if never sent.
                dropped_stops += 1;
                continue;
            }
            if matches!(m, HostMsg::InhibitStart { .. }) && take_one(&sh.drop_inhibits) {
                dropped_inhibits += 1;
                continue;
            }
            last_rx = Instant::now();
            link_alive = true;
            if !matches!(m, HostMsg::Heartbeat { .. }) {
                lock(&sh.log).push(m);
            }
            match m {
                HostMsg::Hello { .. } => out.push(McuMsg::Hello {
                    proto: cfg.proto,
                    firmware: (0, 1, 0),
                }),
                HostMsg::Heartbeat { .. } | HostMsg::SetTarget { .. } => {}
                HostMsg::SetParams(lp) => {
                    set_params += 1;
                    if take_one(&sh.reject_params) {
                        rejected_params += 1;
                        out.push(McuMsg::CommandRejected);
                    } else if seq.set_params(lp.seq) {
                        params_set = true;
                    } else {
                        out.push(McuMsg::CommandRejected);
                    }
                }
                HostMsg::Start { target } => {
                    if start_inhibited {
                        out.push(McuMsg::StartRejected(StartError::Inhibited));
                    } else if let Err(e) = seq.start(target, angle, now_us) {
                        out.push(McuMsg::StartRejected(e));
                    }
                }
                HostMsg::InhibitStart { on } => start_inhibited = on,
                HostMsg::Stop => {
                    stops += 1;
                    if let Some(r) = seq.stop() {
                        out.push(McuMsg::Finished(r));
                    }
                }
                HostMsg::ZeroAngle => {
                    if seq.phase().is_active() {
                        out.push(McuMsg::CommandRejected);
                    } else {
                        angle = 0;
                        seq.set_zeroed(true);
                    }
                }
                HostMsg::ZeroLength => {
                    length = 0;
                    length_zeroed = true;
                }
                HostMsg::Acknowledge => {
                    if !seq.acknowledge() {
                        out.push(McuMsg::CommandRejected);
                    }
                }
            }
        }

        // Beam model: constant speed while a relay is on.
        let dt = now_us.saturating_sub(last_us);
        last_us = now_us;
        match seq.relays() {
            Relays::Off => frac_us = 0,
            r => {
                frac_us += dt;
                let steps = i64::try_from(frac_us / cfg.us_per_count).unwrap_or(0);
                frac_us %= cfg.us_per_count;
                angle += if r == Relays::Up { steps } else { -steps };
            }
        }
        if let Some(r) = seq.update(angle, now_us) {
            out.push(McuMsg::Finished(r));
        }

        if link_alive && last_rx.elapsed() > cfg.link_timeout {
            link_alive = false;
            link_lost_count += 1;
            let active = seq.phase().is_active();
            let r = seq.abort(BendResult::LinkLost);
            if active {
                out.push(McuMsg::Finished(r));
            }
        }

        let mut garbage = false;
        if now_us >= next_status_us && !sh.pause_status.load(Ordering::SeqCst) {
            next_status_us = now_us + u64::from(STATUS_PERIOD_MS) * 1000;
            status_seq = status_seq.wrapping_add(1);
            out.push(McuMsg::Status(Status {
                seq: status_seq,
                uptime_us: now_us,
                angle,
                length,
                relays: seq.relays(),
                phase: seq.phase().code(),
                angle_zeroed: seq.zeroed(),
                length_zeroed,
                params_set,
                fault: seq.fault(),
                last_result: seq.last_result(),
                remote_start: false,
                remote_stop: false,
                rx_errors: u16::try_from(rx_errors).unwrap_or(u16::MAX),
                start_inhibited,
            }));
            garbage = cfg
                .garbage_every
                .is_some_and(|n| u32::from(status_seq).is_multiple_of(n));
        }

        let mut ok = true;
        for m in out.drain(..) {
            ok &= send(&mut writer, &m).is_ok();
        }
        if garbage {
            // Line noise, then a frame with a flipped bit.
            ok &= writer.write_all(&[0x11, 0x22, 0x00]).is_ok();
            let mut frame = [0u8; MAX_FRAME];
            let mut bad = encode(&McuMsg::Finished(BendResult::Overtravel), &mut frame)
                .expect("message fits")
                .to_vec();
            let mid = bad.len() / 2;
            bad[mid] ^= 0x40;
            if bad[mid] == 0 {
                bad[mid] = 0x55;
            }
            ok &= writer.write_all(&bad).is_ok();
        }
        *lock(&sh.view) = FakeView {
            angle,
            relays: seq.relays(),
            fault: seq.fault(),
            params_set,
            link_lost_count,
            rx_errors,
            dropped_stops,
            rejected_params,
            dropped_inhibits,
            stops,
            set_params,
            start_inhibited,
        };
        if !ok {
            break;
        }
    }
}

/// Link + fake MCU on one pipe.
pub struct Rig {
    pub link: McuLink,
    pub fake: FakeMcu,
    pub ctl: PipeControl,
    pub feed: std::sync::mpsc::Sender<PipeEnd>,
    pub events: Events,
}

pub fn rig(fake_cfg: FakeConfig, link_cfg: LinkConfig) -> Rig {
    let (connector, feed) = MemConnector::new();
    let (fake, ctl) = attach(&feed, fake_cfg);
    let link = McuLink::spawn(connector, machine_params(), link_cfg).expect("spawn link");
    Rig {
        link,
        fake,
        ctl,
        feed,
        events: Events::default(),
    }
}

/// A new pipe with a new fake MCU, queued for the next connect.
pub fn attach(feed: &std::sync::mpsc::Sender<PipeEnd>, cfg: FakeConfig) -> (FakeMcu, PipeControl) {
    let (host, dev, ctl) = duplex(Duration::from_millis(2));
    let fake = FakeMcu::spawn(dev, cfg);
    feed.send(host).expect("connector alive");
    (fake, ctl)
}

/// Collects events of a machine.
#[derive(Debug, Default)]
pub struct Events {
    /// Not yet consumed by [`Events::wait_for`].
    pub seen: Vec<MachineEvent>,
    /// Every event ever received.
    pub history: Vec<MachineEvent>,
}

impl Events {
    fn drain(&mut self, m: &dyn Machine) {
        while let Some(e) = m.try_event() {
            self.history.push(e.clone());
            self.seen.push(e);
        }
    }

    /// Every event received so far, consumed or not.
    pub fn history(&mut self, m: &dyn Machine) -> Vec<MachineEvent> {
        self.drain(m);
        self.history.clone()
    }

    /// Waits until an event matching `pred` arrives (also one seen
    /// earlier but not yet consumed). Consumes everything up to and
    /// including it.
    pub fn wait_for(
        &mut self,
        m: &dyn Machine,
        timeout: Duration,
        mut pred: impl FnMut(&MachineEvent) -> bool,
    ) -> Option<MachineEvent> {
        let until = Instant::now() + timeout;
        loop {
            self.drain(m);
            if let Some(i) = self.seen.iter().position(&mut pred) {
                let e = self.seen[i].clone();
                self.seen.drain(..=i);
                return Some(e);
            }
            if Instant::now() >= until {
                return None;
            }
            thread::sleep(Duration::from_millis(2));
        }
    }

    /// All events so far (without consuming them).
    pub fn all(&mut self, m: &dyn Machine) -> &[MachineEvent] {
        self.drain(m);
        &self.seen
    }
}

pub fn wait_until(timeout: Duration, mut f: impl FnMut() -> bool) -> bool {
    let until = Instant::now() + timeout;
    loop {
        if f() {
            return true;
        }
        if Instant::now() >= until {
            return false;
        }
        thread::sleep(Duration::from_millis(2));
    }
}

pub fn wait_snapshot(
    m: &dyn Machine,
    timeout: Duration,
    mut f: impl FnMut(&Snapshot) -> bool,
) -> bool {
    wait_until(timeout, || f(&m.snapshot()))
}

/// Waits for the link to come up.
pub fn up(r: &mut Rig) {
    let e = r
        .events
        .wait_for(&r.link, SOON, |e| *e == MachineEvent::LinkUp);
    assert_eq!(e, Some(MachineEvent::LinkUp), "events: {:?}", r.events.seen);
    assert!(r.link.snapshot().link_ok);
}

/// Zeroes the angle and sets a target; waits until the MCU confirms.
pub fn prepare(r: &mut Rig, target: i64) {
    r.link.send(Cmd::ZeroAngle);
    r.link.send(Cmd::SetTarget(target));
    assert!(wait_snapshot(&r.link, SOON, |s| s.angle_zeroed));
    assert!(wait_until(SOON, || r
        .fake
        .log()
        .contains(&HostMsg::SetTarget { target })));
}
