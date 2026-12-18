//! [`McuLink`]: the link threads behind the [`Machine`] trait.
//!
//! * **link thread** (`bend-link`): opens the connection, does the
//!   handshake, sends heartbeats and commands, watches the status timeout
//!   and reconnects with back-off. It is the only writer.
//! * **reader thread** (`bend-link-rx`, one per connection): decodes
//!   frames, updates the snapshot and queues events.
//!
//! [`Cmd::Stop`] does not go through the command queue: it bumps a stop
//! generation and wakes the link thread, which writes `Stop` before it
//! handles any further queued command. Starts queued before that stop are
//! dropped (reported as [`MachineEvent::CommandRejected`]).

use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use bend_api::{Backend, Cmd, Machine, MachineEvent, MachineParams, Snapshot};
use bend_proto::{
    FrameError, FrameReader, HEARTBEAT_PERIOD_MS, HostMsg, LinkParams, MAX_FRAME, McuMsg,
    PROTO_VERSION, Status,
};

use crate::map::{apply_status, host_msg, link_params};
use crate::transport::{Connection, Connector, SerialConnector};

/// Largest number of queued events; further events are counted and
/// reported as one diagnostic.
pub const MAX_EVENTS: usize = 1024;

/// Timing of the link.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkConfig {
    /// Heartbeat period ([`HEARTBEAT_PERIOD_MS`]).
    pub heartbeat_period: Duration,
    /// Without a status frame for this long the link is considered lost
    /// (status comes every [`bend_proto::STATUS_PERIOD_MS`]).
    pub status_timeout: Duration,
    /// `Hello` is repeated at this interval during the handshake.
    pub hello_retry: Duration,
    /// The handshake is given up after this long.
    pub hello_timeout: Duration,
    /// First reconnect delay.
    pub backoff_min: Duration,
    /// The reconnect delay doubles up to this value.
    pub backoff_max: Duration,
}

impl Default for LinkConfig {
    fn default() -> Self {
        LinkConfig {
            heartbeat_period: Duration::from_millis(u64::from(HEARTBEAT_PERIOD_MS)),
            status_timeout: Duration::from_millis(100),
            hello_retry: Duration::from_millis(100),
            hello_timeout: Duration::from_millis(1000),
            backoff_min: Duration::from_millis(100),
            backoff_max: Duration::from_secs(2),
        }
    }
}

/// Counters for the diagnosis page.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkStats {
    /// Received frames with COBS / CRC / decode errors.
    pub rx_errors: u32,
    /// Status frames missing according to their sequence numbers.
    pub status_lost: u32,
    /// Successful handshakes.
    pub connects: u32,
}

/// Messages to the link thread.
enum Input {
    /// A queued command with the stop generation at queueing time.
    Cmd { cmd: Cmd, stop_gen: u64 },
    /// Re-check the stop generation / shutdown flag.
    Wake,
    /// `Hello` answer read on connection `conn`.
    Hello {
        conn: u64,
        proto: u16,
        firmware: (u8, u8, u8),
    },
    /// The reader of connection `conn` ended.
    ReaderDone { conn: u64, reason: String },
}

struct LinkState {
    snap: Snapshot,
    /// Arrival of the last status frame (or of the handshake).
    last_status: Option<Instant>,
    /// Last command sent that the MCU may answer with `CommandRejected`.
    last_rejectable: Option<Cmd>,
}

#[derive(Default)]
struct EventQueue {
    q: VecDeque<MachineEvent>,
    dropped: u32,
}

struct Shared {
    state: Mutex<LinkState>,
    events: Mutex<EventQueue>,
    stop_gen: AtomicU64,
    shutdown: AtomicBool,
    rx_errors: AtomicU32,
    status_lost: AtomicU32,
    connects: AtomicU32,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

fn later(t: Instant, d: Duration) -> Instant {
    t.checked_add(d).unwrap_or(t)
}

impl Shared {
    fn push_event(&self, e: MachineEvent) {
        let mut q = lock(&self.events);
        if q.q.len() >= MAX_EVENTS {
            q.dropped = q.dropped.saturating_add(1);
        } else {
            q.q.push_back(e);
        }
    }

    fn diag(&self, text: impl Into<String>) {
        self.push_event(MachineEvent::Diagnostic(text.into()));
    }

    fn pop_event(&self) -> Option<MachineEvent> {
        let mut q = lock(&self.events);
        if let Some(e) = q.q.pop_front() {
            return Some(e);
        }
        let dropped = std::mem::take(&mut q.dropped);
        (dropped > 0).then(|| {
            MachineEvent::Diagnostic(format!("{dropped} Meldungen der Steuerung verworfen"))
        })
    }

    /// Modifies the state and publishes a new snapshot.
    fn update(&self, f: impl FnOnce(&mut LinkState)) {
        let mut s = lock(&self.state);
        f(&mut s);
        s.snap.seq = s.snap.seq.wrapping_add(1);
    }

    fn shutting_down(&self) -> bool {
        self.shutdown.load(Ordering::SeqCst)
    }
}

/// Encodes `msg` into one frame and writes it.
fn send_msg(w: &mut dyn Write, msg: &HostMsg) -> io::Result<()> {
    let mut out = [0u8; MAX_FRAME];
    let frame = bend_proto::encode(msg, &mut out)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, format!("{e:?}")))?;
    w.write_all(frame)?;
    w.flush()
}

/// The STM32 co-processor (variant B) as a [`Machine`].
///
/// [`McuLink::spawn`] returns at once; the link threads connect in the
/// background and keep reconnecting until [`Machine::shutdown`]. While the
/// link is down, [`Snapshot::link_ok`] is `false`, the other snapshot
/// fields keep the last reported values, and commands other than
/// [`Cmd::Stop`], [`Cmd::SetParams`] and [`Cmd::SetTarget`] are rejected.
/// The MCU switches the relays off by itself when the heartbeat is
/// missing. Parameters and target are stored and sent again on every
/// (re)connect.
pub struct McuLink {
    shared: Arc<Shared>,
    tx: Sender<Input>,
    thread: Option<JoinHandle<()>>,
}

impl McuLink {
    /// Starts the link threads on `connector`.
    pub fn spawn<C: Connector>(
        connector: C,
        params: MachineParams,
        config: LinkConfig,
    ) -> io::Result<McuLink> {
        let shared = Arc::new(Shared {
            state: Mutex::new(LinkState {
                snap: Snapshot {
                    backend: Some(Backend::Mcu),
                    ..Snapshot::default()
                },
                last_status: None,
                last_rejectable: None,
            }),
            events: Mutex::new(EventQueue::default()),
            stop_gen: AtomicU64::new(0),
            shutdown: AtomicBool::new(false),
            rx_errors: AtomicU32::new(0),
            status_lost: AtomicU32::new(0),
            connects: AtomicU32::new(0),
        });
        let (tx, rx) = mpsc::channel();
        let lt = LinkThread {
            connector,
            cfg: config,
            shared: shared.clone(),
            rx,
            tx: tx.clone(),
            params: link_params(&params),
            target: None,
            sent_stop_gen: 0,
            conn: 0,
            hb_seq: 0,
            reported_open: false,
            reported_mismatch: false,
            reported_no_answer: false,
        };
        let thread = thread::Builder::new()
            .name("bend-link".into())
            .spawn(move || lt.run())?;
        Ok(McuLink {
            shared,
            tx,
            thread: Some(thread),
        })
    }

    /// Convenience: [`SerialConnector`] on `path` at `baud` with the
    /// default timing.
    pub fn open_serial(path: &str, baud: u32, params: MachineParams) -> io::Result<McuLink> {
        McuLink::spawn(
            SerialConnector::new(path, baud),
            params,
            LinkConfig::default(),
        )
    }

    /// Link counters.
    pub fn stats(&self) -> LinkStats {
        LinkStats {
            rx_errors: self.shared.rx_errors.load(Ordering::Relaxed),
            status_lost: self.shared.status_lost.load(Ordering::Relaxed),
            connects: self.shared.connects.load(Ordering::Relaxed),
        }
    }
}

impl Machine for McuLink {
    fn send(&self, cmd: Cmd) {
        if self.thread.is_none() {
            // After shutdown the MCU has already been told to stop and
            // stops by itself once the heartbeat is missing.
            if cmd != Cmd::Stop {
                self.shared.push_event(MachineEvent::CommandRejected(cmd));
            }
            return;
        }
        if cmd == Cmd::Stop {
            self.shared.stop_gen.fetch_add(1, Ordering::SeqCst);
            let _ = self.tx.send(Input::Wake);
            return;
        }
        let stop_gen = self.shared.stop_gen.load(Ordering::SeqCst);
        if self.tx.send(Input::Cmd { cmd, stop_gen }).is_err() {
            self.shared.push_event(MachineEvent::CommandRejected(cmd));
        }
    }

    fn snapshot(&self) -> Snapshot {
        lock(&self.shared.state).snap
    }

    fn try_event(&self) -> Option<MachineEvent> {
        self.shared.pop_event()
    }

    fn shutdown(&mut self) {
        if let Some(t) = self.thread.take() {
            // The link thread sends `Stop` before it closes the connection.
            self.shared.shutdown.store(true, Ordering::SeqCst);
            let _ = self.tx.send(Input::Wake);
            if t.join().is_err() {
                self.shared
                    .diag("Verbindungsthread abgestürzt – Steuerung stoppt nach Heartbeat-Ausfall");
            }
            self.shared.update(|s| s.snap.link_ok = false);
        }
    }
}

impl Drop for McuLink {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// How a connection ended.
enum End {
    Shutdown,
    /// An established session was lost: reconnect quickly.
    Lost,
    /// Handshake failed: reconnect with growing back-off.
    Failed,
}

struct LinkThread<C> {
    connector: C,
    cfg: LinkConfig,
    shared: Arc<Shared>,
    rx: Receiver<Input>,
    tx: Sender<Input>,
    params: LinkParams,
    target: Option<i64>,
    sent_stop_gen: u64,
    conn: u64,
    hb_seq: u16,
    reported_open: bool,
    reported_mismatch: bool,
    reported_no_answer: bool,
}

impl<C: Connector> LinkThread<C> {
    fn run(mut self) {
        let mut backoff = self.cfg.backoff_min;
        while !self.shared.shutting_down() {
            match self.connector.open() {
                Ok(c) => {
                    self.reported_open = false;
                    match self.connection(c) {
                        End::Shutdown => break,
                        End::Lost => backoff = self.cfg.backoff_min,
                        End::Failed => {}
                    }
                }
                Err(e) => {
                    if !self.reported_open {
                        self.reported_open = true;
                        self.shared.diag(format!(
                            "Steuerung ({}) nicht erreichbar: {e}",
                            self.connector.describe()
                        ));
                    }
                }
            }
            self.wait_offline(backoff);
            backoff = backoff.saturating_mul(2).min(self.cfg.backoff_max);
        }
    }

    /// Runs one connection: reader thread, handshake, session, teardown.
    fn connection(&mut self, c: Connection) -> End {
        self.conn = self.conn.wrapping_add(1);
        let id = self.conn;
        let Connection { reader, mut writer } = c;
        let stop = Arc::new(AtomicBool::new(false));
        let accepted = Arc::new(AtomicBool::new(false));
        let rt = ReaderThread {
            io: reader,
            shared: self.shared.clone(),
            tx: self.tx.clone(),
            conn: id,
            stop: stop.clone(),
            accepted: accepted.clone(),
            frames: FrameReader::new(),
            prev_status: None,
            last_error_diag: None,
        };
        let handle = match thread::Builder::new()
            .name("bend-link-rx".into())
            .spawn(move || rt.run())
        {
            Ok(h) => h,
            Err(e) => {
                self.shared
                    .diag(format!("Empfangsthread konnte nicht gestartet werden: {e}"));
                return End::Failed;
            }
        };
        let mut up = false;
        let end = self.session(&mut *writer, id, &accepted, &mut up);
        stop.store(true, Ordering::SeqCst);
        drop(writer);
        if handle.join().is_err() {
            self.shared.diag("Empfangsthread abgestürzt");
        }
        if up {
            self.shared.update(|s| s.snap.link_ok = false);
            self.shared.push_event(MachineEvent::LinkDown);
        }
        end
    }

    fn write_failed(&self, e: &io::Error) -> End {
        self.shared
            .diag(format!("Senden an die Steuerung fehlgeschlagen: {e}"));
        End::Lost
    }

    /// Writes `Stop` if [`Machine::send`] requested one since the last
    /// check.
    fn flush_stop(&mut self, w: &mut dyn Write) -> io::Result<()> {
        let g = self.shared.stop_gen.load(Ordering::SeqCst);
        if g != self.sent_stop_gen {
            self.sent_stop_gen = g;
            send_msg(w, &HostMsg::Stop)?;
        }
        Ok(())
    }

    fn set_target(&mut self, t: i64) {
        self.target = Some(t);
        self.shared.update(|s| s.snap.target = t);
    }

    /// A command while no session is established.
    fn handle_offline(&mut self, cmd: Cmd) {
        match cmd {
            Cmd::SetParams(p) => self.params = link_params(&p),
            Cmd::SetTarget(t) => self.set_target(t),
            Cmd::Stop => {}
            other => self.shared.push_event(MachineEvent::CommandRejected(other)),
        }
    }

    /// A command during an established session.
    fn handle_online(&mut self, w: &mut dyn Write, cmd: Cmd, stop_gen: u64) -> io::Result<()> {
        match cmd {
            Cmd::SetParams(p) => self.params = link_params(&p),
            Cmd::SetTarget(t) => self.set_target(t),
            // Queued before an operator stop: must not run.
            Cmd::Start if stop_gen < self.sent_stop_gen => {
                self.shared
                    .push_event(MachineEvent::CommandRejected(Cmd::Start));
                return Ok(());
            }
            _ => {}
        }
        let Some(msg) = host_msg(cmd, self.target) else {
            // Start without a target.
            self.shared.push_event(MachineEvent::CommandRejected(cmd));
            return Ok(());
        };
        if !matches!(cmd, Cmd::Start | Cmd::Stop) {
            lock(&self.shared.state).last_rejectable = Some(cmd);
        }
        send_msg(w, &msg)
    }

    /// Waits `d` without a connection, handling commands meanwhile.
    fn wait_offline(&mut self, d: Duration) {
        let until = later(Instant::now(), d);
        loop {
            // Nothing to send a stop to; the MCU stops on its own.
            self.sent_stop_gen = self.shared.stop_gen.load(Ordering::SeqCst);
            if self.shared.shutting_down() {
                return;
            }
            let now = Instant::now();
            if now >= until {
                return;
            }
            match self.rx.recv_timeout(until - now) {
                Ok(Input::Cmd { cmd, .. }) => self.handle_offline(cmd),
                Ok(_) => {}
                Err(RecvTimeoutError::Timeout | RecvTimeoutError::Disconnected) => return,
            }
        }
    }

    /// Handshake; returns the firmware version or how the connection ended.
    fn handshake(&mut self, w: &mut dyn Write, id: u64) -> Result<(u8, u8, u8), End> {
        let start = Instant::now();
        let give_up = later(start, self.cfg.hello_timeout);
        let mut next_hello = start;
        loop {
            if self.shared.shutting_down() {
                let _ = send_msg(w, &HostMsg::Stop);
                return Err(End::Shutdown);
            }
            if let Err(e) = self.flush_stop(w) {
                return Err(self.write_failed(&e));
            }
            let now = Instant::now();
            if now >= give_up {
                if !self.reported_no_answer {
                    self.reported_no_answer = true;
                    self.shared.diag(format!(
                        "Steuerung ({}) antwortet nicht auf den Verbindungsaufbau",
                        self.connector.describe()
                    ));
                }
                return Err(End::Failed);
            }
            if now >= next_hello {
                if let Err(e) = send_msg(
                    w,
                    &HostMsg::Hello {
                        proto: PROTO_VERSION,
                    },
                ) {
                    self.write_failed(&e);
                    return Err(End::Failed);
                }
                next_hello = later(now, self.cfg.hello_retry);
            }
            let wait = next_hello.min(give_up).saturating_duration_since(now);
            match self.rx.recv_timeout(wait) {
                Ok(Input::Hello {
                    conn,
                    proto,
                    firmware,
                }) if conn == id => {
                    if proto == PROTO_VERSION {
                        return Ok(firmware);
                    }
                    self.shared.update(|s| s.snap.firmware = Some(firmware));
                    if !self.reported_mismatch {
                        self.reported_mismatch = true;
                        self.shared.diag(format!(
                            "Protokollversion der Steuerung ({proto}) passt nicht zur HMI \
                             ({PROTO_VERSION}) – Firmware {}.{}.{} aktualisieren",
                            firmware.0, firmware.1, firmware.2
                        ));
                    }
                    return Err(End::Failed);
                }
                Ok(Input::ReaderDone { conn, .. }) if conn == id => return Err(End::Failed),
                Ok(Input::Cmd { cmd, .. }) => self.handle_offline(cmd),
                Ok(_) | Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => return Err(End::Shutdown),
            }
        }
    }

    fn session(&mut self, w: &mut dyn Write, id: u64, accepted: &AtomicBool, up: &mut bool) -> End {
        let firmware = match self.handshake(w, id) {
            Ok(f) => f,
            Err(end) => return end,
        };
        self.reported_mismatch = false;
        self.reported_no_answer = false;

        let now = Instant::now();
        self.shared.update(|s| {
            s.snap.firmware = Some(firmware);
            s.snap.max_latency_us = 0;
            // Grace period for the first status frame.
            s.last_status = Some(now);
            s.last_rejectable = None;
        });
        accepted.store(true, Ordering::SeqCst);
        if let Err(e) = send_msg(w, &HostMsg::SetParams(self.params)) {
            return self.write_failed(&e);
        }
        if let Some(target) = self.target {
            if let Err(e) = send_msg(w, &HostMsg::SetTarget { target }) {
                return self.write_failed(&e);
            }
        }
        self.shared.update(|s| s.snap.link_ok = true);
        self.shared.connects.fetch_add(1, Ordering::Relaxed);
        self.shared.push_event(MachineEvent::LinkUp);
        *up = true;

        let period = self.cfg.heartbeat_period;
        let mut next_hb = now;
        loop {
            if self.shared.shutting_down() {
                let _ = send_msg(w, &HostMsg::Stop);
                return End::Shutdown;
            }
            if let Err(e) = self.flush_stop(w) {
                return self.write_failed(&e);
            }
            let now = Instant::now();
            if now >= next_hb {
                if let Err(e) = send_msg(w, &HostMsg::Heartbeat { seq: self.hb_seq }) {
                    return self.write_failed(&e);
                }
                self.hb_seq = self.hb_seq.wrapping_add(1);
                next_hb = later(next_hb, period);
                if next_hb <= now {
                    next_hb = later(now, period);
                }
            }
            let last = lock(&self.shared.state).last_status.unwrap_or(now);
            let deadline = later(last, self.cfg.status_timeout);
            if now >= deadline {
                self.shared.diag(format!(
                    "Keine Statusmeldung der Steuerung seit {} ms – Verbindung wird neu aufgebaut",
                    now.duration_since(last).as_millis()
                ));
                return End::Lost;
            }
            let wait = next_hb.min(deadline).saturating_duration_since(now);
            match self.rx.recv_timeout(wait) {
                Ok(Input::Cmd { cmd, stop_gen }) => {
                    // A stop requested meanwhile goes first.
                    let r = self
                        .flush_stop(w)
                        .and_then(|()| self.handle_online(w, cmd, stop_gen));
                    if let Err(e) = r {
                        return self.write_failed(&e);
                    }
                }
                Ok(Input::ReaderDone { conn, reason }) if conn == id => {
                    self.shared
                        .diag(format!("Verbindung zur Steuerung unterbrochen: {reason}"));
                    return End::Lost;
                }
                Ok(_) | Err(RecvTimeoutError::Timeout) => {}
                Err(RecvTimeoutError::Disconnected) => return End::Shutdown,
            }
        }
    }
}

/// Reader thread of one connection.
struct ReaderThread {
    io: Box<dyn Read + Send>,
    shared: Arc<Shared>,
    tx: Sender<Input>,
    conn: u64,
    stop: Arc<AtomicBool>,
    /// Set after a successful handshake; other messages are ignored before.
    accepted: Arc<AtomicBool>,
    frames: FrameReader,
    prev_status: Option<(Instant, u16)>,
    last_error_diag: Option<Instant>,
}

impl ReaderThread {
    fn run(mut self) {
        let mut buf = [0u8; 256];
        while !self.stop.load(Ordering::SeqCst) {
            match self.io.read(&mut buf) {
                Ok(0) => return self.done("Verbindung geschlossen".to_owned()),
                Ok(n) => {
                    let now = Instant::now();
                    for &b in &buf[..n] {
                        self.byte(b, now);
                    }
                }
                Err(e)
                    if matches!(
                        e.kind(),
                        io::ErrorKind::TimedOut
                            | io::ErrorKind::WouldBlock
                            | io::ErrorKind::Interrupted
                    ) => {}
                Err(e) => return self.done(e.to_string()),
            }
        }
    }

    fn done(&self, reason: String) {
        let _ = self.tx.send(Input::ReaderDone {
            conn: self.conn,
            reason,
        });
    }

    fn byte(&mut self, b: u8, now: Instant) {
        let r = match self.frames.push(b) {
            None => return,
            Some(r) => r.and_then(bend_proto::decode::<McuMsg>),
        };
        match r {
            Ok(m) => self.message(m, now),
            Err(e) => self.frame_error(e, now),
        }
    }

    fn message(&mut self, m: McuMsg, now: Instant) {
        match m {
            McuMsg::Hello { proto, firmware } => {
                let _ = self.tx.send(Input::Hello {
                    conn: self.conn,
                    proto,
                    firmware,
                });
            }
            _ if !self.accepted.load(Ordering::SeqCst) => {}
            McuMsg::Status(st) => self.status(&st, now),
            McuMsg::Finished(r) => self.shared.push_event(MachineEvent::Finished(r)),
            McuMsg::StartRejected(e) => self.shared.push_event(MachineEvent::StartRejected(e)),
            McuMsg::CommandRejected => {
                let cmd = lock(&self.shared.state).last_rejectable;
                match cmd {
                    Some(c) => self.shared.push_event(MachineEvent::CommandRejected(c)),
                    None => self.shared.diag("Steuerung hat einen Befehl abgelehnt"),
                }
            }
        }
    }

    fn status(&mut self, st: &Status, now: Instant) {
        let mut gap_us = None;
        if let Some((t, prev_seq)) = self.prev_status {
            gap_us = Some(u32::try_from(now.duration_since(t).as_micros()).unwrap_or(u32::MAX));
            let lost = st.seq.wrapping_sub(prev_seq).wrapping_sub(1);
            // A huge "gap" is a restart of the MCU, not lost frames.
            if lost != 0 && lost < 0x8000 {
                self.shared
                    .status_lost
                    .fetch_add(u32::from(lost), Ordering::Relaxed);
            }
        }
        self.prev_status = Some((now, st.seq));
        self.shared.update(|s| {
            apply_status(&mut s.snap, st);
            s.last_status = Some(now);
            if let Some(g) = gap_us {
                s.snap.max_latency_us = s.snap.max_latency_us.max(g);
            }
        });
    }

    fn frame_error(&mut self, e: FrameError, now: Instant) {
        let total = self
            .shared
            .rx_errors
            .fetch_add(1, Ordering::Relaxed)
            .wrapping_add(1);
        // At most one diagnostic per second.
        let due = self
            .last_error_diag
            .is_none_or(|t| now.duration_since(t) >= Duration::from_secs(1));
        if due {
            self.last_error_diag = Some(now);
            let what = match e {
                FrameError::TooLarge => "zu lang",
                FrameError::Cobs => "COBS-Fehler",
                FrameError::Crc => "Prüfsummenfehler",
                FrameError::Decode => "unbekannte Nachricht",
            };
            self.shared.diag(format!(
                "Fehlerhafter Rahmen von der Steuerung verworfen ({what}, {total} insgesamt)"
            ));
        }
    }
}
