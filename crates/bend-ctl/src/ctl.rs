//! The control loop: [`ControlLoop`] (runs on the control thread) and
//! [`CtlHandle`] (its counterpart on the HMI side).
//!
//! # One iteration ([`ControlLoop::iterate`])
//!
//! 1. Block in [`Io::wait`] until an input event, a command wakeup, the
//!    next control deadline or the liveness tick.
//! 2. **Stop first:** a remote STOP edge, a [`Cmd::Stop`] (priority flag)
//!    or a shutdown request stops the sequencer and writes the relays off
//!    *before* anything else is looked at. No debouncing. A START in the
//!    same iteration is refused.
//! 3. A tripped supervisor ([`crate::Supervisor`]) aborts with
//!    [`BendResult::Watchdog`].
//! 4. Encoder edges go through the two [`QuadDecoder`]s (edges older than
//!    the last re-zeroing of their axis are skipped, their effect is
//!    already in the levels read when zeroing). Any lost angle
//!    edge (illegal transition or kernel sequence gap) aborts with
//!    [`BendResult::EncoderFault`] – also when idle, then only the angle
//!    axis is no longer zeroed. A lost length edge clears `length_zeroed`.
//!    A remote START edge schedules a re-check of the level after
//!    [`CtlConfig::start_recheck_us`].
//! 5. Due START re-check: start with the stored target only if the input
//!    is still active.
//! 6. Commands from the [`CtlHandle`] (bounded number per iteration).
//! 7. Periodic read of the input levels (every [`CtlConfig::tick_us`]).
//! 8. [`BendSequencer::update`] with the current angle and time.
//! 9. Relays written (only when changed), latency measured, snapshot
//!    published, heartbeat incremented.
//!
//! **STOP is also level-sensitive:** every start (HMI or remote) re-reads
//! the input levels first and is refused with [`StartError::StopActive`]
//! while the remote STOP is held – also if it was pressed long before or
//! is stuck since power-up. Every level read that shows STOP active stops
//! a running bend (backup for a lost edge).
//!
//! **Start inhibit:** while [`Cmd::InhibitStart`]`(true)` is in effect (the
//! operator has the settings page or a zeroing dialog open), every start –
//! HMI or remote – is refused with [`StartError::Inhibited`]. The inhibit
//! changes nothing for STOP and does not end a running bend. The loop
//! starts *not* inhibited: the HMI sends its state with its first commands,
//! and before the angle is zeroed every start is refused anyway.
//!
//! Nothing in an iteration allocates; all buffers are fixed-size.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};

use bend_api::{Backend, Cmd, MachineEvent, MachineParams, PhaseKind, Snapshot};
use bend_core::quad::{QuadDecoder, Step};
use bend_core::{BendResult, BendSequencer, Relays, StartError};
use rtrb::{Consumer, Producer, RingBuffer};

use crate::io::{Axis, EventKind, InputEvent, InputLevels, Io, IoError, WaitUntil, Waker};
use crate::snapshot::SnapshotCell;

/// Size of the input event buffer handed to [`Io::wait`].
pub const EVENT_BUF: usize = 64;
/// Capacity of the command ring (HMI → control thread).
pub const CMD_CAPACITY: usize = 64;
/// Capacity of the event ring (control thread → HMI).
pub const EVENT_CAPACITY: usize = 256;
/// At most this many commands are executed per iteration, so one
/// iteration stays short even if the HMI floods the ring.
pub const MAX_CMDS_PER_ITERATION: usize = 16;

/// Configuration of the control loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CtlConfig {
    /// Backend reported in the snapshot.
    pub backend: Backend,
    /// Liveness tick in µs: the loop runs (and increments the heartbeat)
    /// at least this often, and re-reads the remote input levels for the
    /// snapshot at this rate.
    pub tick_us: u64,
    /// Remote START is accepted only if the input is still active this
    /// long after its edge (software glitch filter; Python used pigpio's
    /// 300 µs glitch filter).
    pub start_recheck_us: u64,
    /// Supervisor timeout in µs: if the heartbeat does not change for this
    /// long, the supervisor switches the relays off and the loop latches
    /// [`BendResult::Watchdog`]. `None` = no supervisor thread.
    pub supervisor_timeout_us: Option<u64>,
}

impl Default for CtlConfig {
    fn default() -> Self {
        Self {
            backend: Backend::Gpio,
            tick_us: 10_000,
            start_recheck_us: 300,
            supervisor_timeout_us: Some(50_000),
        }
    }
}

/// Event from the control thread (allocation-free counterpart of
/// [`MachineEvent`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CtlEvent {
    /// The control loop is running.
    Started,
    /// A bend finished (also when stopped or aborted).
    Finished(BendResult),
    /// A start was refused.
    StartRejected(StartError),
    /// A command was refused (zeroing / parameters / acknowledge while a
    /// bend runs, START in the same iteration as a STOP, ring full).
    CommandRejected(Cmd),
    /// Encoder edges were lost while no bend was running; the axis is no
    /// longer zeroed. Reported once per loss of the zeroed state.
    EdgesLost(Axis),
    /// A remote START edge was ignored because the input was no longer
    /// active at the re-check (glitch) or a STOP came in between.
    RemoteStartIgnored,
    /// The supervisor tripped while no bend was running (fault latched).
    WatchdogTripped,
    /// An I/O operation failed.
    Io(IoError),
    /// A shutdown was requested (signal / `request_shutdown`); the loop
    /// exits now. Emitted before [`CtlEvent::Exited`].
    ShutdownRequested,
    /// The control loop has exited; relays are off.
    Exited,
}

impl CtlEvent {
    /// Converts to the HMI event type (allocates for diagnostics; call it
    /// on the HMI side, not on the control thread).
    pub fn into_machine_event(self) -> MachineEvent {
        match self {
            CtlEvent::Started => MachineEvent::LinkUp,
            CtlEvent::Exited => MachineEvent::LinkDown,
            CtlEvent::ShutdownRequested => MachineEvent::ShutdownRequested,
            CtlEvent::Finished(r) => MachineEvent::Finished(r),
            CtlEvent::StartRejected(e) => MachineEvent::StartRejected(e),
            CtlEvent::CommandRejected(c) => MachineEvent::CommandRejected(c),
            CtlEvent::EdgesLost(Axis::Angle) => MachineEvent::Diagnostic(
                "Winkelencoder: Flanken verloren – Winkel neu nullen".to_owned(),
            ),
            CtlEvent::EdgesLost(Axis::Length) => MachineEvent::Diagnostic(
                "Längenencoder: Flanken verloren – Anschlag neu nullen".to_owned(),
            ),
            CtlEvent::RemoteStartIgnored => {
                MachineEvent::Diagnostic("Fern-START zu kurz – ignoriert".to_owned())
            }
            CtlEvent::WatchdogTripped => MachineEvent::Diagnostic(
                "Watchdog ausgelöst – Steuerschleife hing, Fehler quittieren".to_owned(),
            ),
            CtlEvent::Io(e) => MachineEvent::Diagnostic(e.to_string()),
        }
    }
}

/// Whether the loop continues.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flow {
    /// Keep iterating.
    Continue,
    /// Shutdown requested or the HMI side is gone: stop iterating (relays
    /// are already off).
    Exit,
}

/// State shared between the control thread, the HMI and the supervisor.
#[derive(Debug, Default)]
pub(crate) struct Shared {
    pub(crate) snapshot: SnapshotCell,
    pub(crate) heartbeat: AtomicU64,
    pub(crate) stop_request: AtomicBool,
    pub(crate) shutdown: AtomicBool,
    pub(crate) watchdog_tripped: AtomicBool,
    pub(crate) running: AtomicBool,
    pub(crate) events_dropped: AtomicU32,
}

/// Read-only view of the loop for any thread (snapshot, heartbeat).
#[derive(Debug, Clone)]
pub struct SnapshotReader {
    pub(crate) shared: Arc<Shared>,
}

impl SnapshotReader {
    /// Latest consistent snapshot (lock-free).
    pub fn read(&self) -> Snapshot {
        self.shared.snapshot.read()
    }

    /// Heartbeat counter, incremented once per loop iteration.
    pub fn heartbeat(&self) -> u64 {
        self.shared.heartbeat.load(Ordering::Acquire)
    }

    /// The control loop exists and has not exited.
    pub fn is_running(&self) -> bool {
        self.shared.running.load(Ordering::Acquire)
    }
}

/// HMI side of a [`ControlLoop`]: command producer, event consumer,
/// snapshot access. Single-threaded use (wrap it in a mutex to share).
pub struct CtlHandle {
    cmd_tx: Producer<Cmd>,
    ev_rx: Consumer<CtlEvent>,
    shared: Arc<Shared>,
    waker: Box<dyn Waker>,
}

impl CtlHandle {
    /// Queues a command and wakes the control thread. [`Cmd::Stop`]
    /// additionally sets a priority flag, so it is executed even if the
    /// ring is full. Returns the command if the ring is full.
    pub fn send(&mut self, cmd: Cmd) -> Result<(), Cmd> {
        let is_stop = cmd == Cmd::Stop;
        if is_stop {
            self.shared.stop_request.store(true, Ordering::Release);
        }
        let pushed = self.cmd_tx.push(cmd).is_ok();
        self.waker.wake();
        if pushed || is_stop { Ok(()) } else { Err(cmd) }
    }

    /// Asks the loop to switch the relays off and exit.
    pub fn request_shutdown(&self) {
        self.shared.shutdown.store(true, Ordering::Release);
        self.waker.wake();
    }

    /// Next event from the control thread.
    pub fn try_event(&mut self) -> Option<CtlEvent> {
        self.ev_rx.pop().ok()
    }

    /// Latest snapshot.
    pub fn snapshot(&self) -> Snapshot {
        self.shared.snapshot.read()
    }

    /// A cloneable read-only view for other threads.
    pub fn reader(&self) -> SnapshotReader {
        SnapshotReader {
            shared: Arc::clone(&self.shared),
        }
    }

    /// Events that were dropped because the event ring was full (counter
    /// is reset by this call).
    pub fn take_dropped_events(&self) -> u32 {
        self.shared.events_dropped.swap(0, Ordering::AcqRel)
    }
}

/// The control loop. Owns the [`Io`], the [`BendSequencer`] and both
/// [`QuadDecoder`]s. Dropping it (normally, or while unwinding from a
/// panic) switches the relays off.
pub struct ControlLoop<I: Io> {
    io: I,
    seq: BendSequencer,
    angle: QuadDecoder,
    length: QuadDecoder,
    angle_gaps: u32,
    length_gaps: u32,
    angle_invert: bool,
    length_invert: bool,
    length_zeroed: bool,
    target: i64,
    /// Starts refused ([`Cmd::InhibitStart`]).
    start_inhibited: bool,
    config: CtlConfig,
    cmd_rx: Consumer<Cmd>,
    ev_tx: Producer<CtlEvent>,
    shared: Arc<Shared>,
    buf: [InputEvent; EVENT_BUF],
    /// Relay state last written to the outputs.
    relays_out: Relays,
    /// Pending START re-check time.
    start_recheck: Option<u64>,
    remote_start: bool,
    remote_stop: bool,
    /// Time of the last angle re-zeroing while edges from before it may
    /// still be queued (see [`ControlLoop::rezero`]).
    angle_zero_t: Option<u64>,
    /// Same for the length axis.
    length_zero_t: Option<u64>,
    next_level_read: u64,
    max_latency_us: u32,
}

impl<I: Io> ControlLoop<I> {
    /// Switches the relays off, reads the initial input levels and creates
    /// the loop with its HMI handle. The angle axis starts **not zeroed**.
    pub fn new(
        mut io: I,
        params: MachineParams,
        config: CtlConfig,
    ) -> Result<(Self, CtlHandle), IoError> {
        io.set_relays(Relays::Off)?;
        let levels = io.read_levels()?;
        let waker = io.waker()?;
        let mut angle = QuadDecoder::new(levels.angle.0, levels.angle.1);
        angle.set_inverted(params.angle_invert);
        let mut length = QuadDecoder::new(levels.length.0, levels.length.1);
        length.set_inverted(params.length_invert);
        let (cmd_tx, cmd_rx) = RingBuffer::new(CMD_CAPACITY);
        let (ev_tx, ev_rx) = RingBuffer::new(EVENT_CAPACITY);
        let shared = Arc::new(Shared::default());
        shared.running.store(true, Ordering::Release);
        let now = io.now_us();
        let mut lp = ControlLoop {
            io,
            seq: BendSequencer::new(params.seq),
            angle,
            length,
            angle_gaps: 0,
            length_gaps: 0,
            angle_invert: params.angle_invert,
            length_invert: params.length_invert,
            length_zeroed: false,
            target: 0,
            start_inhibited: false,
            config,
            cmd_rx,
            ev_tx,
            shared: Arc::clone(&shared),
            buf: [InputEvent::default(); EVENT_BUF],
            relays_out: Relays::Off,
            start_recheck: None,
            remote_start: levels.remote_start,
            remote_stop: levels.remote_stop,
            angle_zero_t: None,
            length_zero_t: None,
            next_level_read: now.saturating_add(config.tick_us),
            max_latency_us: 0,
        };
        lp.emit(CtlEvent::Started);
        lp.publish(true);
        let handle = CtlHandle {
            cmd_tx,
            ev_rx,
            shared,
            waker: Box::new(waker),
        };
        Ok((lp, handle))
    }

    /// The I/O implementation (e.g. for test inspection).
    pub fn io(&self) -> &I {
        &self.io
    }

    /// Read-only view for other threads.
    pub fn reader(&self) -> SnapshotReader {
        SnapshotReader {
            shared: Arc::clone(&self.shared),
        }
    }

    /// Runs until shutdown (or until the HMI handle is dropped). The
    /// relays are off when this returns, also on error.
    pub fn run(mut self) -> Result<(), IoError> {
        loop {
            match self.iterate() {
                Ok(Flow::Continue) => {}
                Ok(Flow::Exit) => return Ok(()),
                Err(e) => {
                    self.emit(CtlEvent::Io(e));
                    return Err(e);
                }
            }
        }
        // `self` is dropped here: relays off, final snapshot, `Exited`.
    }

    /// One iteration (see the module documentation). On an I/O error the
    /// relays are switched off (best effort) and the error is returned.
    pub fn iterate(&mut self) -> Result<Flow, IoError> {
        match self.iterate_inner() {
            Ok(flow) => Ok(flow),
            Err(e) => {
                if let Some(r) = self.seq.stop() {
                    self.emit(CtlEvent::Finished(r));
                }
                self.force_relays_off();
                self.publish(true);
                Err(e)
            }
        }
    }

    fn iterate_inner(&mut self) -> Result<Flow, IoError> {
        let now0 = self.io.now_us();
        let mut deadline = min_opt(self.seq.next_deadline(), self.start_recheck);
        if !self.cmd_rx.is_empty()
            || self.shared.stop_request.load(Ordering::Acquire)
            || self.shared.shutdown.load(Ordering::Acquire)
        {
            deadline = Some(now0);
        }
        let until = WaitUntil {
            deadline,
            tick: now0.saturating_add(self.config.tick_us),
        };
        let n = self.io.wait(until, &mut self.buf)?.min(EVENT_BUF);
        let now = self.io.now_us();

        // 2. Stop has priority over everything else.
        let mut stopped = self.shared.stop_request.swap(false, Ordering::AcqRel);
        let mut shutdown = self.shared.shutdown.load(Ordering::Acquire);
        for ev in &self.buf[..n] {
            match ev.kind {
                EventKind::RemoteStop => stopped = true,
                EventKind::Shutdown => shutdown = true,
                _ => {}
            }
        }
        if stopped || shutdown {
            if let Some(r) = self.seq.stop() {
                self.emit(CtlEvent::Finished(r));
            }
            if self.start_recheck.take().is_some() {
                self.emit(CtlEvent::RemoteStartIgnored);
            }
            self.write_relays(Relays::Off)?;
        }
        if shutdown {
            self.emit(CtlEvent::ShutdownRequested);
            return Ok(Flow::Exit);
        }

        // 3. Supervisor.
        if self.shared.watchdog_tripped.swap(false, Ordering::AcqRel) {
            self.abort(BendResult::Watchdog, CtlEvent::WatchdogTripped);
        }

        // 4. Inputs.
        let mut angle_lost = false;
        let mut length_lost = false;
        let mut i = 0;
        while i < n {
            let ev = self.buf[i];
            i += 1;
            match ev.kind {
                EventKind::Encoder {
                    axis,
                    line,
                    level,
                    gap,
                } => {
                    let zero_t = match axis {
                        Axis::Angle => &mut self.angle_zero_t,
                        Axis::Length => &mut self.length_zero_t,
                    };
                    if let Some(t0) = *zero_t
                        && ev.t_us != 0
                    {
                        if ev.t_us <= t0 {
                            // Happened before the levels were read for
                            // the re-zeroing: already counted in them.
                            continue;
                        }
                        // Events of one axis come in kernel order: nothing
                        // older follows.
                        *zero_t = None;
                    }
                    let (dec, gaps, lost) = match axis {
                        Axis::Angle => (&mut self.angle, &mut self.angle_gaps, &mut angle_lost),
                        Axis::Length => (&mut self.length, &mut self.length_gaps, &mut length_lost),
                    };
                    if gap {
                        *gaps = gaps.saturating_add(1);
                        *lost = true;
                    }
                    if dec.edge(line, level) == Step::Illegal {
                        *lost = true;
                    }
                }
                EventKind::RemoteStart => {
                    self.remote_start = true;
                    if !stopped && self.start_recheck.is_none() {
                        let t = if ev.t_us != 0 { ev.t_us } else { now };
                        self.start_recheck = Some(t.saturating_add(self.config.start_recheck_us));
                    }
                }
                EventKind::RemoteStop => self.remote_stop = true,
                EventKind::Wake | EventKind::Shutdown => {}
            }
        }
        if angle_lost {
            self.abort(BendResult::EncoderFault, CtlEvent::EdgesLost(Axis::Angle));
        }
        if length_lost && self.length_zeroed {
            self.length_zeroed = false;
            self.emit(CtlEvent::EdgesLost(Axis::Length));
        }

        // 5. START re-check.
        if let Some(t) = self.start_recheck
            && now >= t
        {
            self.start_recheck = None;
            match self.io.read_levels() {
                Ok(l) => {
                    self.apply_levels(l);
                    if l.remote_start {
                        self.do_start(now);
                    } else {
                        self.emit(CtlEvent::RemoteStartIgnored);
                    }
                }
                Err(e) => self.emit(CtlEvent::Io(e)),
            }
        }

        // 6. Commands.
        for _ in 0..MAX_CMDS_PER_ITERATION {
            let Ok(cmd) = self.cmd_rx.pop() else { break };
            self.on_cmd(cmd, now, &mut stopped);
        }

        // 7. Periodic level read (snapshot, level-sensitive STOP). Before
        //    the relays are written, so a held STOP takes effect in this
        //    iteration.
        if now >= self.next_level_read {
            self.next_level_read = now.saturating_add(self.config.tick_us);
            match self.io.read_levels() {
                Ok(l) => self.apply_levels(l),
                Err(e) => self.emit(CtlEvent::Io(e)),
            }
        }

        // 8. Sequencer.
        if self.seq.phase().is_active()
            && let Some(r) = self.seq.update(self.angle.count(), now)
        {
            self.emit(CtlEvent::Finished(r));
        }

        // 9. Outputs.
        self.write_relays(self.seq.relays())?;
        let done = self.io.now_us();
        for ev in &self.buf[..n] {
            if ev.t_us != 0 && ev.kind != EventKind::Wake {
                let lat = u32::try_from(done.saturating_sub(ev.t_us)).unwrap_or(u32::MAX);
                self.max_latency_us = self.max_latency_us.max(lat);
            }
        }
        self.publish(true);
        self.shared.heartbeat.fetch_add(1, Ordering::AcqRel);
        if self.cmd_rx.is_abandoned() {
            self.seq.stop();
            self.write_relays(Relays::Off)?;
            return Ok(Flow::Exit);
        }
        Ok(Flow::Continue)
    }

    fn on_cmd(&mut self, cmd: Cmd, now: u64, stopped: &mut bool) {
        let moving = self.seq.phase().is_active();
        let accepted = match cmd {
            Cmd::Stop => {
                *stopped = true;
                if let Some(r) = self.seq.stop() {
                    self.emit(CtlEvent::Finished(r));
                }
                if self.start_recheck.take().is_some() {
                    self.emit(CtlEvent::RemoteStartIgnored);
                }
                true
            }
            Cmd::Start => {
                if *stopped {
                    false
                } else {
                    self.do_start(now);
                    true
                }
            }
            Cmd::SetTarget(t) => {
                self.target = t;
                true
            }
            Cmd::SetParams(p) => {
                let ok = self.seq.set_params(p.seq);
                if ok {
                    self.angle_invert = p.angle_invert;
                    self.length_invert = p.length_invert;
                    self.angle.set_inverted(p.angle_invert);
                    self.length.set_inverted(p.length_invert);
                }
                ok
            }
            Cmd::ZeroAngle => !moving && self.rezero(Axis::Angle) && self.seq.set_zeroed(true),
            Cmd::ZeroLength => {
                let ok = !moving && self.rezero(Axis::Length);
                if ok {
                    self.length_zeroed = true;
                }
                ok
            }
            Cmd::Acknowledge => self.seq.acknowledge(),
            Cmd::InhibitStart(on) => {
                self.start_inhibited = on;
                true
            }
        };
        if !accepted {
            self.emit(CtlEvent::CommandRejected(cmd));
        }
    }

    /// Zeroes an axis: count 0, loss counters 0, and the decoder is
    /// re-synchronised to the current line levels (after lost edges its
    /// idea of the line state may be wrong, which would otherwise be
    /// reported as a new loss at the next edge).
    ///
    /// Edges that happened before the level read but are still queued (in
    /// the kernel FIFO or the [`Io`] implementation) are already part of
    /// the levels; they are skipped by their timestamp, otherwise they
    /// would be counted twice or reported as lost edges.
    fn rezero(&mut self, axis: Axis) -> bool {
        // Taken before the read: every edge stamped at or before `t0` is
        // contained in the levels read below.
        let t0 = self.io.now_us();
        let levels = match self.io.read_levels() {
            Ok(l) => l,
            Err(e) => {
                self.emit(CtlEvent::Io(e));
                return false;
            }
        };
        self.apply_levels(levels);
        match axis {
            Axis::Angle => {
                self.angle = QuadDecoder::new(levels.angle.0, levels.angle.1);
                self.angle.set_inverted(self.angle_invert);
                self.angle_gaps = 0;
                self.angle_zero_t = Some(t0);
            }
            Axis::Length => {
                self.length = QuadDecoder::new(levels.length.0, levels.length.1);
                self.length.set_inverted(self.length_invert);
                self.length_gaps = 0;
                self.length_zero_t = Some(t0);
            }
        }
        true
    }

    fn do_start(&mut self, now: u64) {
        // Level-sensitive STOP: never start while it is held. Fresh levels,
        // because the STOP may have been pressed (or be stuck) without an
        // edge in this iteration.
        match self.io.read_levels() {
            Ok(l) => self.apply_levels(l),
            Err(e) => {
                // Cannot tell whether STOP is held: do not start.
                self.emit(CtlEvent::Io(e));
                return;
            }
        }
        if self.remote_stop {
            self.emit(CtlEvent::StartRejected(StartError::StopActive));
            return;
        }
        if self.start_inhibited {
            self.emit(CtlEvent::StartRejected(StartError::Inhibited));
            return;
        }
        match self.seq.start(self.target, self.angle.count(), now) {
            Ok(()) => {
                // With zero dwell and dead time a bend can finish inside
                // `start` already; report it like any other end.
                if !self.seq.phase().is_active()
                    && let Some(r) = self.seq.last_result()
                {
                    self.emit(CtlEvent::Finished(r));
                }
            }
            Err(e) => self.emit(CtlEvent::StartRejected(e)),
        }
    }

    /// Aborts for `reason`; `idle_event` is reported instead of
    /// `Finished` if no bend was running (only when it changes something).
    fn abort(&mut self, reason: BendResult, idle_event: CtlEvent) {
        let active = self.seq.phase().is_active();
        let was_zeroed = self.seq.zeroed();
        let had_fault = self.seq.fault().is_some();
        let r = self.seq.abort(reason);
        if active {
            self.emit(CtlEvent::Finished(r));
        } else if (reason == BendResult::EncoderFault && was_zeroed)
            || (reason.is_latched() && !had_fault)
        {
            self.emit(idle_event);
        }
    }

    /// Takes over freshly read input levels. A held STOP stops a running
    /// bend (the relays are written later in the same iteration).
    fn apply_levels(&mut self, l: InputLevels) {
        self.remote_start = l.remote_start;
        self.remote_stop = l.remote_stop;
        if l.remote_stop
            && let Some(r) = self.seq.stop()
        {
            self.emit(CtlEvent::Finished(r));
        }
    }

    fn write_relays(&mut self, r: Relays) -> Result<(), IoError> {
        if r != self.relays_out {
            self.io.set_relays(r)?;
            self.relays_out = r;
        }
        Ok(())
    }

    fn force_relays_off(&mut self) {
        // Best effort: written even if the last state is believed off.
        let _ = self.io.set_relays(Relays::Off);
        self.relays_out = Relays::Off;
    }

    fn emit(&mut self, e: CtlEvent) {
        if self.ev_tx.push(e).is_err() {
            self.shared.events_dropped.fetch_add(1, Ordering::AcqRel);
        }
    }

    fn publish(&mut self, link_ok: bool) {
        let s = Snapshot {
            backend: Some(self.config.backend),
            angle: self.angle.count(),
            length: self.length.count(),
            relays: self.relays_out,
            phase: PhaseKind::from_code(self.seq.phase().code()),
            angle_zeroed: self.seq.zeroed(),
            length_zeroed: self.length_zeroed,
            fault: self.seq.fault(),
            last_result: self.seq.last_result(),
            target: self.target,
            remote_start: self.remote_start,
            remote_stop: self.remote_stop,
            start_inhibited: self.start_inhibited,
            lost_edges_angle: self.angle.illegal().saturating_add(self.angle_gaps),
            lost_edges_length: self.length.illegal().saturating_add(self.length_gaps),
            link_ok,
            max_latency_us: self.max_latency_us,
            firmware: None,
            seq: 0,
        };
        self.shared.snapshot.write(&s);
    }
}

impl<I: Io> Drop for ControlLoop<I> {
    fn drop(&mut self) {
        // Every exit path ends here: normal exit, error, panic unwinding.
        self.seq.stop();
        self.force_relays_off();
        self.shared.running.store(false, Ordering::Release);
        self.publish(false);
        self.emit(CtlEvent::Exited);
    }
}

fn min_opt(a: Option<u64>, b: Option<u64>) -> Option<u64> {
    match (a, b) {
        (Some(a), Some(b)) => Some(a.min(b)),
        (a, None) => a,
        (None, b) => b,
    }
}
