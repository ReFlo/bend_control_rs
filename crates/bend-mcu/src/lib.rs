//! Hardware-independent control logic of the STM32F103 co-processor
//! (variant B).
//!
//! The firmware in `firmware/stm32f103` is a thin shell around
//! [`Controller`]: the 10 kHz timer interrupt reads the two hardware
//! encoder counters and the remote inputs and calls [`Controller::tick`],
//! the link tasks feed decoded host frames into [`Controller::on_frame`]
//! and send what [`Controller::outgoing`] returns. Everything that decides
//! *what* happens lives here, is `no_std`, allocation-free, contains no
//! `unsafe` and is unit-tested on the development PC.
//!
//! Behaviour (see the tests at the bottom):
//!
//! * The angle and length counters are 16-bit hardware counters, extended
//!   to `i64` with [`bend_core::wrap::Unwrap16`] on every tick.
//! * No start before [`HostMsg::SetParams`] was received *and* the angle
//!   axis was zeroed ([`StartError::NotZeroed`] otherwise). The MCU keeps
//!   nothing across a reset.
//! * Remote STOP is level-sensitive: while the input is active every tick
//!   stops a running bend, and a start in that time is refused with
//!   [`StartError::StopActive`] without the relays ever switching on. The
//!   firmware additionally calls [`Controller::remote_stop`] from the EXTI
//!   interrupt of the first falling edge.
//! * Start inhibit ([`HostMsg::InhibitStart`]): while set, a remote START
//!   and [`HostMsg::Start`] are refused with [`StartError::Inhibited`]
//!   (STOP and a running bend are not affected). After a reset the MCU is
//!   **inhibited** until the host sends its state in the session start
//!   sequence (it is not zeroed then anyway, so nothing is lost; but a
//!   START pressed while the HMI shows a dialog can never slip through
//!   between an MCU reset and the host noticing it). The state is reported
//!   in [`bend_proto::Status::start_inhibited`], so the host notices and
//!   repeats a lost `InhibitStart`.
//! * Remote START must be released once and then be active continuously
//!   for [`START_DEBOUNCE_US`]; it starts with the target stored by
//!   [`HostMsg::SetTarget`] / [`HostMsg::Start`].
//! * Once a valid frame was received, a gap of more than
//!   [`bend_proto::LINK_TIMEOUT_MS`] without valid frames aborts with the
//!   latched [`BendResult::LinkLost`] (relays off).

#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

use bend_core::wrap::Unwrap16;
use bend_core::{BendResult, BendSequencer, Relays, SeqParams, StartError};
use bend_proto::{FrameError, HostMsg, LINK_TIMEOUT_MS, McuMsg, PROTO_VERSION, Status};

/// Frequency of the control tick.
pub const TICK_HZ: u32 = 10_000;
/// Period of the control tick in µs.
pub const TICK_US: u64 = 1_000_000 / TICK_HZ as u64;
/// The remote start input must be active this long before a bend starts.
pub const START_DEBOUNCE_US: u64 = 300;
/// [`bend_proto::LINK_TIMEOUT_MS`] in µs.
pub const LINK_TIMEOUT_US: u64 = LINK_TIMEOUT_MS as u64 * 1_000;
/// Number of events buffered between two transmissions.
pub const EVENT_CAPACITY: usize = 8;

/// Parameters in effect until the host sends [`HostMsg::SetParams`].
/// Starts are refused before that anyway; the values only make sure that
/// nothing could move far if they were ever used.
pub const PLACEHOLDER_PARAMS: SeqParams = SeqParams {
    tolerance: 0,
    home: 0,
    dwell_us: 0,
    stall_timeout_us: 0,
    stall_min: 0,
    max_move_us: 0,
    reverse_deadtime_us: 50_000,
    max_angle: 0,
    overtravel_margin: 0,
    wrong_direction_margin: 0,
    min_plausible: 0,
};

/// Parses the leading decimal digits of `s` into a `u8` (saturating), for
/// turning `env!("CARGO_PKG_VERSION_MAJOR")` etc. into the version triple
/// of [`McuMsg::Hello`] at compile time.
pub const fn parse_u8(s: &str) -> u8 {
    let bytes = s.as_bytes();
    let mut value: u32 = 0;
    let mut i = 0;
    while i < bytes.len() {
        let b = bytes[i];
        if !b.is_ascii_digit() {
            break;
        }
        value = value * 10 + (b - b'0') as u32;
        if value > u8::MAX as u32 {
            return u8::MAX;
        }
        i += 1;
    }
    value as u8
}

/// Firmware version triple from the three Cargo version components.
pub const fn firmware_version(major: &str, minor: &str, patch: &str) -> (u8, u8, u8) {
    (parse_u8(major), parse_u8(minor), parse_u8(patch))
}

/// Heartbeat supervision of the host link.
///
/// Disarmed until the first valid frame; afterwards [`LinkWatch::poll`]
/// reports a timeout exactly once and disarms again until the next valid
/// frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LinkWatch {
    last_rx_us: Option<u64>,
}

impl LinkWatch {
    /// Disarmed watch.
    pub const fn new() -> Self {
        Self { last_rx_us: None }
    }

    /// A valid frame was received at `now_us`.
    pub fn feed(&mut self, now_us: u64) {
        self.last_rx_us = Some(now_us);
    }

    /// Whether a valid frame was received within the timeout (as of the
    /// last [`Self::poll`]).
    pub fn is_up(&self) -> bool {
        self.last_rx_us.is_some()
    }

    /// Returns `true` once when more than [`LINK_TIMEOUT_US`] passed since
    /// the last valid frame.
    pub fn poll(&mut self, now_us: u64) -> bool {
        match self.last_rx_us {
            Some(t) if now_us.saturating_sub(t) > LINK_TIMEOUT_US => {
                self.last_rx_us = None;
                true
            }
            _ => false,
        }
    }
}

/// Debounce of the remote start input, sampled every tick.
///
/// Like the 300 µs glitch filter of the Python version, but stricter: the
/// input has to be seen inactive once (so an input that is stuck active at
/// power-up never starts anything) and then active for
/// [`START_DEBOUNCE_US`] without interruption. One press gives one start.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct StartDebounce {
    released: bool,
    active_since: Option<u64>,
}

impl StartDebounce {
    /// New debouncer; the input must be released before the first start.
    pub const fn new() -> Self {
        Self {
            released: false,
            active_since: None,
        }
    }

    /// Feeds one sample (`active` = input pulled low). Returns `true` once
    /// per press when the start condition is met.
    pub fn update(&mut self, active: bool, now_us: u64) -> bool {
        if !active {
            self.released = true;
            self.active_since = None;
            return false;
        }
        if !self.released {
            return false;
        }
        match self.active_since {
            None => {
                self.active_since = Some(now_us);
                false
            }
            Some(t) if now_us.saturating_sub(t) >= START_DEBOUNCE_US => {
                self.released = false;
                self.active_since = None;
                true
            }
            Some(_) => false,
        }
    }
}

/// Fixed-size FIFO of outgoing event messages; drops the oldest entry when
/// full (the periodic status still carries the last result and the fault).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EventQueue {
    buf: [Option<McuMsg>; EVENT_CAPACITY],
    head: usize,
    len: usize,
    dropped: u32,
}

impl Default for EventQueue {
    fn default() -> Self {
        Self::new()
    }
}

impl EventQueue {
    /// Empty queue.
    pub const fn new() -> Self {
        Self {
            buf: [None; EVENT_CAPACITY],
            head: 0,
            len: 0,
            dropped: 0,
        }
    }

    /// Appends `msg`, dropping the oldest entry if the queue is full.
    pub fn push(&mut self, msg: McuMsg) {
        if self.len == EVENT_CAPACITY {
            self.head = (self.head + 1) % EVENT_CAPACITY;
            self.len -= 1;
            self.dropped = self.dropped.saturating_add(1);
        }
        self.buf[(self.head + self.len) % EVENT_CAPACITY] = Some(msg);
        self.len += 1;
    }

    /// Removes the oldest entry.
    pub fn pop(&mut self) -> Option<McuMsg> {
        if self.len == 0 {
            return None;
        }
        let msg = self.buf[self.head].take();
        self.head = (self.head + 1) % EVENT_CAPACITY;
        self.len -= 1;
        msg
    }

    /// Number of queued entries.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Whether the queue is empty.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Number of entries dropped because the queue was full.
    pub fn dropped(&self) -> u32 {
        self.dropped
    }
}

/// Messages to transmit in one link period: queued events, then a status.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OutBatch {
    msgs: [McuMsg; EVENT_CAPACITY + 1],
    len: usize,
}

impl OutBatch {
    /// The messages in transmission order.
    pub fn as_slice(&self) -> &[McuMsg] {
        &self.msgs[..self.len]
    }
}

/// Remote inputs sampled by the tick (`true` = active, i.e. pulled low).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Inputs {
    /// Remote start button.
    pub remote_start: bool,
    /// Remote stop button.
    pub remote_stop: bool,
}

/// The complete MCU control state.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Controller {
    seq: BendSequencer,
    angle: Unwrap16,
    length: Unwrap16,
    angle_invert: bool,
    length_invert: bool,
    params_set: bool,
    length_zeroed: bool,
    target: Option<i64>,
    start_inhibited: bool,
    link: LinkWatch,
    start: StartDebounce,
    inputs: Inputs,
    events: EventQueue,
    rx_errors: u16,
    status_seq: u16,
    now_us: u64,
    firmware: (u8, u8, u8),
}

impl Controller {
    /// New controller after reset: relays off, no parameters, not zeroed,
    /// starts inhibited.
    /// `raw_angle` / `raw_length` are the current hardware counter values.
    pub fn new(raw_angle: u16, raw_length: u16, firmware: (u8, u8, u8)) -> Self {
        Self {
            seq: BendSequencer::new(PLACEHOLDER_PARAMS),
            angle: Unwrap16::new(raw_angle),
            length: Unwrap16::new(raw_length),
            angle_invert: false,
            length_invert: false,
            params_set: false,
            length_zeroed: false,
            target: None,
            start_inhibited: true,
            link: LinkWatch::new(),
            start: StartDebounce::new(),
            inputs: Inputs::default(),
            events: EventQueue::new(),
            rx_errors: 0,
            status_seq: 0,
            now_us: 0,
            firmware,
        }
    }

    /// The bend sequencer (read-only).
    pub fn sequencer(&self) -> &BendSequencer {
        &self.seq
    }

    /// Relay state to drive now.
    pub fn relays(&self) -> Relays {
        self.seq.relays()
    }

    /// Angle in x4 counts (direction according to the parameters).
    pub fn angle(&self) -> i64 {
        signed(self.angle.position(), self.angle_invert)
    }

    /// Length in x4 counts (direction according to the parameters).
    pub fn length(&self) -> i64 {
        signed(self.length.position(), self.length_invert)
    }

    /// Whether [`HostMsg::SetParams`] has been received.
    pub fn params_set(&self) -> bool {
        self.params_set
    }

    /// Target for the remote start, if one was set.
    pub fn target(&self) -> Option<i64> {
        self.target
    }

    /// Whether starts are inhibited ([`HostMsg::InhibitStart`]).
    pub fn start_inhibited(&self) -> bool {
        self.start_inhibited
    }

    /// Whether the host link is up.
    pub fn link_up(&self) -> bool {
        self.link.is_up()
    }

    /// Number of invalid frames received.
    pub fn rx_errors(&self) -> u16 {
        self.rx_errors
    }

    /// Number of events lost because the queue was full.
    pub fn events_dropped(&self) -> u32 {
        self.events.dropped()
    }

    /// One control tick: extends the counters, supervises the link,
    /// evaluates the remote inputs and runs the sequencer. Returns the
    /// relay state to drive.
    pub fn tick(&mut self, now_us: u64, raw_angle: u16, raw_length: u16, inputs: Inputs) -> Relays {
        self.advance(now_us);
        self.angle.update(raw_angle);
        self.length.update(raw_length);
        self.inputs = inputs;

        if self.link.poll(self.now_us) {
            self.abort(BendResult::LinkLost);
        }
        if inputs.remote_stop {
            self.stop();
        }
        if self.start.update(inputs.remote_start, self.now_us) {
            match self.target {
                Some(target) => self.try_start(target),
                None => self
                    .events
                    .push(McuMsg::StartRejected(StartError::TargetOutOfRange)),
            }
        }
        let angle = self.angle();
        if let Some(result) = self.seq.update(angle, self.now_us) {
            self.events.push(McuMsg::Finished(result));
        }
        self.seq.relays()
    }

    /// Falling edge on the remote stop input (called from its interrupt).
    pub fn remote_stop(&mut self) -> Relays {
        self.inputs.remote_stop = true;
        self.stop();
        self.seq.relays()
    }

    /// Aborts for an external reason (link lost, watchdog reset, ...).
    /// Reports [`McuMsg::Finished`] if a bend was running.
    pub fn abort(&mut self, reason: BendResult) {
        let was_active = self.seq.phase().is_active();
        let result = self.seq.abort(reason);
        if was_active {
            self.events.push(McuMsg::Finished(result));
        }
    }

    /// Handles the result of decoding one received frame. A valid frame
    /// keeps the link alive; an invalid one only counts as a receive error.
    /// Returns the relay state to drive.
    pub fn on_frame(&mut self, frame: Result<HostMsg, FrameError>, now_us: u64) -> Relays {
        self.advance(now_us);
        match frame {
            Ok(msg) => {
                self.link.feed(self.now_us);
                self.handle(msg);
            }
            Err(_) => self.rx_error(),
        }
        self.seq.relays()
    }

    /// Counts one invalid / overlong frame.
    pub fn rx_error(&mut self) {
        self.rx_errors = self.rx_errors.saturating_add(1);
    }

    /// Executes one host command.
    pub fn handle(&mut self, msg: HostMsg) {
        match msg {
            HostMsg::Hello { .. } => self.events.push(McuMsg::Hello {
                proto: PROTO_VERSION,
                firmware: self.firmware,
            }),
            HostMsg::Heartbeat { .. } => {}
            HostMsg::SetParams(p) => {
                if self.seq.set_params(p.seq) {
                    self.angle_invert = p.angle_invert;
                    self.length_invert = p.length_invert;
                    self.params_set = true;
                } else {
                    self.events.push(McuMsg::CommandRejected);
                }
            }
            HostMsg::SetTarget { target } => self.target = Some(target),
            HostMsg::Start { target } => {
                self.target = Some(target);
                self.try_start(target);
            }
            HostMsg::Stop => self.stop(),
            HostMsg::ZeroAngle => {
                if self.seq.set_zeroed(true) {
                    self.angle.set_position(0);
                } else {
                    self.events.push(McuMsg::CommandRejected);
                }
            }
            HostMsg::ZeroLength => {
                self.length.set_position(0);
                self.length_zeroed = true;
            }
            HostMsg::Acknowledge => {
                if !self.seq.acknowledge() {
                    self.events.push(McuMsg::CommandRejected);
                }
            }
            HostMsg::InhibitStart { on } => self.start_inhibited = on,
        }
    }

    /// Builds the next periodic status (increments its sequence number).
    pub fn status(&mut self, now_us: u64) -> Status {
        self.advance(now_us);
        let seq = self.status_seq;
        self.status_seq = self.status_seq.wrapping_add(1);
        Status {
            seq,
            uptime_us: self.now_us,
            angle: self.angle(),
            length: self.length(),
            relays: self.seq.relays(),
            phase: self.seq.phase().code(),
            angle_zeroed: self.seq.zeroed(),
            length_zeroed: self.length_zeroed,
            params_set: self.params_set,
            fault: self.seq.fault(),
            last_result: self.seq.last_result(),
            remote_start: self.inputs.remote_start,
            remote_stop: self.inputs.remote_stop,
            rx_errors: self.rx_errors,
            start_inhibited: self.start_inhibited,
        }
    }

    /// Everything to transmit now: the queued events followed by a status.
    pub fn outgoing(&mut self, now_us: u64) -> OutBatch {
        let mut batch = OutBatch {
            msgs: [McuMsg::CommandRejected; EVENT_CAPACITY + 1],
            len: 0,
        };
        while batch.len < EVENT_CAPACITY {
            match self.events.pop() {
                Some(m) => {
                    batch.msgs[batch.len] = m;
                    batch.len += 1;
                }
                None => break,
            }
        }
        batch.msgs[batch.len] = McuMsg::Status(self.status(now_us));
        batch.len += 1;
        batch
    }

    /// Pops one queued event (mainly for tests and diagnostics).
    pub fn pop_event(&mut self) -> Option<McuMsg> {
        self.events.pop()
    }

    fn advance(&mut self, now_us: u64) {
        self.now_us = self.now_us.max(now_us);
    }

    fn stop(&mut self) {
        if let Some(result) = self.seq.stop() {
            self.events.push(McuMsg::Finished(result));
        }
    }

    fn try_start(&mut self, target: i64) {
        if !self.params_set {
            self.events
                .push(McuMsg::StartRejected(StartError::NotZeroed));
            return;
        }
        if self.inputs.remote_stop {
            // STOP is held: refuse before the relays are ever driven.
            self.events
                .push(McuMsg::StartRejected(StartError::StopActive));
            return;
        }
        if self.start_inhibited {
            // Settings page / dialog open on the HMI.
            self.events
                .push(McuMsg::StartRejected(StartError::Inhibited));
            return;
        }
        let angle = self.angle();
        match self.seq.start(target, angle, self.now_us) {
            Ok(()) => {
                if !self.seq.phase().is_active() {
                    // Finished within `start` (e.g. implausible movement).
                    if let Some(result) = self.seq.last_result() {
                        self.events.push(McuMsg::Finished(result));
                    }
                }
            }
            Err(e) => self.events.push(McuMsg::StartRejected(e)),
        }
    }
}

fn signed(position: i64, invert: bool) -> i64 {
    if invert { -position } else { position }
}

#[cfg(test)]
mod tests;
