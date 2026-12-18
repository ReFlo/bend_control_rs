//! The hardware abstraction of the control loop: trait [`Io`].
//!
//! The control loop ([`crate::ControlLoop`]) is written against this trait
//! only. Two implementations exist:
//!
//! * `bend-io-linux` on the Raspberry Pi (variant A): gpio-cdev line
//!   requests, `epoll`, `timerfd`, `eventfd` and `signalfd`;
//! * [`crate::sim::SimIo`] on every platform: a simulated machine with a
//!   virtual or a real-time clock.
//!
//! # Mapping onto Linux primitives
//!
//! The trait is shaped so that the Pi implementation is a 1:1 mapping:
//!
//! | trait item | Linux (gpiocdev / epoll) |
//! |---|---|
//! | [`Io::now_us`] | `clock_gettime(CLOCK_MONOTONIC)` (the same clock the kernel uses for edge event timestamps, which is gpiocdev's default event clock) |
//! | [`Io::set_relays`] | one `set_values` ioctl on the output request that holds both relay lines, so UP and DOWN change atomically |
//! | [`Io::wait`] | arm a `timerfd` (absolute, `CLOCK_MONOTONIC`) at [`WaitUntil::earliest`], `epoll_wait`, then read the ready fds without blocking: each gpiocdev `EdgeEvent` becomes one [`EventKind::Encoder`] / [`EventKind::RemoteStart`] / [`EventKind::RemoteStop`], the `eventfd` becomes [`EventKind::Wake`], the `signalfd` (SIGTERM/SIGINT) becomes [`EventKind::Shutdown`]; the timerfd itself produces no event (the call simply returns) |
//! | [`InputEvent::t_us`] | `EdgeEvent::timestamp_ns / 1000` |
//! | [`EventKind::Encoder::gap`](EventKind::Encoder) | the request-wide `seqno` of the event is not the previous one + 1 (the kernel's event FIFO overflowed and dropped events) |
//! | [`Io::read_levels`] | one `get_values` ioctl per input request |
//! | [`Io::waker`] | a `dup` of the `eventfd`; [`Waker::wake`] writes `1` to it |
//! | [`Io::relay_kill`] | a `dup` of the output request fd; [`RelayKill::relays_off`] sets both relay lines inactive with one ioctl from any thread |
//!
//! Remote START / STOP are requested with falling-edge detection only (the
//! inputs are active low with pull-ups); the implementation reports the
//! edge that *activates* the input. All levels in this module are logical
//! ("active" = pressed), the implementation handles electrical polarity.
//!
//! # Real-time rules
//!
//! [`Io::now_us`], [`Io::set_relays`], [`Io::wait`] and [`Io::read_levels`]
//! are called on the control thread and must neither allocate nor take
//! locks that a non-real-time thread may hold for long.

use core::fmt;

use bend_core::Relays;
use bend_core::quad::Line;

/// One of the two encoder axes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Axis {
    /// Bending beam angle encoder.
    Angle,
    /// Length (back stop) encoder.
    Length,
}

/// What happened (see [`InputEvent`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum EventKind {
    /// A command is waiting in the command ring (someone called
    /// [`Waker::wake`]). Carries no information by itself.
    #[default]
    Wake,
    /// An edge on one encoder line.
    Encoder {
        /// Which encoder.
        axis: Axis,
        /// Which of its two lines changed.
        line: Line,
        /// Level of that line as reported with the event (may be stale on
        /// gpio-cdev, see [`bend_core::quad`]).
        level: bool,
        /// At least one earlier event on this axis was lost (kernel event
        /// sequence number gap / FIFO overflow). The control loop treats
        /// this as a lost edge.
        gap: bool,
    },
    /// The remote START input became active (falling edge). The loop
    /// re-reads the level after [`crate::CtlConfig::start_recheck_us`]
    /// before it starts.
    RemoteStart,
    /// The remote STOP input became active (falling edge). Acted on at
    /// once, without debouncing.
    RemoteStop,
    /// The process is asked to terminate (SIGTERM / SIGINT). The loop
    /// switches the relays off and exits.
    Shutdown,
}

/// One input event with its timestamp.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct InputEvent {
    /// Time of the event on the [`Io::now_us`] clock in µs; `0` = unknown
    /// (then the event is not used for the latency measurement).
    pub t_us: u64,
    /// The event.
    pub kind: EventKind,
}

/// Current levels of all inputs (logical: `true` = active / high line).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct InputLevels {
    /// Angle encoder lines `(A, B)`.
    pub angle: (bool, bool),
    /// Length encoder lines `(A, B)`.
    pub length: (bool, bool),
    /// Remote START pressed.
    pub remote_start: bool,
    /// Remote STOP pressed.
    pub remote_stop: bool,
}

/// How long [`Io::wait`] may block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WaitUntil {
    /// Control deadline (sequencer timeout, end of dwell, START re-check)
    /// on the [`Io::now_us`] clock. Must be honoured precisely.
    pub deadline: Option<u64>,
    /// Liveness tick (heartbeat): return at the latest at this time even
    /// if nothing happened.
    pub tick: u64,
}

impl WaitUntil {
    /// The time at which `wait` must return at the latest. Hardware
    /// implementations simply arm their timer for this; a virtual clock
    /// may use the distinction between `deadline` and `tick` (nothing of
    /// importance happens at a pure tick).
    pub fn earliest(&self) -> u64 {
        match self.deadline {
            Some(d) => d.min(self.tick),
            None => self.tick,
        }
    }
}

/// An I/O operation failed. `Copy` and allocation-free so it can travel
/// through the event ring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IoError {
    /// Operation, e.g. `"set_relays"`, `"epoll_wait"`.
    pub op: &'static str,
    /// OS error number or implementation-defined code.
    pub code: i32,
}

impl fmt::Display for IoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "E/A-Fehler bei {} (Code {})", self.op, self.code)
    }
}

impl std::error::Error for IoError {}

/// Wakes the control thread out of [`Io::wait`] from another thread.
pub trait Waker: Send + Sync + 'static {
    /// Makes the current or the next [`Io::wait`] return with an
    /// [`EventKind::Wake`] event. Must not block for long.
    fn wake(&self);
}

/// Switches both relays off, independently of the control thread (used by
/// the supervisor, panic hooks and shutdown).
pub trait RelayKill: Send + Sync + 'static {
    /// Both relays off. Must work even while the control thread hangs.
    fn relays_off(&self);
}

/// Hardware access of the control loop. See the module documentation.
pub trait Io {
    /// Handle returned by [`Io::waker`].
    type Waker: Waker;
    /// Handle returned by [`Io::relay_kill`].
    type Kill: RelayKill;

    /// Monotonic time in µs. Never `0` (that marks unknown timestamps).
    fn now_us(&self) -> u64;

    /// Writes both relay outputs in one operation.
    fn set_relays(&mut self, relays: Relays) -> Result<(), IoError>;

    /// Blocks until at least one event is available or
    /// [`WaitUntil::earliest`] is reached, then fills `events` from the
    /// front (in time order) and returns how many were written. Returns
    /// `Ok(0)` on timeout. Must not allocate. Events that do not fit stay
    /// queued for the next call (on Linux: in the kernel FIFO).
    fn wait(&mut self, until: WaitUntil, events: &mut [InputEvent]) -> Result<usize, IoError>;

    /// Reads the current levels of all inputs.
    fn read_levels(&mut self) -> Result<InputLevels, IoError>;

    /// A cross-thread waker for this instance.
    fn waker(&self) -> Result<Self::Waker, IoError>;

    /// An independent relay switch-off path.
    fn relay_kill(&self) -> Result<Self::Kill, IoError>;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn earliest_is_min_of_deadline_and_tick() {
        let w = WaitUntil {
            deadline: Some(5),
            tick: 10,
        };
        assert_eq!(w.earliest(), 5);
        let w = WaitUntil {
            deadline: Some(15),
            tick: 10,
        };
        assert_eq!(w.earliest(), 10);
        let w = WaitUntil {
            deadline: None,
            tick: 10,
        };
        assert_eq!(w.earliest(), 10);
    }

    #[test]
    fn io_error_display_is_german() {
        let e = IoError {
            op: "set_relays",
            code: 5,
        };
        assert_eq!(e.to_string(), "E/A-Fehler bei set_relays (Code 5)");
    }
}
