//! [`LinuxIo`]: the [`Io`] implementation on gpio-cdev + epoll.
//!
//! # File descriptors
//!
//! | fd | purpose | epoll token |
//! |---|---|---|
//! | output line request (relay UP + DOWN) | `set_relays`, kill path (dup) | – |
//! | angle request (A, B; both edges) | encoder edges | [`TOK_ANGLE`] |
//! | length request (A, B; both edges) | encoder edges | [`TOK_LENGTH`] |
//! | remote request (START, STOP; activating edge) | remote inputs | [`TOK_REMOTE`] |
//! | `timerfd` (`CLOCK_MONOTONIC`, absolute) | next deadline / tick | [`TOK_TIMER`] |
//! | `eventfd` | command wakeup ([`LinuxWaker`]) | [`TOK_WAKE`] |
//! | `signalfd` (SIGTERM, SIGINT) | shutdown | [`TOK_SIGNAL`] |
//!
//! # Event order
//!
//! Each request has its own kernel FIFO, so the events of one encoder (and
//! of the remote inputs) arrive in kernel order. [`LinuxIo::wait`] returns
//! a shutdown first, then remote events, then the encoder events of both
//! axes merged by timestamp, then a wakeup. The control loop decodes the
//! axes independently and handles STOP before everything else, so it does
//! not depend on the order across requests.
//!
//! Events read from the kernel but not returned (output slice full) stay in
//! a per-request queue for the next call; nothing is dropped in user space.

use std::fs::File;
use std::os::fd::{AsFd, BorrowedFd, OwnedFd};
use std::time::Duration;

use bend_core::Relays;
use bend_ctl::{EventKind, InputEvent, InputLevels, Io, IoError, RelayKill, WaitUntil, Waker};
use gpiocdev::line::{Bias as LineBias, EdgeDetection, EventClock, Value};
use gpiocdev::{Chip, Request};
use gpiocdev_uapi::v2::{self, LineEdgeEvent, LineValues};
use nix::errno::Errno;
use nix::sys::epoll::{Epoll, EpollCreateFlags, EpollEvent, EpollFlags, EpollTimeout};
use nix::sys::eventfd::{EfdFlags, EventFd};
use nix::sys::signal::{SigSet, Signal};
use nix::sys::signalfd::{SfdFlags, SignalFd};
use nix::sys::time::TimeSpec;
use nix::sys::timerfd::{
    ClockId as TimerClockId, Expiration, TimerFd, TimerFlags, TimerSetTimeFlags,
};
use nix::time::{ClockId, clock_gettime};

use crate::OpenError;
use crate::checks::line_busy_message;
use crate::edge::{EdgeMapper, EdgeStats, RawEdge, Source};
use crate::pins::{Bias, PinConfig, bit_in_pair};

/// Kernel events read per `read()` of one request.
const RAW_EVENTS: usize = 64;
/// Mapped events per request queue (a remote gap can double the count).
const PENDING: usize = 2 * RAW_EVENTS;
/// `GPIO_V2_LINE_EVENT_RISING_EDGE`.
const RISING_EDGE: u32 = 1;
/// Maximum number of ready fds handled per `epoll_wait`.
const READY: usize = 8;

/// epoll token of the angle encoder request.
pub(crate) const TOK_ANGLE: u64 = 0;
/// epoll token of the length encoder request.
pub(crate) const TOK_LENGTH: u64 = 1;
/// epoll token of the remote input request.
pub(crate) const TOK_REMOTE: u64 = 2;
/// epoll token of the deadline timer.
pub(crate) const TOK_TIMER: u64 = 3;
/// epoll token of the wakeup eventfd.
pub(crate) const TOK_WAKE: u64 = 4;
/// epoll token of the signalfd.
pub(crate) const TOK_SIGNAL: u64 = 5;

/// Options of [`LinuxIo::open`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IoOptions {
    /// Create a `signalfd` for SIGTERM / SIGINT and report them as
    /// [`EventKind::Shutdown`]. The signals are blocked on the calling
    /// thread; threads spawned later inherit that. Threads that exist
    /// already must block them as well (call
    /// [`block_shutdown_signals`] at the very start of `main`), otherwise
    /// the default action kills the process without switching the relays
    /// off through the loop.
    pub handle_signals: bool,
    /// Refuse to start if another consumer already holds one of the lines
    /// (e.g. the serial console on GPIO14/15, a device tree overlay).
    pub check_consumers: bool,
}

impl Default for IoOptions {
    fn default() -> Self {
        Self {
            handle_signals: true,
            check_consumers: true,
        }
    }
}

/// Monotonic time in µs (`CLOCK_MONOTONIC`, the clock of the kernel's edge
/// event timestamps). Never `0`.
pub fn monotonic_us() -> u64 {
    match clock_gettime(ClockId::CLOCK_MONOTONIC) {
        Ok(ts) => {
            let s = u64::try_from(ts.tv_sec()).unwrap_or(0);
            let ns = u64::try_from(ts.tv_nsec()).unwrap_or(0);
            s.saturating_mul(1_000_000).saturating_add(ns / 1000).max(1)
        }
        // CLOCK_MONOTONIC cannot fail on Linux; `1` keeps the contract.
        Err(_) => 1,
    }
}

fn shutdown_sigset() -> SigSet {
    let mut set = SigSet::empty();
    set.add(Signal::SIGTERM);
    set.add(Signal::SIGINT);
    set
}

/// Blocks SIGTERM and SIGINT on the calling thread (and so on every thread
/// it spawns afterwards), so they are delivered through the `signalfd` of
/// [`LinuxIo`]. Call it first thing in `main`.
pub fn block_shutdown_signals() -> Result<(), OpenError> {
    shutdown_sigset()
        .thread_block()
        .map_err(|e| OpenError::new("SIGTERM/SIGINT konnten nicht blockiert werden", e))
}

/// Waits until SIGTERM or SIGINT is pending for this thread or the process
/// and accepts it (`sigwait`); returns the signal name.
///
/// For backends without a [`LinuxIo`] (`mcu`, `sim`, start-up fault
/// screen): the signals must be blocked in every thread
/// ([`block_shutdown_signals`] first thing in `main`), and no `LinuxIo` may
/// be open, otherwise its `signalfd` and this call compete for them.
pub fn wait_shutdown_signal() -> Result<&'static str, OpenError> {
    shutdown_sigset()
        .wait()
        .map(Signal::as_str)
        .map_err(|e| OpenError::new("Warten auf SIGTERM/SIGINT fehlgeschlagen", e))
}

fn nix_err(op: &'static str, e: Errno) -> IoError {
    IoError { op, code: e as i32 }
}

fn uapi_err(op: &'static str, e: &gpiocdev_uapi::Error) -> IoError {
    let code = match e {
        gpiocdev_uapi::Error::Os(errno) => errno.0,
        _ => -1,
    };
    IoError { op, code }
}

pub(crate) fn relay_values(relays: Relays, up_bit: usize, down_bit: usize) -> LineValues {
    let (up, down) = relays.levels();
    let mut v = LineValues::default();
    v.set(up_bit, up);
    v.set(down_bit, down);
    v
}

/// Reads both lines of a two-line request; returns the levels of the lines
/// at bit indices `bits`.
fn get_pair(file: &File, bits: (usize, usize), op: &'static str) -> Result<(bool, bool), IoError> {
    let mut v = LineValues {
        bits: 0,
        mask: 0b11,
    };
    v2::get_line_values(file, &mut v).map_err(|e| uapi_err(op, &e))?;
    Ok((((v.bits >> bits.0) & 1) != 0, ((v.bits >> bits.1) & 1) != 0))
}

/// Duplicates the request fd into a plain [`File`] for the uAPI calls (the
/// request stays alive as long as any duplicate is open).
fn into_file(req: Request, what: &str) -> Result<File, OpenError> {
    req.as_fd()
        .try_clone_to_owned()
        .map(File::from)
        .map_err(|e| OpenError::new(format!("{what}: Dateideskriptor nicht duplizierbar"), e))
}

/// Requests the two relay lines as outputs, inactive.
pub(crate) fn request_relays(pins: &PinConfig, consumer: &str) -> Result<Request, OpenError> {
    Request::builder()
        .on_chip(pins.chip.clone())
        .with_consumer(consumer)
        .with_lines(&[pins.relay_up, pins.relay_down])
        .as_output(Value::Inactive)
        .request()
        .map_err(|e| {
            OpenError::new(
                format!(
                    "Relaisausgänge GPIO{} / GPIO{} auf {} nicht verfügbar",
                    pins.relay_up,
                    pins.relay_down,
                    pins.chip.display()
                ),
                e,
            )
        })
}

fn request_inputs(
    pins: &PinConfig,
    lines: [u32; 2],
    bias: Option<LineBias>,
    edge: EdgeDetection,
    what: &str,
) -> Result<File, OpenError> {
    let req = Request::builder()
        .on_chip(pins.chip.clone())
        .with_consumer(pins.consumer.as_str())
        .with_kernel_event_buffer_size(pins.event_buffer)
        .with_lines(&lines)
        .as_input()
        .with_bias(bias)
        .with_edge_detection(edge)
        .with_event_clock(EventClock::Monotonic)
        .request()
        .map_err(|e| {
            OpenError::new(
                format!(
                    "{what} (GPIO{} / GPIO{}) auf {} nicht verfügbar",
                    lines[0],
                    lines[1],
                    pins.chip.display()
                ),
                e,
            )
        })?;
    into_file(req, what)
}

fn register(epoll: &Epoll, fd: BorrowedFd<'_>, token: u64) -> Result<(), OpenError> {
    epoll
        .add(fd, EpollEvent::new(EpollFlags::EPOLLIN, token))
        .map_err(|e| OpenError::new("epoll-Registrierung fehlgeschlagen", e))
}

fn check_lines_free(chip: &Chip, pins: &PinConfig) -> Result<(), OpenError> {
    for (role, line) in pins.roles() {
        let info = chip.line_info(line).map_err(|e| {
            OpenError::new(format!("Zustand von GPIO{line} ({role}) nicht lesbar"), e)
        })?;
        if info.used {
            return Err(OpenError::new(
                line_busy_message(role, line, &info.consumer),
                "",
            ));
        }
    }
    Ok(())
}

/// One input line request with its queue of mapped events.
#[derive(Debug)]
struct EdgeSource {
    source: Source,
    file: File,
    raw: Box<[u64]>,
    event_words: usize,
    pending: Box<[InputEvent]>,
    head: usize,
    len: usize,
}

impl EdgeSource {
    fn new(source: Source, file: File) -> Self {
        let event_words = LineEdgeEvent::u64_size().max(1);
        Self {
            source,
            file,
            raw: vec![0; event_words * RAW_EVENTS].into_boxed_slice(),
            event_words,
            pending: vec![InputEvent::default(); PENDING].into_boxed_slice(),
            head: 0,
            len: 0,
        }
    }

    fn has_pending(&self) -> bool {
        self.head < self.len
    }

    fn peek_t(&self) -> Option<u64> {
        if self.has_pending() {
            self.pending.get(self.head).map(|e| e.t_us)
        } else {
            None
        }
    }

    fn pop(&mut self) -> Option<InputEvent> {
        if !self.has_pending() {
            return None;
        }
        let e = self.pending.get(self.head).copied();
        self.head += 1;
        e
    }

    /// Reads up to [`RAW_EVENTS`] kernel events if the queue is empty. Only
    /// called when epoll reported the fd readable, so `read` does not block.
    fn fill(&mut self, mapper: &mut EdgeMapper) -> Result<(), IoError> {
        if self.has_pending() {
            return Ok(());
        }
        self.head = 0;
        self.len = 0;
        let words = gpiocdev_uapi::read_event(&self.file, &mut self.raw)
            .map_err(|e| uapi_err("read_edge_events", &e))?;
        let Self {
            source,
            raw,
            event_words,
            pending,
            len,
            ..
        } = self;
        let words = words.min(raw.len());
        for chunk in raw[..words].chunks_exact(*event_words) {
            let le =
                LineEdgeEvent::from_slice(chunk).map_err(|e| uapi_err("decode_edge_event", &e))?;
            let edge = RawEdge {
                offset: le.offset,
                rising: le.kind == RISING_EDGE,
                timestamp_ns: le.timestamp_ns,
                seqno: le.seqno,
                line_seqno: le.line_seqno,
            };
            mapper.map(*source, &edge, |ev| {
                if let Some(slot) = pending.get_mut(*len) {
                    *slot = ev;
                    *len += 1;
                }
            });
        }
        Ok(())
    }
}

/// The Raspberry Pi hardware behind [`Io`]. See the module documentation.
///
/// Dropping it switches both relays off before the lines are released.
#[derive(Debug)]
pub struct LinuxIo {
    out: File,
    up_bit: usize,
    down_bit: usize,
    angle: EdgeSource,
    length: EdgeSource,
    remote: EdgeSource,
    angle_bits: (usize, usize),
    length_bits: (usize, usize),
    remote_bits: (usize, usize),
    remote_active_low: bool,
    mapper: EdgeMapper,
    epoll: Epoll,
    ready: [EpollEvent; READY],
    timer: TimerFd,
    armed: Option<u64>,
    wake: EventFd,
    signals: Option<SignalFd>,
}

impl LinuxIo {
    /// Opens the chip, checks the lines and requests them (relays first,
    /// inactive), and sets up the epoll reactor.
    pub fn open(pins: &PinConfig, opts: IoOptions) -> Result<LinuxIo, OpenError> {
        pins.validate()?;
        let chip = Chip::from_path(&pins.chip).map_err(|e| {
            OpenError::new(
                format!(
                    "GPIO-Chip {} kann nicht geöffnet werden",
                    pins.chip.display()
                ),
                e,
            )
        })?;
        let info = chip.info().map_err(|e| {
            OpenError::new(format!("GPIO-Chip {} nicht lesbar", pins.chip.display()), e)
        })?;
        pins.validate_for_chip(info.num_lines)?;
        if opts.check_consumers {
            check_lines_free(&chip, pins)?;
        }
        drop(chip);

        // Outputs first: the relays are defined off as early as possible.
        let out = into_file(request_relays(pins, &pins.consumer)?, "Relaisausgänge")?;
        let up_bit = bit_in_pair(pins.relay_up, pins.relay_down);
        let down_bit = bit_in_pair(pins.relay_down, pins.relay_up);

        let enc_bias = match pins.encoder_bias {
            Bias::PullUp => Some(LineBias::PullUp),
            Bias::PullDown => Some(LineBias::PullDown),
            Bias::Disabled => Some(LineBias::Disabled),
            Bias::AsIs => None,
        };
        let (remote_bias, remote_edge) = if pins.remote_active_low {
            (LineBias::PullUp, EdgeDetection::FallingEdge)
        } else {
            (LineBias::PullDown, EdgeDetection::RisingEdge)
        };
        let angle = request_inputs(
            pins,
            [pins.angle_a, pins.angle_b],
            enc_bias,
            EdgeDetection::BothEdges,
            "Winkelgeber",
        )?;
        let length = request_inputs(
            pins,
            [pins.length_a, pins.length_b],
            enc_bias,
            EdgeDetection::BothEdges,
            "Längengeber",
        )?;
        // No debounce period: the kernel debounces with a workqueue, which
        // would delay STOP by at least one jiffy.
        let remote = request_inputs(
            pins,
            [pins.remote_start, pins.remote_stop],
            Some(remote_bias),
            remote_edge,
            "Ferneingänge START/STOP",
        )?;

        let epoll = Epoll::new(EpollCreateFlags::EPOLL_CLOEXEC)
            .map_err(|e| OpenError::new("epoll nicht verfügbar", e))?;
        let timer = TimerFd::new(
            TimerClockId::CLOCK_MONOTONIC,
            TimerFlags::TFD_NONBLOCK | TimerFlags::TFD_CLOEXEC,
        )
        .map_err(|e| OpenError::new("timerfd nicht verfügbar", e))?;
        let wake = EventFd::from_flags(EfdFlags::EFD_NONBLOCK | EfdFlags::EFD_CLOEXEC)
            .map_err(|e| OpenError::new("eventfd nicht verfügbar", e))?;
        let signals = if opts.handle_signals {
            block_shutdown_signals()?;
            Some(
                SignalFd::with_flags(
                    &shutdown_sigset(),
                    SfdFlags::SFD_NONBLOCK | SfdFlags::SFD_CLOEXEC,
                )
                .map_err(|e| OpenError::new("signalfd nicht verfügbar", e))?,
            )
        } else {
            None
        };

        register(&epoll, angle.as_fd(), TOK_ANGLE)?;
        register(&epoll, length.as_fd(), TOK_LENGTH)?;
        register(&epoll, remote.as_fd(), TOK_REMOTE)?;
        register(&epoll, timer.as_fd(), TOK_TIMER)?;
        register(&epoll, wake.as_fd(), TOK_WAKE)?;
        if let Some(s) = &signals {
            register(&epoll, s.as_fd(), TOK_SIGNAL)?;
        }

        Ok(LinuxIo {
            out,
            up_bit,
            down_bit,
            angle: EdgeSource::new(Source::Angle, angle),
            length: EdgeSource::new(Source::Length, length),
            remote: EdgeSource::new(Source::Remote, remote),
            angle_bits: (
                bit_in_pair(pins.angle_a, pins.angle_b),
                bit_in_pair(pins.angle_b, pins.angle_a),
            ),
            length_bits: (
                bit_in_pair(pins.length_a, pins.length_b),
                bit_in_pair(pins.length_b, pins.length_a),
            ),
            remote_bits: (
                bit_in_pair(pins.remote_start, pins.remote_stop),
                bit_in_pair(pins.remote_stop, pins.remote_start),
            ),
            remote_active_low: pins.remote_active_low,
            mapper: EdgeMapper::new(pins),
            epoll,
            ready: [EpollEvent::empty(); READY],
            timer,
            armed: None,
            wake,
            signals,
        })
    }

    /// Edge counters (events and sequence number gaps per request).
    pub fn edge_stats(&self) -> EdgeStats {
        self.mapper.stats()
    }

    fn has_pending(&self) -> bool {
        self.angle.has_pending() || self.length.has_pending() || self.remote.has_pending()
    }

    fn arm_timer(&mut self, at_us: u64) -> Result<(), IoError> {
        if self.armed == Some(at_us) {
            return Ok(());
        }
        let ts = TimeSpec::from(Duration::from_micros(at_us.max(1)));
        self.timer
            .set(
                Expiration::OneShot(ts),
                TimerSetTimeFlags::TFD_TIMER_ABSTIME,
            )
            .map_err(|e| nix_err("timerfd_settime", e))?;
        self.armed = Some(at_us);
        Ok(())
    }

    fn drain_timer(&mut self) {
        let mut buf = [0u8; 8];
        // EAGAIN (already drained) is fine.
        let _ = nix::unistd::read(&self.timer, &mut buf);
        self.armed = None;
    }

    fn drain_signals(&self) -> bool {
        let Some(sfd) = &self.signals else {
            return false;
        };
        let mut any = false;
        // Bounded: standard signals do not queue.
        for _ in 0..8 {
            match sfd.read_signal() {
                Ok(Some(_)) => any = true,
                _ => break,
            }
        }
        any
    }
}

impl Drop for LinuxIo {
    fn drop(&mut self) {
        let off = relay_values(Relays::Off, self.up_bit, self.down_bit);
        let _ = v2::set_line_values(&self.out, &off);
    }
}

/// Cross-thread waker: writes to a duplicate of the `eventfd`.
#[derive(Debug)]
pub struct LinuxWaker(OwnedFd);

impl Waker for LinuxWaker {
    fn wake(&self) {
        // EAGAIN only if the counter is about to overflow: a wakeup is
        // pending anyway.
        let _ = nix::unistd::write(&self.0, &1u64.to_ne_bytes());
    }
}

/// Independent relay switch-off path: a duplicate of the output request fd,
/// both lines inactive with one ioctl. Usable from any thread, also while
/// the control thread hangs.
#[derive(Debug)]
pub struct LinuxRelayKill {
    file: File,
    off: LineValues,
}

impl RelayKill for LinuxRelayKill {
    fn relays_off(&self) {
        let _ = v2::set_line_values(&self.file, &self.off);
    }
}

impl Io for LinuxIo {
    type Waker = LinuxWaker;
    type Kill = LinuxRelayKill;

    fn now_us(&self) -> u64 {
        monotonic_us()
    }

    fn set_relays(&mut self, relays: Relays) -> Result<(), IoError> {
        let v = relay_values(relays, self.up_bit, self.down_bit);
        v2::set_line_values(&self.out, &v).map_err(|e| uapi_err("set_relays", &e))
    }

    fn wait(&mut self, until: WaitUntil, events: &mut [InputEvent]) -> Result<usize, IoError> {
        if events.is_empty() {
            return Ok(0);
        }
        let earliest = until.earliest();
        let timeout = if self.has_pending() || earliest <= monotonic_us() {
            EpollTimeout::ZERO
        } else {
            self.arm_timer(earliest)?;
            EpollTimeout::NONE
        };
        let n = loop {
            match self.epoll.wait(&mut self.ready, timeout) {
                Ok(n) => break n,
                Err(Errno::EINTR) => continue,
                Err(e) => return Err(nix_err("epoll_wait", e)),
            }
        };
        let mut tokens = [u64::MAX; READY];
        for (t, ev) in tokens.iter_mut().zip(self.ready.iter().take(n)) {
            *t = ev.data();
        }

        let mut shutdown = false;
        let mut wake = false;
        for &tok in tokens.iter().take(n) {
            match tok {
                TOK_ANGLE => self.angle.fill(&mut self.mapper)?,
                TOK_LENGTH => self.length.fill(&mut self.mapper)?,
                TOK_REMOTE => self.remote.fill(&mut self.mapper)?,
                TOK_TIMER => self.drain_timer(),
                TOK_WAKE => wake = true,
                TOK_SIGNAL => shutdown |= self.drain_signals(),
                _ => {}
            }
        }

        let mut k = 0;
        if shutdown {
            events[0] = InputEvent {
                t_us: 0,
                kind: EventKind::Shutdown,
            };
            k = 1;
        }
        while k < events.len() {
            let Some(ev) = self.remote.pop() else { break };
            events[k] = ev;
            k += 1;
        }
        while k < events.len() {
            let take_length = match (self.angle.peek_t(), self.length.peek_t()) {
                (None, None) => break,
                (Some(_), None) => false,
                (None, Some(_)) => true,
                (Some(a), Some(l)) => l < a,
            };
            let ev = if take_length {
                self.length.pop()
            } else {
                self.angle.pop()
            };
            let Some(ev) = ev else { break };
            events[k] = ev;
            k += 1;
        }
        if wake && k < events.len() {
            // Reset the counter only when the wakeup is delivered; otherwise
            // the fd stays readable for the next call.
            let _ = self.wake.read();
            events[k] = InputEvent {
                t_us: 0,
                kind: EventKind::Wake,
            };
            k += 1;
        }
        Ok(k)
    }

    fn read_levels(&mut self) -> Result<InputLevels, IoError> {
        let angle = get_pair(&self.angle.file, self.angle_bits, "read_levels")?;
        let length = get_pair(&self.length.file, self.length_bits, "read_levels")?;
        let (start, stop) = get_pair(&self.remote.file, self.remote_bits, "read_levels")?;
        let active_low = self.remote_active_low;
        Ok(InputLevels {
            angle,
            length,
            remote_start: start != active_low,
            remote_stop: stop != active_low,
        })
    }

    fn waker(&self) -> Result<LinuxWaker, IoError> {
        self.wake
            .as_fd()
            .try_clone_to_owned()
            .map(LinuxWaker)
            .map_err(|e| IoError {
                op: "dup eventfd",
                code: e.raw_os_error().unwrap_or(-1),
            })
    }

    fn relay_kill(&self) -> Result<LinuxRelayKill, IoError> {
        let file = self
            .out
            .as_fd()
            .try_clone_to_owned()
            .map(File::from)
            .map_err(|e| IoError {
                op: "dup relay request",
                code: e.raw_os_error().unwrap_or(-1),
            })?;
        Ok(LinuxRelayKill {
            file,
            off: relay_values(Relays::Off, self.up_bit, self.down_bit),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn relay_values_use_request_bit_order() {
        // GPIO20 < GPIO21: UP is bit 0, DOWN bit 1.
        let v = relay_values(Relays::Up, 0, 1);
        assert_eq!((v.bits, v.mask), (0b01, 0b11));
        let v = relay_values(Relays::Down, 0, 1);
        assert_eq!((v.bits, v.mask), (0b10, 0b11));
        let v = relay_values(Relays::Off, 0, 1);
        assert_eq!((v.bits, v.mask), (0b00, 0b11));
        // Swapped wiring (UP on the higher offset).
        let v = relay_values(Relays::Up, 1, 0);
        assert_eq!((v.bits, v.mask), (0b10, 0b11));
    }

    #[test]
    fn shutdown_signal_is_accepted_by_sigwait() {
        // In its own thread: the blocked signal stays pending for this
        // thread only, and sigwait takes it.
        std::thread::spawn(|| {
            block_shutdown_signals().unwrap();
            nix::sys::signal::raise(Signal::SIGINT).unwrap();
            assert_eq!(wait_shutdown_signal(), Ok("SIGINT"));
            nix::sys::signal::raise(Signal::SIGTERM).unwrap();
            assert_eq!(wait_shutdown_signal(), Ok("SIGTERM"));
        })
        .join()
        .unwrap();
    }

    #[test]
    fn monotonic_clock_is_nonzero_and_increasing() {
        let a = monotonic_us();
        std::thread::sleep(Duration::from_millis(2));
        let b = monotonic_us();
        assert!(a >= 1);
        assert!(b >= a + 1000, "{a} {b}");
    }
}
