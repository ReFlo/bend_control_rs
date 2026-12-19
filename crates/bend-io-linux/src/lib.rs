//! Raspberry Pi hardware backend of the bend control (variant A):
//! implementation of [`bend_ctl::Io`] on the Linux GPIO character device.
//!
//! * Relays UP / DOWN (GPIO20 / GPIO21) in **one** output line request, so
//!   both lines change with a single `GPIO_V2_LINE_SET_VALUES` ioctl;
//!   requested inactive.
//! * Remote START / STOP (GPIO23 / GPIO24): inputs with pull-up, falling
//!   edge events, **no** kernel debounce (the kernel implements debouncing
//!   with a workqueue, which adds at least one jiffy to the STOP path).
//! * Angle encoder (A = GPIO15, B = GPIO18) and length encoder (A = GPIO13,
//!   B = GPIO19): both-edge events with `CLOCK_MONOTONIC` timestamps and a
//!   kernel event buffer of 1024 events, one request per encoder so a flood
//!   of length edges cannot push angle or STOP events out of a shared FIFO.
//!   Sequence number gaps, and A/B events too close together to know
//!   their order, are reported as lost edges ([`edge`]).
//! * An `epoll` reactor over the line request fds, a `timerfd` for the next
//!   deadline, an `eventfd` for command wakeups and a `signalfd` for
//!   SIGTERM / SIGINT (→ [`bend_ctl::EventKind::Shutdown`]).
//!   [`bend_ctl::Io::wait`] does not allocate.
//! * [`rt`]: `SCHED_FIFO` 80, CPU affinity (CPU 3) and `mlockall` for the
//!   control thread, each best effort with a warning.
//! * Fail-safe helpers: `relays_off_standalone` (for
//!   `bend-control --relays-off` in `ExecStopPost` and panic hooks),
//!   `startup_warnings` (persisting GPIO outputs, serial console on the
//!   encoder pins) and a check that no other consumer holds our lines.
//!
//! All hardware access is compiled only on Linux (`target_os = "linux"`);
//! on other systems the crate contains just the platform independent
//! parts ([`pins`], [`edge`], [`checks`], [`rt`] configuration), so the
//! workspace builds and tests everywhere.
//!
//! The Linux entry points are `LinuxIo::open` and `spawn_gpio`
//! (re-exported at the crate root on Linux).

#![deny(unsafe_code)]
#![warn(missing_docs)]

pub mod checks;
pub mod edge;
pub mod pins;
pub mod rt;

#[cfg(target_os = "linux")]
mod linux;

#[cfg(target_os = "linux")]
pub use linux::{
    GpioOptions, IoOptions, LinuxIo, LinuxRelayKill, LinuxWaker, block_shutdown_signals,
    monotonic_us, relays_off_standalone, spawn_gpio, spawn_gpio_with, startup_warnings,
    wait_shutdown_signal,
};

pub use pins::{Bias, PinConfig, PinError, Role};
pub use rt::RtConfig;

use std::fmt;

/// Opening the GPIO hardware failed (start-up only, so it may allocate).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct OpenError {
    /// What was being done, in German (operator message).
    pub context: String,
    /// The underlying error (OS / kernel message).
    pub detail: String,
}

impl OpenError {
    /// A new error.
    pub fn new(context: impl Into<String>, detail: impl fmt::Display) -> Self {
        Self {
            context: context.into(),
            detail: detail.to_string(),
        }
    }
}

impl fmt::Display for OpenError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.detail.is_empty() {
            f.write_str(&self.context)
        } else {
            write!(f, "{}: {}", self.context, self.detail)
        }
    }
}

impl std::error::Error for OpenError {}

impl From<PinError> for OpenError {
    fn from(e: PinError) -> Self {
        OpenError::new(format!("Ungültige Pinbelegung: {e}"), "")
    }
}

/// Starting the GPIO backend failed.
#[derive(Debug)]
pub enum GpioError {
    /// The hardware could not be opened.
    Open(OpenError),
    /// The control thread could not be started.
    Spawn(bend_ctl::SpawnError),
}

impl fmt::Display for GpioError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            GpioError::Open(e) => write!(f, "{e}"),
            GpioError::Spawn(e) => write!(f, "{e}"),
        }
    }
}

impl std::error::Error for GpioError {}

impl From<OpenError> for GpioError {
    fn from(e: OpenError) -> Self {
        GpioError::Open(e)
    }
}

impl From<bend_ctl::SpawnError> for GpioError {
    fn from(e: bend_ctl::SpawnError) -> Self {
        GpioError::Spawn(e)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn open_error_display() {
        let e = OpenError::new(
            "GPIO-Chip /dev/gpiochip0 kann nicht geöffnet werden",
            "EACCES",
        );
        assert_eq!(
            e.to_string(),
            "GPIO-Chip /dev/gpiochip0 kann nicht geöffnet werden: EACCES"
        );
        let e = OpenError::from(PinError::EventBuffer(0));
        assert_eq!(
            e.to_string(),
            "Ungültige Pinbelegung: Ereignispuffer 0 ungültig (erlaubt 1 bis 1024)"
        );
        let g = GpioError::from(e.clone());
        assert_eq!(g.to_string(), e.to_string());
    }
}
