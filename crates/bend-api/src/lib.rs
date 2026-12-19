//! Interface between the HMI (GUI) and the machine backends.
//!
//! The GUI only ever talks to a [`Machine`]: it sends [`Cmd`]s, polls a
//! [`Snapshot`] (≈30 Hz) and drains [`MachineEvent`]s. Three backends
//! implement it:
//!
//! | backend | crate | where the control loop runs |
//! |---|---|---|
//! | `sim`  | `bend-ctl` (`SimIo`) | thread on the PC, simulated machine |
//! | `gpio` | `bend-ctl` + `bend-io-linux` | real-time thread on the Pi (variant A) |
//! | `mcu`  | `bend-link` | STM32F103 co-processor (variant B) |
//!
//! Rules for implementors:
//!
//! * [`Machine::send`] never blocks for long and never allocates on the
//!   control path; commands are executed asynchronously.
//! * [`Cmd::Stop`] has priority and must reach the relays as fast as the
//!   backend allows.
//! * Dropping a `Machine` (or calling [`Machine::shutdown`]) switches both
//!   relays off.
//! * While [`Cmd::InhibitStart`]`(true)` is in effect, every start (HMI
//!   [`Cmd::Start`] and the remote START input) is refused with
//!   [`StartError::Inhibited`]. The inhibit never affects [`Cmd::Stop`],
//!   the remote STOP or a bend that is already running.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub use bend_core::settings::Backend;
pub use bend_core::{BendResult, MachineParams, Relays, StartError};

/// Command from the HMI to the machine.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Cmd {
    /// New machine parameters (after loading / changing settings). Refused
    /// with [`MachineEvent::CommandRejected`] while a bend runs.
    SetParams(MachineParams),
    /// Target angle in x4 counts for the next start, also used by the
    /// remote start input.
    SetTarget(i64),
    /// Start a bend to the stored target ([`Cmd::SetTarget`]).
    Start,
    /// Operator stop: relays off immediately.
    Stop,
    /// The beam is at its zero position: set the angle to 0 and mark the
    /// angle axis as zeroed.
    ZeroAngle,
    /// The stop is at its zero position: set the length to 0.
    ZeroLength,
    /// Clear a latched fault.
    Acknowledge,
    /// Start inhibit: `true` while the operator has the settings page or a
    /// zeroing dialog open, `false` on the main page. (The start-up fault
    /// screen runs without a machine, so there is nothing to inhibit; an
    /// STM32 left behind latches `LinkLost`, or starts inhibited after a
    /// reset.) While set, [`Cmd::Start`] and the remote START are refused with
    /// [`StartError::Inhibited`]; STOP and a running bend are not affected.
    /// Never rejected.
    InhibitStart(bool),
}

/// Phase of the bend sequence, as shown to the operator.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PhaseKind {
    /// No bend running.
    #[default]
    Idle,
    /// Moving up.
    MovingUp,
    /// Pause at the target.
    Dwell,
    /// Moving back home.
    MovingDown,
}

impl PhaseKind {
    /// From [`bend_core::Phase::code`].
    pub fn from_code(code: u8) -> PhaseKind {
        match code {
            1 => PhaseKind::MovingUp,
            2 => PhaseKind::Dwell,
            3 => PhaseKind::MovingDown,
            _ => PhaseKind::Idle,
        }
    }

    /// True while a bend runs.
    pub fn is_active(self) -> bool {
        self != PhaseKind::Idle
    }
}

/// Consistent view of the machine state, cheap to copy.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Snapshot {
    /// Which backend produced this snapshot.
    pub backend: Option<Backend>,
    /// Angle in x4 counts (relative to the last zeroing).
    pub angle: i64,
    /// Length in x4 counts (relative to the last zeroing).
    pub length: i64,
    /// Current relay outputs.
    pub relays: Relays,
    /// Current phase.
    pub phase: PhaseKind,
    /// Angle axis zeroed (start is refused otherwise).
    pub angle_zeroed: bool,
    /// Length axis zeroed since start-up and no steps lost since.
    pub length_zeroed: bool,
    /// Latched fault that must be acknowledged.
    pub fault: Option<BendResult>,
    /// Result of the last bend.
    pub last_result: Option<BendResult>,
    /// Stored target in x4 counts.
    pub target: i64,
    /// Remote start input active.
    pub remote_start: bool,
    /// Remote stop input active.
    pub remote_stop: bool,
    /// Starts are inhibited ([`Cmd::InhibitStart`]); for `mcu` the state
    /// the MCU reports (the host's own state while the link is down).
    pub start_inhibited: bool,
    /// Detected lost encoder edges (angle) since the last zeroing.
    pub lost_edges_angle: u32,
    /// Detected lost encoder edges (length) since the last zeroing.
    pub lost_edges_length: u32,
    /// Backend is connected and alive (always true for `sim` / `gpio`
    /// while the control thread runs; link state for `mcu`).
    pub link_ok: bool,
    /// Largest observed reaction time of the control loop in µs (`gpio`),
    /// or largest gap between status frames in µs (`mcu`).
    pub max_latency_us: u32,
    /// Firmware version `(major, minor, patch)` (`mcu` only).
    pub firmware: Option<(u8, u8, u8)>,
    /// Monotonic counter, increases with every published snapshot.
    pub seq: u64,
}

/// Something happened that the HMI should report.
#[derive(Debug, Clone, PartialEq)]
pub enum MachineEvent {
    /// A bend finished (also when stopped or aborted).
    Finished(BendResult),
    /// A start was refused.
    StartRejected(StartError),
    /// Another command was refused (e.g. zeroing while moving).
    CommandRejected(Cmd),
    /// The backend became available (`mcu`: link established).
    LinkUp,
    /// The backend is not available (`mcu`: link lost; the MCU stops the
    /// machine on its own).
    LinkDown,
    /// The backend is ending because a shutdown was requested (`gpio` /
    /// `sim`: SIGTERM/SIGINT or [`Machine::shutdown`]). A following
    /// [`MachineEvent::LinkDown`] is then the expected end, not a fault.
    /// Without this event, a `LinkDown` of a local control loop means it
    /// died (e.g. I/O error).
    ShutdownRequested,
    /// Diagnostic message for the log / diagnosis page.
    Diagnostic(String),
}

/// A machine backend.
pub trait Machine: Send {
    /// Queues a command. Never blocks for long.
    fn send(&self, cmd: Cmd);
    /// Latest state.
    fn snapshot(&self) -> Snapshot;
    /// Next pending event, if any.
    fn try_event(&self) -> Option<MachineEvent>;
    /// Switches the relays off and stops the backend's threads.
    fn shutdown(&mut self);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn phase_codes_match_core() {
        use bend_core::Phase;
        assert_eq!(PhaseKind::from_code(Phase::Idle.code()), PhaseKind::Idle);
        let up = Phase::MovingUp {
            start_us: 0,
            target: 0,
            peak: 0,
        };
        assert_eq!(PhaseKind::from_code(up.code()), PhaseKind::MovingUp);
        assert_eq!(
            PhaseKind::from_code(Phase::Dwell { until_us: 0 }.code()),
            PhaseKind::Dwell
        );
        let down = Phase::MovingDown {
            start_us: 0,
            low: 0,
        };
        assert_eq!(PhaseKind::from_code(down.code()), PhaseKind::MovingDown);
        assert!(!PhaseKind::default().is_active());
    }

    #[test]
    fn machine_is_object_safe() {
        fn _takes(_: &dyn Machine) {}
    }
}
