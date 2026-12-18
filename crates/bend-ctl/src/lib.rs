//! Control runtime of the bend control, platform independent.
//!
//! * [`Io`] – the hardware abstraction of the control thread (implemented
//!   by `bend-io-linux` on the Raspberry Pi and by [`sim::SimIo`] here).
//! * [`ControlLoop`] – the event-driven control loop: owns the
//!   [`bend_core::BendSequencer`] and both quadrature decoders, executes
//!   commands from the HMI, drives the relays and publishes a
//!   [`bend_api::Snapshot`] lock-free. Never allocates after start-up.
//! * [`Supervisor`] – watches the loop's heartbeat and switches the relays
//!   off through an independent path if the loop stalls.
//! * [`ControlMachine`] – loop + thread + supervisor behind the
//!   [`bend_api::Machine`] trait.
//! * [`sim`] – the simulated machine ([`sim::spawn_sim`]) for the HMI's
//!   `--simulate` mode and for tests.
//!
//! Data flow:
//!
//! ```text
//!  HMI thread                        control thread ("bend-ctl")
//!  ──────────                        ───────────────────────────
//!  Machine::send ──► rtrb ring ──────► ControlLoop::iterate
//!       └──────────► Waker::wake ────► Io::wait returns
//!  Machine::snapshot ◄─ seqlock ◄────── publish (every iteration)
//!  Machine::try_event ◄─ rtrb ring ◄─── CtlEvent
//!                                      heartbeat ──► supervisor thread
//! ```
//!
//! Safety-relevant behaviour (all covered by tests): STOP (command or
//! remote edge) switches the relays off in the same iteration; a remote
//! START is accepted only if the input is still active 300 µs after its
//! edge; any lost angle edge aborts with `EncoderFault` and clears the
//! zeroed state; the relays are switched off on every exit path,
//! including panics (drop of the loop while unwinding).

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod ctl;
pub mod io;
mod machine;
pub mod sim;
mod snapshot;
mod supervisor;

pub use ctl::{
    CMD_CAPACITY, ControlLoop, CtlConfig, CtlEvent, CtlHandle, EVENT_BUF, EVENT_CAPACITY, Flow,
    MAX_CMDS_PER_ITERATION, SnapshotReader,
};
pub use io::{Axis, EventKind, InputEvent, InputLevels, Io, IoError, RelayKill, WaitUntil, Waker};
pub use machine::{ControlMachine, SpawnError, ThreadInit};
pub use snapshot::SnapshotCell;
pub use supervisor::{RelaysOffPolicy, Supervisor, SupervisorPolicy};

/// Installs a panic hook that switches the relays off through `kill`
/// before the previous hook runs (important with `panic = "abort"`, where
/// no destructors run).
pub fn install_relays_off_panic_hook(kill: Box<dyn RelayKill>) {
    let previous = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        kill.relays_off();
        previous(info);
    }));
}
