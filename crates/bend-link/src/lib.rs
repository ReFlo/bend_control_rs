//! Host side of variant B: the Raspberry Pi talks to the STM32F103
//! co-processor over a serial link ([`bend_proto`]) and presents it to the
//! HMI as a [`bend_api::Machine`] ([`McuLink`]).
//!
//! ```text
//!  HMI ──send(Cmd)──▶ link thread ──HostMsg──▶ ┐
//!                     (handshake, heartbeat,   │ serial port / pipe
//!                      reconnect, status       │  (Connector)
//!                      timeout)                │
//!  HMI ◀─snapshot()── reader thread ◀─McuMsg── ┘
//!      ◀─try_event()─
//! ```
//!
//! Session per connection: `Hello` (version check) → `SetParams` →
//! `SetTarget` (if one is set) → `InhibitStart` (start inhibit of the
//! HMI) → heartbeat every
//! [`bend_proto::HEARTBEAT_PERIOD_MS`]. Without a status frame for
//! [`LinkConfig::status_timeout`] the link is reported down
//! ([`bend_api::MachineEvent::LinkDown`], `link_ok = false`) and rebuilt
//! with back-off. The MCU itself switches the relays off when the
//! heartbeat is missing, so a dead host never leaves the machine moving.
//!
//! An operator stop is repeated with every heartbeat until a status shows
//! the MCU idle, survives a reconnect (a stop requested while the link is
//! down is the first frame of the next connection), and a bend that was
//! running when the host lost the link is stopped by the host as well. An
//! MCU restart with the connection kept open is detected (uptime going
//! backwards) and parameters, target and start inhibit are sent again. The
//! start inhibit is checked against the state the MCU reports in every
//! status and sent again when a frame was lost.
//!
//! The control path runs on the MCU; this crate is supervision and
//! display only and may allocate.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod link;
mod map;
pub mod mem;
pub mod transport;

pub use link::{LinkConfig, LinkStats, MAX_EVENTS, McuLink};
pub use map::{apply_status, host_msg, link_params};
pub use transport::{Connection, Connector, SERIAL_READ_TIMEOUT, SerialConnector};
