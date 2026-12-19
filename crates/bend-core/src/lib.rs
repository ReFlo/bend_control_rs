//! Hardware- and GUI-independent core of the bend control.
//!
//! This crate is `no_std` and contains no `unsafe` code, so the very same
//! logic runs
//!
//! * in the real-time control thread on the Raspberry Pi (variant A),
//! * on the STM32F103 co-processor (variant B), and
//! * in the simulator and the unit tests on a development PC.
//!
//! The bend sequence ([`sequencer::BendSequencer`]) works on integer encoder
//! counts and microseconds only, so it behaves bit-identically on every
//! target and needs no floating point unit. Conversion between engineering
//! units (degrees, millimetres, seconds) and counts happens once, in
//! [`settings::Settings::machine_params`].
//!
//! It is a port of `bend_logic.py` from the Python version
//! (<https://github.com/ReFlo/bend_control>).

#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod keypad;
pub mod quad;
pub mod sequencer;
pub mod settings;
pub mod units;
pub mod wrap;

pub use sequencer::{
    BendResult, BendSequencer, MIN_REVERSE_DEADTIME_US, Phase, Relays, SeqParams, StartError,
};
pub use settings::{MachineParams, Settings, SettingsError};
