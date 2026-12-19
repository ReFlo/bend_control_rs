//! `bend-control`: the operator application of the bend control.
//!
//! * [`ui_model`] – all decisions of the operator interface (keypad, stop
//!   selection, display texts, settings page, zeroing dialogs), unit-tested
//!   without Slint.
//! * [`controller`] – connects the model with the machine
//!   ([`bend_api::Machine`]), the settings persister and the simulator.
//! * [`ui`] – Slint glue: `ui/app.slint` binds properties and callbacks
//!   only; a 33 ms timer pulls the snapshot and the events.
//! * [`backend`] – starting the `gpio` / `mcu` / `sim` backend, panic hook,
//!   `--relays-off`.
//! * [`cli`] – command line; [`watchdog`] – systemd notification;
//!   [`signals`] – SIGTERM/SIGINT; [`sim_panel`] – simulator side panel;
//!   [`app`] – start-up order and fault page.
//!
//! The only `unsafe` code is inside the Slint-generated module (macros of
//! Slint itself); everything written here is safe Rust.

#![deny(unsafe_code)]
#![warn(missing_docs)]

pub mod app;
pub mod backend;
pub mod cli;
pub mod controller;
pub mod signals;
pub mod sim_panel;
pub mod testing;
pub mod ui;
pub mod ui_model;
pub mod watchdog;
