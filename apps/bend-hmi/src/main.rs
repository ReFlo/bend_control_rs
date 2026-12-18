//! `bend-control` – operator application of the bend control.

#![forbid(unsafe_code)]

use clap::Parser;

fn main() -> std::process::ExitCode {
    bend_hmi::app::run(&bend_hmi::cli::Cli::parse())
}
