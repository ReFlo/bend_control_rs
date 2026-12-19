//! Start-up and shutdown of `bend-control`.
//!
//! Order matters for safety:
//!
//! 1. Load `Settings.INI` (no threads yet).
//! 2. Block SIGTERM/SIGINT before any thread exists (all backends, see
//!    [`crate::signals`]): `gpio` receives them through the control
//!    loop's signalfd (relays off, loop exits, the GUI quits); `mcu` /
//!    `sim` through a small waiter thread (Stop, then the GUI quits).
//! 3. Start the persister and the machine; install the panic hook.
//! 4. Run the GUI with a 33 ms timer (snapshot, events, systemd
//!    watchdog).
//! 5. On exit: machine shutdown (relays off, threads joined), then the
//!    pending settings are saved.
//!
//! If the settings cannot be loaded or the machine does not start, a fault
//! page with the German message stays on the display (no machine runs,
//! the relays were never requested) instead of a black screen; the
//! process ends with a failure code when it is stopped.
//!
//! Exit code: 0 after a requested shutdown (signal, window closed); a
//! failure code when the local control loop died (e.g. GPIO I/O error), so
//! systemd (`Restart=on-failure`) starts the application again.

use std::process::ExitCode;
use std::time::Instant;

use bend_config::{ConfigFile, Persister};
use slint::{ComponentHandle, Timer, TimerMode};

use crate::backend;
use crate::cli::{Cli, SIMULATE_ENV};
use crate::controller::{Controller, lock_machine};
use crate::signals::{self, ShutdownFlag};
use crate::ui::{self, AppWindow, TICK, Ui};
use crate::ui_model::UiModel;
use crate::watchdog::{self, Watchdog};

/// Runs the application; returns the process exit code.
pub fn run(cli: &Cli) -> ExitCode {
    let simulate_env = std::env::var(SIMULATE_ENV).ok();
    let loaded = ConfigFile::load(cli.config_path());

    if cli.relays_off {
        // Works even with a broken settings file (then: gpio).
        let ini_backend = loaded
            .as_ref()
            .map(|l| l.settings.backend)
            .unwrap_or(bend_api::Backend::Gpio);
        return match backend::relays_off(cli.backend(simulate_env.as_deref(), ini_backend)) {
            Ok(msg) => {
                eprintln!("{msg}");
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("Relais konnten nicht abgeschaltet werden: {e}");
                ExitCode::FAILURE
            }
        };
    }

    // Before any thread exists (persister, backend, Slint): SIGTERM and
    // SIGINT must never kill the process with the default action.
    if let Err(e) = signals::block() {
        eprintln!("Warnung: {e}");
    }
    let shutdown = ShutdownFlag::new();

    let loaded = match loaded {
        Ok(l) => l,
        Err(e) => {
            let msg = format!("Einstellungen konnten nicht geladen werden: {e}");
            eprintln!("{msg}");
            return fault_screen(&msg, cli.fullscreen, &shutdown);
        }
    };
    let backend = cli.backend(simulate_env.as_deref(), loaded.settings.backend);

    let serial_port = cli.serial_port(loaded.file.get("serial_port"));
    let mut warnings: Vec<String> = loaded.warnings.iter().map(ToString::to_string).collect();
    let settings = loaded.settings;
    let persister = match Persister::spawn(loaded.file) {
        Ok(p) => Some(p),
        Err(e) => {
            warnings.push(format!("Einstellungen werden nicht gespeichert: {e}"));
            None
        }
    };

    let started = match backend::start(backend, settings.machine_params(), &serial_port) {
        Ok(s) => s,
        Err(e) => {
            let msg = format!("Maschine konnte nicht gestartet werden: {e}");
            eprintln!("{msg}");
            drop(persister);
            return fault_screen(&msg, cli.fullscreen, &shutdown);
        }
    };
    let machine = started.machine.clone();
    backend::install_panic_hook(started.machine.clone(), started.kill);
    warnings.extend(started.warnings);
    if backend != bend_api::Backend::Gpio
        && let Err(e) = signals::spawn_waiter(shutdown.clone(), Some(machine.clone()))
    {
        warnings.push(e);
    }
    for w in &warnings {
        eprintln!("Warnung: {w}");
    }

    let (mut model, effects) = UiModel::create(settings, backend, true);
    model.add_warnings(warnings);
    let sim_panel = cfg!(feature = "desktop") && started.sim.is_some();
    let ctrl = Controller::new(model, effects, started.machine, persister, started.sim);

    let code = match AppWindow::new() {
        Ok(window) => run_window(window, ctrl, sim_panel, cli.fullscreen, &shutdown),
        Err(e) => {
            eprintln!("Oberfläche konnte nicht gestartet werden: {e}");
            ExitCode::FAILURE
        }
    };

    // Idempotent: also covers the path without a window.
    lock_machine(&machine).shutdown();
    code
}

fn run_window(
    window: AppWindow,
    ctrl: Controller,
    sim_panel: bool,
    fullscreen: bool,
    shutdown: &ShutdownFlag,
) -> ExitCode {
    let ui = Ui::new(window, ctrl, sim_panel);
    if fullscreen {
        ui.window().window().set_fullscreen(true);
    }
    let mut ticker = ui.ticker();
    let mut dog = Watchdog::from_env();
    let signal = shutdown.clone();
    let timer = Timer::default();
    timer.start(TimerMode::Repeated, TICK, move || {
        if let Some((snapshot, quit)) = ticker() {
            watchdog::send(dog.poll(&snapshot, Instant::now()));
            if quit || signal.is_requested() {
                let _ = slint::quit_event_loop();
            }
        }
    });
    let result = ui.window().run();
    timer.stop();
    drop(timer);
    ui.with_controller(|c| lock_machine(c.machine()).shutdown());
    if let Some(Err(e)) = ui.with_controller(Controller::flush) {
        eprintln!("Einstellungen konnten nicht gespeichert werden: {e}");
    }
    let quit = ui.should_quit();
    let requested = shutdown.is_requested()
        || ui
            .with_controller(|c| c.model().shutdown_requested())
            .unwrap_or(false);
    drop(ui);
    exit_code(result.map_err(|e| e.to_string()), quit, requested)
}

/// Exit code of the GUI run. `quit`: the local control loop ended;
/// `requested`: a shutdown was requested (signal).
fn exit_code(result: Result<(), String>, quit: bool, requested: bool) -> ExitCode {
    if exit_success(result, quit, requested) {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

/// Whether the GUI run ends with exit code 0 (messages for the journal).
fn exit_success(result: Result<(), String>, quit: bool, requested: bool) -> bool {
    match result {
        Ok(()) if quit && !requested => {
            // Not 0: systemd (Restart=on-failure) starts the application
            // again.
            eprintln!("Steuerschleife unerwartet beendet – Neustart durch systemd");
            false
        }
        Ok(()) if quit => {
            eprintln!("Steuerung beendet");
            true
        }
        Ok(()) => true,
        Err(e) => {
            eprintln!("Fehler der Oberfläche: {e}");
            false
        }
    }
}

/// Start-up failed (settings or machine): shows `message` on the fault
/// page until the application is stopped (signal or window closed). No
/// machine runs. Feeds the systemd watchdog while the GUI is alive, so the
/// service does not end in a restart loop with a black screen. Always ends
/// with a failure code.
fn fault_screen(message: &str, fullscreen: bool, shutdown: &ShutdownFlag) -> ExitCode {
    if let Err(e) = signals::spawn_waiter(shutdown.clone(), None) {
        eprintln!("Warnung: {e}");
    }
    watchdog::send_status(message);
    let window = match AppWindow::new() {
        Ok(w) => w,
        Err(e) => {
            eprintln!("Oberfläche konnte nicht gestartet werden: {e}");
            return ExitCode::FAILURE;
        }
    };
    ui::show_fault(&window, message);
    if fullscreen {
        window.window().set_fullscreen(true);
    }
    let mut dog = Watchdog::from_env();
    let signal = shutdown.clone();
    let timer = Timer::default();
    timer.start(TimerMode::Repeated, TICK, move || {
        watchdog::send(dog.poll_alive(Instant::now()));
        if signal.is_requested() {
            let _ = slint::quit_event_loop();
        }
    });
    if let Err(e) = window.run() {
        eprintln!("Fehler der Oberfläche: {e}");
    }
    timer.stop();
    ExitCode::FAILURE
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exit_codes() {
        // Local control loop died (I/O error): failure, systemd restarts.
        assert!(!exit_success(Ok(()), true, false));
        // SIGTERM on gpio (ShutdownRequested before LinkDown).
        assert!(exit_success(Ok(()), true, true));
        // SIGTERM on mcu / sim, or the window was closed.
        assert!(exit_success(Ok(()), false, true));
        assert!(exit_success(Ok(()), false, false));
        assert!(!exit_success(Err("x".to_owned()), false, false));
    }
}
