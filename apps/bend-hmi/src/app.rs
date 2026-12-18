//! Start-up and shutdown of `bend-control`.
//!
//! Order matters for safety:
//!
//! 1. Load `Settings.INI` (no threads yet).
//! 2. Backend `gpio`: block SIGTERM/SIGINT before any thread exists, so
//!    they reach the control loop through its signalfd (relays off, loop
//!    exits, the GUI quits).
//! 3. Start the persister and the machine; install the panic hook.
//! 4. Run the GUI with a 33 ms timer (snapshot, events, systemd
//!    watchdog).
//! 5. On exit: machine shutdown (relays off, threads joined), then the
//!    pending settings are saved.

use std::process::ExitCode;
use std::time::Instant;

use bend_config::{ConfigFile, Persister};
use slint::{ComponentHandle, Timer, TimerMode};

use crate::backend;
use crate::cli::{Cli, SIMULATE_ENV};
use crate::controller::{Controller, lock_machine};
use crate::ui::{AppWindow, TICK, Ui};
use crate::ui_model::UiModel;
use crate::watchdog::{self, Watchdog};

/// Runs the application; returns the process exit code.
pub fn run(cli: &Cli) -> ExitCode {
    let simulate_env = std::env::var(SIMULATE_ENV).ok();
    let path = cli.config_path();
    let loaded = ConfigFile::load(&path);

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

    let loaded = match loaded {
        Ok(l) => l,
        Err(e) => {
            eprintln!("Einstellungen konnten nicht geladen werden: {e}");
            return ExitCode::FAILURE;
        }
    };
    let backend = cli.backend(simulate_env.as_deref(), loaded.settings.backend);

    #[cfg(target_os = "linux")]
    {
        if backend == bend_api::Backend::Gpio
            && let Err(e) = bend_io_linux::block_shutdown_signals()
        {
            eprintln!("Warnung: {e}");
        }
    }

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
            eprintln!("Maschine konnte nicht gestartet werden: {e}");
            return ExitCode::FAILURE;
        }
    };
    let machine = started.machine.clone();
    backend::install_panic_hook(started.machine.clone(), started.kill);
    warnings.extend(started.warnings);
    for w in &warnings {
        eprintln!("Warnung: {w}");
    }

    let (mut model, effects) = UiModel::create(settings, backend, true);
    model.add_warnings(warnings);
    let sim_panel = cfg!(feature = "desktop") && started.sim.is_some();
    let ctrl = Controller::new(model, effects, started.machine, persister, started.sim);

    let code = match AppWindow::new() {
        Ok(window) => run_window(window, ctrl, sim_panel, cli.fullscreen),
        Err(e) => {
            eprintln!("Oberfläche konnte nicht gestartet werden: {e}");
            ExitCode::FAILURE
        }
    };

    // Idempotent: also covers the path without a window.
    lock_machine(&machine).shutdown();
    code
}

fn run_window(window: AppWindow, ctrl: Controller, sim_panel: bool, fullscreen: bool) -> ExitCode {
    let ui = Ui::new(window, ctrl, sim_panel);
    if fullscreen {
        ui.window().window().set_fullscreen(true);
    }
    let mut ticker = ui.ticker();
    let mut dog = Watchdog::from_env();
    let timer = Timer::default();
    timer.start(TimerMode::Repeated, TICK, move || {
        if let Some((snapshot, quit)) = ticker() {
            watchdog::send(dog.poll(&snapshot, Instant::now()));
            if quit {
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
    drop(ui);
    match result {
        Ok(()) if quit => {
            eprintln!("Steuerung beendet");
            ExitCode::SUCCESS
        }
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("Fehler der Oberfläche: {e}");
            ExitCode::FAILURE
        }
    }
}
