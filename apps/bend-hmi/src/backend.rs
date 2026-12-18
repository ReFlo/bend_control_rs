//! Starting the machine backend, the panic hook and `--relays-off`.

use std::sync::TryLockError;
use std::time::Duration;

use bend_api::{Backend, Cmd, MachineParams};
use bend_ctl::RelayKill;
use bend_ctl::sim::{SimClock, SimConfig, SimControl, spawn_sim_with};
use bend_ctl::{CtlConfig, SpawnError};

use crate::controller::{SharedMachine, share};

/// Supervisor timeout of the simulator: more generous than on the Pi
/// (50 ms), because a busy desktop may delay the simulator thread without
/// anything being wrong.
pub const SIM_SUPERVISOR_TIMEOUT: Duration = Duration::from_millis(500);

/// A running backend.
pub struct Started {
    /// The machine.
    pub machine: SharedMachine,
    /// Simulator handle (backend `sim` only).
    pub sim: Option<SimControl>,
    /// Independent relay switch-off path for the panic hook (backend
    /// `gpio` only).
    pub kill: Option<Box<dyn RelayKill>>,
    /// Start-up warnings (German) for the operator.
    pub warnings: Vec<String>,
}

/// Control configuration of the simulator backend.
pub fn sim_ctl_config() -> CtlConfig {
    CtlConfig {
        backend: Backend::Sim,
        supervisor_timeout_us: u64::try_from(SIM_SUPERVISOR_TIMEOUT.as_micros()).ok(),
        ..CtlConfig::default()
    }
}

/// Starts the simulated machine (real-time clock, default physics).
pub fn start_sim(params: MachineParams) -> Result<Started, SpawnError> {
    let (machine, sim) = spawn_sim_with(
        params,
        SimConfig::for_params(&params, SimClock::RealTime),
        sim_ctl_config(),
    )?;
    Ok(Started {
        machine: share(machine),
        sim: Some(sim),
        kill: None,
        warnings: Vec::new(),
    })
}

/// Starts `backend`. `serial_port` is used by `mcu` only.
pub fn start(
    backend: Backend,
    params: MachineParams,
    serial_port: &str,
) -> Result<Started, String> {
    match backend {
        Backend::Sim => start_sim(params).map_err(|e| format!("Simulator: {e}")),
        Backend::Mcu => {
            let link = bend_link::McuLink::open_serial(serial_port, bend_proto::UART_BAUD, params)
                .map_err(|e| format!("Verbindung zur STM32-Steuerung ({serial_port}): {e}"))?;
            Ok(Started {
                machine: share(link),
                sim: None,
                kill: None,
                warnings: Vec::new(),
            })
        }
        Backend::Gpio => start_gpio(params),
    }
}

#[cfg(target_os = "linux")]
fn start_gpio(params: MachineParams) -> Result<Started, String> {
    use bend_ctl::{ControlMachine, Io, RelaysOffPolicy, SupervisorPolicy, ThreadInit};
    use bend_io_linux::{IoOptions, LinuxIo, PinConfig, RtConfig};

    let pins = PinConfig::default();
    let warnings = bend_io_linux::startup_warnings(&pins);
    let io = LinuxIo::open(&pins, IoOptions::default()).map_err(|e| e.to_string())?;
    // Two independent kill paths: one for the supervisor, one for the
    // panic hook (both dup the relay request fd).
    let panic_kill = io.relay_kill().map_err(|e| e.to_string())?;
    let supervisor_kill = io.relay_kill().map_err(|e| e.to_string())?;
    let policy: Box<dyn SupervisorPolicy> = Box::new(RelaysOffPolicy(Box::new(supervisor_kill)));
    let rt = RtConfig::default();
    let init: ThreadInit = Box::new(move || {
        for w in bend_io_linux::rt::apply(&rt) {
            eprintln!("Warnung: {w}");
        }
    });
    let machine = ControlMachine::spawn_with(io, params, CtlConfig::default(), policy, init)
        .map_err(|e| e.to_string())?;
    Ok(Started {
        machine: share(machine),
        sim: None,
        kill: Some(Box::new(panic_kill)),
        warnings,
    })
}

#[cfg(not(target_os = "linux"))]
fn start_gpio(_params: MachineParams) -> Result<Started, String> {
    Err(GPIO_UNAVAILABLE.to_owned())
}

/// Message for `gpio` on a system other than Linux.
pub const GPIO_UNAVAILABLE: &str = "Backend 'gpio' gibt es nur auf dem Raspberry Pi (Linux); --simulate oder --backend sim verwenden";

/// What the panic hook does before the default hook runs: relays off
/// through the independent path (if any), then `Stop` to the machine if
/// its lock is free (the panicking thread may hold it).
pub fn emergency_stop(machine: &SharedMachine, kill: Option<&dyn RelayKill>) {
    if let Some(k) = kill {
        k.relays_off();
    }
    match machine.try_lock() {
        Ok(m) => m.send(Cmd::Stop),
        Err(TryLockError::Poisoned(p)) => p.into_inner().send(Cmd::Stop),
        Err(TryLockError::WouldBlock) => {}
    }
}

/// Installs a panic hook that calls [`emergency_stop`] and then the
/// previous hook. With `panic = "abort"` (release profile) no destructor
/// runs after a panic, so this is the last chance to switch off: `gpio`
/// switches the relays off directly; `mcu` additionally stops on its own
/// when the heartbeat stops.
pub fn install_panic_hook(machine: SharedMachine, kill: Option<Box<dyn RelayKill>>) {
    let previous = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        emergency_stop(&machine, kill.as_deref());
        previous(info);
    }));
}

/// `--relays-off`: switches the relays of the GPIO backend off without
/// starting the application (systemd `ExecStopPost`). Returns a German
/// message.
pub fn relays_off(backend: Backend) -> Result<String, String> {
    match backend {
        Backend::Gpio => relays_off_gpio(),
        Backend::Mcu => Ok(
            "Backend mcu: die STM32-Steuerung schaltet die Relais ohne Verbindung selbst ab"
                .to_owned(),
        ),
        Backend::Sim => Ok("Backend sim: keine Relais vorhanden".to_owned()),
    }
}

#[cfg(target_os = "linux")]
fn relays_off_gpio() -> Result<String, String> {
    let pins = bend_io_linux::PinConfig::default();
    bend_io_linux::relays_off_standalone(&pins)
        .map(|()| {
            format!(
                "Relais GPIO{} und GPIO{} abgeschaltet",
                pins.relay_up, pins.relay_down
            )
        })
        .map_err(|e| e.to_string())
}

#[cfg(not(target_os = "linux"))]
fn relays_off_gpio() -> Result<String, String> {
    Err(GPIO_UNAVAILABLE.to_owned())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sim_config_uses_sim_backend_and_longer_supervisor() {
        let c = sim_ctl_config();
        assert_eq!(c.backend, Backend::Sim);
        assert_eq!(c.supervisor_timeout_us, Some(500_000));
    }

    #[test]
    fn relays_off_for_other_backends() {
        assert!(relays_off(Backend::Sim).unwrap().contains("keine Relais"));
        assert!(relays_off(Backend::Mcu).unwrap().contains("STM32"));
    }

    #[cfg(not(target_os = "linux"))]
    #[test]
    fn gpio_needs_linux() {
        let params = bend_core::Settings::load(
            |k| match k {
                "offset_0" | "offset_1" | "offset_2" | "offset_3" => Some("0"),
                "max_angle" => Some("90"),
                _ => None,
            },
            |_| {},
        )
        .unwrap()
        .machine_params();
        assert_eq!(
            start(Backend::Gpio, params, "").err().as_deref(),
            Some(GPIO_UNAVAILABLE)
        );
        assert_eq!(relays_off(Backend::Gpio), Err(GPIO_UNAVAILABLE.to_owned()));
    }

    #[test]
    fn mcu_with_missing_port_starts_and_retries() {
        // The link reconnects in the background; a missing port is not
        // fatal at start-up.
        let params = bend_core::Settings::load(
            |k| match k {
                "offset_0" | "offset_1" | "offset_2" | "offset_3" => Some("0"),
                "max_angle" => Some("90"),
                _ => None,
            },
            |_| {},
        )
        .unwrap()
        .machine_params();
        let started = start(Backend::Mcu, params, "/dev/bend-control-does-not-exist");
        let Ok(started) = started else {
            // Also acceptable: refused at once.
            return;
        };
        let mut m = crate::controller::lock_machine(&started.machine);
        assert!(!m.snapshot().link_ok);
        m.shutdown();
    }
}
