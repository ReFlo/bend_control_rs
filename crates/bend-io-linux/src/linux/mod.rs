//! Linux-only part: [`LinuxIo`], spawning the control machine and the
//! fail-safe helpers.

mod io;

pub use io::{
    IoOptions, LinuxIo, LinuxRelayKill, LinuxWaker, block_shutdown_signals, monotonic_us,
    wait_shutdown_signal,
};

use bend_api::MachineParams;
use bend_ctl::{
    ControlMachine, CtlConfig, Io, RelaysOffPolicy, SpawnError, SupervisorPolicy, ThreadInit,
};
use gpiocdev::line::Value;

use crate::checks::{
    CMDLINE, PERSIST_OUTPUTS_PARAM, persist_outputs_warning, serial_console_warning,
};
use crate::pins::PinConfig;
use crate::rt::{self, RtConfig};
use crate::{GpioError, OpenError};

/// Options of [`spawn_gpio_with`].
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct GpioOptions {
    /// Options of the hardware access.
    pub io: IoOptions,
    /// Control loop configuration (backend `Gpio`, 10 ms tick, 300 µs
    /// START re-check, 50 ms supervisor timeout by default).
    pub ctl: CtlConfig,
    /// Real-time setup of the control thread.
    pub rt: RtConfig,
}

/// Starts the control machine on the Pi with default options: opens the
/// GPIO lines of `pins`, spawns the control thread (`SCHED_FIFO` 80 on
/// CPU 3, `mlockall`) and the supervisor, whose stall policy switches the
/// relays off through an independent fd.
pub fn spawn_gpio(params: MachineParams, pins: &PinConfig) -> Result<ControlMachine, GpioError> {
    spawn_gpio_with(params, pins, &GpioOptions::default())
}

/// [`spawn_gpio`] with explicit options. Real-time setup problems are
/// printed as warnings on stderr (journal) and do not prevent the start.
pub fn spawn_gpio_with(
    params: MachineParams,
    pins: &PinConfig,
    opts: &GpioOptions,
) -> Result<ControlMachine, GpioError> {
    let io = LinuxIo::open(pins, opts.io)?;
    let kill = io.relay_kill().map_err(SpawnError::Io)?;
    let policy: Box<dyn SupervisorPolicy> = Box::new(RelaysOffPolicy(Box::new(kill)));
    let rt_cfg = opts.rt;
    let init: ThreadInit = Box::new(move || {
        for w in rt::apply(&rt_cfg) {
            eprintln!("Warnung: {w}");
        }
    });
    ControlMachine::spawn_with(io, params, opts.ctl, policy, init).map_err(GpioError::from)
}

/// Switches both relays off without a running control loop: requests the
/// relay lines of `pins` (on `pins.chip`) as outputs, inactive, and
/// releases them again.
///
/// Used by `bend-control --relays-off` in the systemd unit's
/// `ExecStopPost` (after a crash or `kill -9`) and as a last resort. Fails
/// if another process still holds the lines (then that process is alive
/// and responsible for them).
pub fn relays_off_standalone(pins: &PinConfig) -> Result<(), OpenError> {
    let consumer = format!("{}-relays-off", pins.consumer);
    let req = io::request_relays(pins, &consumer)?;
    for line in [pins.relay_up, pins.relay_down] {
        req.set_value(line, Value::Inactive).map_err(|e| {
            OpenError::new(format!("GPIO{line} konnte nicht abgeschaltet werden"), e)
        })?;
    }
    Ok(())
}

/// Start-up warnings about the system configuration (German, for the log
/// and the diagnosis page): released outputs keep their level
/// (`persist_gpio_outputs=Y`), serial console on a used UART line. Missing
/// files (non-Raspberry-Pi kernel) produce no warning.
pub fn startup_warnings(pins: &PinConfig) -> Vec<String> {
    let mut w = Vec::new();
    if let Ok(v) = std::fs::read_to_string(PERSIST_OUTPUTS_PARAM)
        && let Some(msg) = persist_outputs_warning(&v)
    {
        w.push(msg);
    }
    if let Ok(cmdline) = std::fs::read_to_string(CMDLINE)
        && let Some(msg) = serial_console_warning(&cmdline, pins)
    {
        w.push(msg);
    }
    w
}
