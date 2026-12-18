//! Command line of `bend-control`.

use std::path::PathBuf;

use bend_api::Backend;
use clap::{Parser, ValueEnum};

/// Default `Settings.INI` on the Raspberry Pi (state directory of the
/// systemd service).
pub const LINUX_CONFIG_PATH: &str = "/var/lib/bend-control/Settings.INI";
/// Default `Settings.INI` elsewhere (working directory).
pub const LOCAL_CONFIG_PATH: &str = "Settings.INI";
/// Environment variable that selects the simulator (as in the Python
/// version), value `1`.
pub const SIMULATE_ENV: &str = "BEND_SIMULATE";
/// Default serial port of the STM32 link on Linux (Pi UART, GPIO14/15).
pub const LINUX_SERIAL_PORT: &str = "/dev/ttyAMA0";
/// Default serial port of the STM32 link elsewhere.
pub const OTHER_SERIAL_PORT: &str = "COM3";

/// Machine backend on the command line.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum BackendArg {
    /// Raspberry Pi GPIO (variant A).
    Gpio,
    /// STM32 co-processor over the serial link (variant B).
    Mcu,
    /// Simulator.
    Sim,
}

impl From<BackendArg> for Backend {
    fn from(b: BackendArg) -> Backend {
        match b {
            BackendArg::Gpio => Backend::Gpio,
            BackendArg::Mcu => Backend::Mcu,
            BackendArg::Sim => Backend::Sim,
        }
    }
}

/// Steuerung der Schwenkbiegemaschine.
#[derive(Debug, Clone, PartialEq, Eq, Parser)]
#[command(name = "bend-control", version, about)]
pub struct Cli {
    /// Einstellungsdatei (Standard: /var/lib/bend-control/Settings.INI unter
    /// Linux, sonst ./Settings.INI).
    #[arg(long, value_name = "PFAD")]
    pub config: Option<PathBuf>,
    /// Simulator statt Maschine verwenden (auch mit BEND_SIMULATE=1).
    #[arg(long, conflicts_with = "backend")]
    pub simulate: bool,
    /// Backend, überschreibt `backend` aus der Einstellungsdatei.
    #[arg(long, value_enum)]
    pub backend: Option<BackendArg>,
    /// Serielle Schnittstelle der STM32-Steuerung (Backend mcu),
    /// überschreibt `serial_port` aus der Einstellungsdatei.
    #[arg(long, value_name = "GERÄT")]
    pub serial_port: Option<String>,
    /// Nur die Relais abschalten und beenden (systemd ExecStopPost).
    #[arg(long)]
    pub relays_off: bool,
    /// Vollbild.
    #[arg(long)]
    pub fullscreen: bool,
}

/// Default path of `Settings.INI`.
pub fn default_config_path() -> PathBuf {
    if cfg!(target_os = "linux") {
        PathBuf::from(LINUX_CONFIG_PATH)
    } else {
        PathBuf::from(LOCAL_CONFIG_PATH)
    }
}

/// Default serial port.
pub fn default_serial_port() -> &'static str {
    if cfg!(target_os = "linux") {
        LINUX_SERIAL_PORT
    } else {
        OTHER_SERIAL_PORT
    }
}

impl Cli {
    /// `Settings.INI` to use.
    pub fn config_path(&self) -> PathBuf {
        self.config.clone().unwrap_or_else(default_config_path)
    }

    /// Backend: `--backend`, then `--simulate` / `BEND_SIMULATE=1`
    /// (`simulate_env` is the variable's value), then the setting from the
    /// INI file.
    pub fn backend(&self, simulate_env: Option<&str>, from_ini: Backend) -> Backend {
        if let Some(b) = self.backend {
            b.into()
        } else if self.simulate || simulate_env.is_some_and(|v| v.trim() == "1") {
            Backend::Sim
        } else {
            from_ini
        }
    }

    /// Serial port: `--serial-port`, then `serial_port` from the INI file,
    /// then the platform default.
    pub fn serial_port(&self, from_ini: Option<&str>) -> String {
        let from_ini = from_ini.map(str::trim).filter(|s| !s.is_empty());
        match (self.serial_port.as_deref(), from_ini) {
            (Some(port), _) | (None, Some(port)) => port.to_owned(),
            (None, None) => default_serial_port().to_owned(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::CommandFactory;

    fn parse(args: &[&str]) -> Result<Cli, clap::Error> {
        Cli::try_parse_from(std::iter::once("bend-control").chain(args.iter().copied()))
    }

    #[test]
    fn definition_is_valid() {
        Cli::command().debug_assert();
    }

    #[test]
    fn defaults() {
        let c = parse(&[]).unwrap();
        assert_eq!(c.config_path(), default_config_path());
        assert!(!c.simulate && !c.relays_off && !c.fullscreen);
        assert_eq!(c.backend(None, Backend::Gpio), Backend::Gpio);
        assert_eq!(c.backend(None, Backend::Mcu), Backend::Mcu);
        assert_eq!(c.serial_port(None), default_serial_port());
        if cfg!(target_os = "linux") {
            assert_eq!(
                c.config_path(),
                PathBuf::from("/var/lib/bend-control/Settings.INI")
            );
        } else {
            assert_eq!(c.config_path(), PathBuf::from("Settings.INI"));
        }
    }

    #[test]
    fn all_options() {
        let c = parse(&[
            "--config",
            "x/Settings.INI",
            "--backend",
            "mcu",
            "--serial-port",
            "/dev/ttyACM0",
            "--relays-off",
            "--fullscreen",
        ])
        .unwrap();
        assert_eq!(c.config_path(), PathBuf::from("x/Settings.INI"));
        assert_eq!(c.backend(Some("1"), Backend::Gpio), Backend::Mcu);
        assert_eq!(c.serial_port(Some("/dev/ttyAMA0")), "/dev/ttyACM0");
        assert!(c.relays_off && c.fullscreen);
    }

    #[test]
    fn simulate_flag_and_environment() {
        let c = parse(&["--simulate"]).unwrap();
        assert_eq!(c.backend(None, Backend::Gpio), Backend::Sim);
        let c = parse(&[]).unwrap();
        assert_eq!(c.backend(Some("1"), Backend::Gpio), Backend::Sim);
        assert_eq!(c.backend(Some(" 1 "), Backend::Gpio), Backend::Sim);
        assert_eq!(c.backend(Some("0"), Backend::Gpio), Backend::Gpio);
        assert_eq!(c.backend(Some(""), Backend::Mcu), Backend::Mcu);
    }

    #[test]
    fn simulate_conflicts_with_backend() {
        assert!(parse(&["--simulate", "--backend", "gpio"]).is_err());
        assert!(parse(&["--backend", "usb"]).is_err());
        let c = parse(&["--backend", "sim"]).unwrap();
        assert_eq!(c.backend(None, Backend::Gpio), Backend::Sim);
    }

    #[test]
    fn serial_port_from_ini() {
        let c = parse(&[]).unwrap();
        assert_eq!(c.serial_port(Some(" /dev/ttyUSB0 ")), "/dev/ttyUSB0");
        assert_eq!(c.serial_port(Some("  ")), default_serial_port());
    }
}
