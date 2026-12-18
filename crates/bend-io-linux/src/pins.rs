//! Pin assignment: which GPIO line does what.
//!
//! Line numbers are BCM GPIO numbers, which are the line offsets on
//! `/dev/gpiochip0` of the Raspberry Pi 3B+ (on a Pi 5 the 40-pin header is
//! `/dev/gpiochip4`). The defaults are the wiring of the existing machine
//! (`hardware.py` of the Python version).

use std::fmt;
use std::path::PathBuf;

/// Default GPIO character device (Raspberry Pi 3B+ / 4).
pub const DEFAULT_CHIP: &str = "/dev/gpiochip0";

/// Largest kernel edge event buffer per line request
/// (`GPIO_V2_LINES_MAX * 16` in the kernel).
pub const MAX_EVENT_BUFFER: u32 = 1024;

/// Default of [`PinConfig::encoder_reorder_window_ns`]: above the expected
/// spread of timestamps within one bank interrupt dispatch (around a
/// microsecond; to be confirmed with `enc-probe` on the Pi) and well below
/// the A/B spacing at the fastest hand movement (12.5 µs).
pub const DEFAULT_REORDER_WINDOW_NS: u32 = 4_000;

/// Bias (internal pull resistor) of the encoder inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Bias {
    /// Internal pull-up (as pigpio_encoder configured the lines).
    #[default]
    PullUp,
    /// Internal pull-down.
    PullDown,
    /// No internal pull resistor (push-pull encoder outputs).
    Disabled,
    /// Leave the bias as it is (configured in `config.txt`).
    AsIs,
}

/// GPIO assignment and request options of the Pi backend.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PinConfig {
    /// GPIO character device.
    pub chip: PathBuf,
    /// Consumer label shown by `gpioinfo` for the requested lines.
    pub consumer: String,
    /// Relay output "beam up" (`PIN_UP`).
    pub relay_up: u32,
    /// Relay output "beam down" (`PIN_DOWN`).
    pub relay_down: u32,
    /// Remote START input.
    pub remote_start: u32,
    /// Remote STOP input.
    pub remote_stop: u32,
    /// The remote inputs are active low (switch to ground, internal
    /// pull-up, falling edge = pressed). `false`: active high with
    /// pull-down, rising edge = pressed.
    pub remote_active_low: bool,
    /// Angle encoder channel A (CLK).
    pub angle_a: u32,
    /// Angle encoder channel B (DT).
    pub angle_b: u32,
    /// Length encoder channel A (CLK).
    pub length_a: u32,
    /// Length encoder channel B (DT).
    pub length_b: u32,
    /// Bias of the four encoder inputs.
    pub encoder_bias: Bias,
    /// Kernel edge event buffer per line request (1..=1024 events).
    pub event_buffer: u32,
    /// Two consecutive encoder events on different lines of one axis
    /// closer together than this (ns) have an ambiguous order (same bank
    /// interrupt dispatch, see [`crate::edge`]) and are reported as a lost
    /// edge. Must stay below the smallest real A/B edge spacing (length
    /// stop at 80 000 edges/s: 12 500 ns). `0` disables the check.
    pub encoder_reorder_window_ns: u32,
}

impl Default for PinConfig {
    fn default() -> Self {
        Self {
            chip: PathBuf::from(DEFAULT_CHIP),
            consumer: "bend-control".to_owned(),
            relay_up: 20,
            relay_down: 21,
            remote_start: 23,
            remote_stop: 24,
            remote_active_low: true,
            angle_a: 15,
            angle_b: 18,
            length_a: 13,
            length_b: 19,
            encoder_bias: Bias::PullUp,
            event_buffer: MAX_EVENT_BUFFER,
            encoder_reorder_window_ns: DEFAULT_REORDER_WINDOW_NS,
        }
    }
}

/// A role of a GPIO line (used in messages).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Role {
    /// Relay "beam up".
    RelayUp,
    /// Relay "beam down".
    RelayDown,
    /// Remote START input.
    RemoteStart,
    /// Remote STOP input.
    RemoteStop,
    /// Angle encoder channel A.
    AngleA,
    /// Angle encoder channel B.
    AngleB,
    /// Length encoder channel A.
    LengthA,
    /// Length encoder channel B.
    LengthB,
}

impl Role {
    /// German name for operator messages.
    pub fn name(self) -> &'static str {
        match self {
            Role::RelayUp => "Relais AUF",
            Role::RelayDown => "Relais AB",
            Role::RemoteStart => "Fern-START",
            Role::RemoteStop => "Fern-STOP",
            Role::AngleA => "Winkelgeber A",
            Role::AngleB => "Winkelgeber B",
            Role::LengthA => "Längengeber A",
            Role::LengthB => "Längengeber B",
        }
    }
}

impl fmt::Display for Role {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// Invalid pin configuration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PinError {
    /// No GPIO chip given.
    NoChip,
    /// One line is used for two roles.
    Duplicate {
        /// The line.
        line: u32,
        /// First role.
        first: Role,
        /// Second role.
        second: Role,
    },
    /// The line does not exist on the chip.
    OutOfRange {
        /// The role.
        role: Role,
        /// The configured line.
        line: u32,
        /// Number of lines of the chip.
        num_lines: u32,
    },
    /// The kernel event buffer size is not within 1..=1024.
    EventBuffer(u32),
}

impl fmt::Display for PinError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            PinError::NoChip => f.write_str("Kein GPIO-Chip angegeben"),
            PinError::Duplicate {
                line,
                first,
                second,
            } => write!(f, "GPIO{line} ist doppelt belegt ({first} und {second})"),
            PinError::OutOfRange {
                role,
                line,
                num_lines,
            } => write!(
                f,
                "GPIO{line} ({role}) existiert nicht, der Chip hat nur {num_lines} Leitungen"
            ),
            PinError::EventBuffer(n) => write!(
                f,
                "Ereignispuffer {n} ungültig (erlaubt 1 bis {MAX_EVENT_BUFFER})"
            ),
        }
    }
}

impl std::error::Error for PinError {}

impl PinConfig {
    /// All lines with their roles.
    pub fn roles(&self) -> [(Role, u32); 8] {
        [
            (Role::RelayUp, self.relay_up),
            (Role::RelayDown, self.relay_down),
            (Role::RemoteStart, self.remote_start),
            (Role::RemoteStop, self.remote_stop),
            (Role::AngleA, self.angle_a),
            (Role::AngleB, self.angle_b),
            (Role::LengthA, self.length_a),
            (Role::LengthB, self.length_b),
        ]
    }

    /// Role of a line, if it is used.
    pub fn role_of(&self, line: u32) -> Option<Role> {
        self.roles()
            .into_iter()
            .find(|&(_, l)| l == line)
            .map(|(r, _)| r)
    }

    /// Checks the configuration without looking at the hardware: chip
    /// given, every line used once, event buffer size valid.
    pub fn validate(&self) -> Result<(), PinError> {
        if self.chip.as_os_str().is_empty() {
            return Err(PinError::NoChip);
        }
        let roles = self.roles();
        for (i, &(first, line)) in roles.iter().enumerate() {
            if let Some(&(second, _)) = roles[i + 1..].iter().find(|&&(_, l)| l == line) {
                return Err(PinError::Duplicate {
                    line,
                    first,
                    second,
                });
            }
        }
        if self.event_buffer == 0 || self.event_buffer > MAX_EVENT_BUFFER {
            return Err(PinError::EventBuffer(self.event_buffer));
        }
        Ok(())
    }

    /// [`PinConfig::validate`] plus: every line exists on a chip with
    /// `num_lines` lines.
    pub fn validate_for_chip(&self, num_lines: u32) -> Result<(), PinError> {
        self.validate()?;
        for (role, line) in self.roles() {
            if line >= num_lines {
                return Err(PinError::OutOfRange {
                    role,
                    line,
                    num_lines,
                });
            }
        }
        Ok(())
    }
}

/// Bit index of `line` in a two-line request together with `other`.
///
/// The kernel numbers the lines of a request in the order of the offsets
/// array; `gpiocdev` sorts that array ascending before the request, so the
/// smaller offset is bit 0.
pub fn bit_in_pair(line: u32, other: u32) -> usize {
    usize::from(line > other)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_match_python_wiring() {
        let p = PinConfig::default();
        assert_eq!(p.chip, PathBuf::from("/dev/gpiochip0"));
        assert_eq!((p.relay_up, p.relay_down), (20, 21));
        assert_eq!((p.remote_start, p.remote_stop), (23, 24));
        assert_eq!((p.angle_a, p.angle_b), (15, 18));
        assert_eq!((p.length_a, p.length_b), (13, 19));
        assert!(p.remote_active_low);
        assert_eq!(p.event_buffer, 1024);
        assert_eq!(p.encoder_reorder_window_ns, 4_000);
        assert_eq!(p.validate(), Ok(()));
        // BCM2837 gpiochip0 has 54 lines.
        assert_eq!(p.validate_for_chip(54), Ok(()));
    }

    #[test]
    fn duplicate_lines_are_rejected() {
        let p = PinConfig {
            length_b: 15,
            ..PinConfig::default()
        };
        assert_eq!(
            p.validate(),
            Err(PinError::Duplicate {
                line: 15,
                first: Role::AngleA,
                second: Role::LengthB,
            })
        );
        assert_eq!(
            p.validate().unwrap_err().to_string(),
            "GPIO15 ist doppelt belegt (Winkelgeber A und Längengeber B)"
        );
        let p = PinConfig {
            relay_down: 20,
            ..PinConfig::default()
        };
        assert!(matches!(
            p.validate(),
            Err(PinError::Duplicate { line: 20, .. })
        ));
    }

    #[test]
    fn out_of_range_and_buffer_and_chip() {
        let p = PinConfig::default();
        assert_eq!(
            p.validate_for_chip(24),
            Err(PinError::OutOfRange {
                role: Role::RemoteStop,
                line: 24,
                num_lines: 24,
            })
        );
        let p = PinConfig {
            event_buffer: 0,
            ..PinConfig::default()
        };
        assert_eq!(p.validate(), Err(PinError::EventBuffer(0)));
        let p = PinConfig {
            event_buffer: 2048,
            ..PinConfig::default()
        };
        assert_eq!(p.validate(), Err(PinError::EventBuffer(2048)));
        let p = PinConfig {
            chip: PathBuf::new(),
            ..PinConfig::default()
        };
        assert_eq!(p.validate(), Err(PinError::NoChip));
    }

    #[test]
    fn roles_and_bits() {
        let p = PinConfig::default();
        assert_eq!(p.role_of(18), Some(Role::AngleB));
        assert_eq!(p.role_of(2), None);
        assert_eq!(bit_in_pair(20, 21), 0);
        assert_eq!(bit_in_pair(21, 20), 1);
        assert_eq!(bit_in_pair(18, 15), 1);
        assert_eq!(bit_in_pair(15, 18), 0);
    }
}
