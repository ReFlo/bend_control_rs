//! Settings in engineering units and their conversion to machine parameters
//! in counts / microseconds.
//!
//! Reading and writing the INI file is done by `bend-config`; this module
//! only interprets key/value pairs, so it can be tested and used without
//! `std`. The rules follow `load_settings` of the Python version: required
//! values (`offset_0..3`, `max_angle`) must be present and valid, optional
//! values fall back to safe defaults.

use core::fmt;

use crate::sequencer::SeqParams;
use crate::units::{self, DEFAULT_ANGLE_DIVISOR, DEFAULT_LENGTH_DIVISOR};

/// Number of selectable stops (stop buttons).
pub const STOP_COUNT: usize = 4;

/// Default values (as in `BendController.__init__` of the Python version
/// where one exists).
pub mod defaults {
    /// Switch the beam off this many degrees before the target.
    pub const TOLERANCE_DEG: f64 = 0.9;
    /// The beam is "home" at or below this angle.
    pub const HOME_ANGLE_DEG: f64 = 1.0;
    /// Pause at the target angle in seconds.
    pub const DWELL_S: f64 = 1.0;
    /// After this many seconds the beam must have passed `stall_min_angle`.
    pub const STALL_TIMEOUT_S: f64 = 1.0;
    /// See [`STALL_TIMEOUT_S`].
    pub const STALL_MIN_ANGLE_DEG: f64 = 5.0;
    /// Maximum duration of one movement in seconds.
    pub const MAX_MOVE_TIME_S: f64 = 30.0;
    /// Minimum time with both relays off before reversing, in ms.
    pub const REVERSE_DEADTIME_MS: f64 = 50.0;
    /// Smallest accepted `reverse_deadtime_ms`; smaller values are refused
    /// with a warning and replaced by [`REVERSE_DEADTIME_MS`]. Matches
    /// [`crate::sequencer::MIN_REVERSE_DEADTIME_US`].
    pub const MIN_REVERSE_DEADTIME_MS: f64 = 50.0;
    /// Abort when the angle exceeds `max_angle` by this many degrees.
    pub const OVERTRAVEL_MARGIN_DEG: f64 = 5.0;
    /// Abort when the beam moves this many degrees against the commanded
    /// direction.
    pub const WRONG_DIRECTION_MARGIN_DEG: f64 = 2.0;
    /// Angles below this are implausible (encoder fault / not zeroed).
    pub const MIN_PLAUSIBLE_ANGLE_DEG: f64 = -30.0;
}

/// Which machine backend the HMI talks to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Backend {
    /// Variant A: GPIO of the Raspberry Pi.
    Gpio,
    /// Variant B: STM32 co-processor over a serial link.
    Mcu,
    /// Simulator (development PC).
    Sim,
}

impl Backend {
    /// Name as written in `Settings.INI`.
    pub fn as_str(self) -> &'static str {
        match self {
            Backend::Gpio => "gpio",
            Backend::Mcu => "mcu",
            Backend::Sim => "sim",
        }
    }

    /// Parses the INI value (case-insensitive, surrounding blanks ignored).
    pub fn parse(s: &str) -> Option<Backend> {
        let s = s.trim();
        [Backend::Gpio, Backend::Mcu, Backend::Sim]
            .into_iter()
            .find(|b| s.eq_ignore_ascii_case(b.as_str()))
    }
}

/// A required setting is missing or invalid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingsError {
    /// The key is missing.
    Missing(&'static str),
    /// The value cannot be used.
    Invalid(&'static str),
}

impl fmt::Display for SettingsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SettingsError::Missing(k) => write!(f, "required setting '{k}' is missing"),
            SettingsError::Invalid(k) => write!(f, "required setting '{k}' is invalid"),
        }
    }
}

/// All settings in engineering units.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Settings {
    /// Offsets of the four stops in mm (`offset_0..3`).
    pub offsets: [f64; STOP_COUNT],
    /// Largest target angle in degrees.
    pub max_angle: f64,
    /// Last target angle in degrees.
    pub set_angle: f64,
    /// Selected stop, 1-based (`stop_offset` in the INI file).
    pub stop_index: u8,
    /// x1 encoder counts per degree.
    pub angle_divisor: f64,
    /// x1 encoder counts per mm.
    pub length_divisor: f64,
    /// See [`defaults::TOLERANCE_DEG`].
    pub tolerance: f64,
    /// See [`defaults::HOME_ANGLE_DEG`].
    pub home_angle: f64,
    /// See [`defaults::DWELL_S`].
    pub dwell_s: f64,
    /// See [`defaults::STALL_TIMEOUT_S`].
    pub stall_timeout_s: f64,
    /// See [`defaults::STALL_MIN_ANGLE_DEG`].
    pub stall_min_angle: f64,
    /// See [`defaults::MAX_MOVE_TIME_S`].
    pub max_move_time_s: f64,
    /// See [`defaults::REVERSE_DEADTIME_MS`].
    pub reverse_deadtime_ms: f64,
    /// Count the angle encoder the other way round.
    pub angle_invert: bool,
    /// Count the length encoder the other way round.
    pub length_invert: bool,
    /// Machine backend.
    pub backend: Backend,
}

/// Machine parameters in counts / µs plus the scaling factors.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MachineParams {
    /// Parameters of the bend sequence.
    pub seq: SeqParams,
    /// x1 counts per degree (from the INI file).
    pub angle_divisor: f64,
    /// x1 counts per mm (from the INI file).
    pub length_divisor: f64,
    /// Count the angle encoder the other way round.
    pub angle_invert: bool,
    /// Count the length encoder the other way round.
    pub length_invert: bool,
}

impl MachineParams {
    /// Angle in degrees for x4 counts.
    pub fn angle_deg(&self, counts: i64) -> f64 {
        units::counts_to_units(counts, self.angle_divisor).unwrap_or(0.0)
    }

    /// Length in mm for x4 counts.
    pub fn length_mm(&self, counts: i64) -> f64 {
        units::counts_to_units(counts, self.length_divisor).unwrap_or(0.0)
    }

    /// x4 counts for an angle in degrees.
    pub fn angle_counts(&self, deg: f64) -> i64 {
        units::units_to_counts(deg, self.angle_divisor).unwrap_or(0)
    }
}

impl Settings {
    /// Reads settings from key/value pairs (`get(key)` returns the raw
    /// string). Problems with optional keys are reported to `warn` and
    /// replaced by defaults.
    pub fn load<'a>(
        get: impl Fn(&str) -> Option<&'a str>,
        mut warn: impl FnMut(&'static str),
    ) -> Result<Settings, SettingsError> {
        fn required<'a>(
            get: &impl Fn(&str) -> Option<&'a str>,
            key: &'static str,
        ) -> Result<f64, SettingsError> {
            let raw = get(key).ok_or(SettingsError::Missing(key))?;
            let v: f64 = raw
                .trim()
                .parse()
                .map_err(|_| SettingsError::Invalid(key))?;
            if !v.is_finite() {
                return Err(SettingsError::Invalid(key));
            }
            Ok(v)
        }

        let offsets = [
            required(&get, "offset_0")?,
            required(&get, "offset_1")?,
            required(&get, "offset_2")?,
            required(&get, "offset_3")?,
        ];
        let max_angle = required(&get, "max_angle")?;
        if max_angle <= 0.0 {
            return Err(SettingsError::Invalid("max_angle"));
        }

        // Optional number with a validity check; falls back to `default`.
        let mut opt = |key: &'static str, default: f64, ok: fn(f64) -> bool| -> f64 {
            match get(key) {
                None => default,
                Some(raw) => match raw.trim().parse::<f64>() {
                    Ok(v) if v.is_finite() && ok(v) => v,
                    _ => {
                        warn(key);
                        default
                    }
                },
            }
        };

        let set_angle = opt("set_angle", 0.0, |v| v >= 0.0);
        let set_angle = if set_angle > max_angle {
            // reported via the same mechanism as other invalid values
            0.0
        } else {
            set_angle
        };
        let stop_index = opt("stop_offset", 1.0, |v| {
            let i = v as i64; // int(float(x)) truncates like Python
            (1..=STOP_COUNT as i64).contains(&i)
        }) as u8;
        let positive = |v: f64| v > 0.0;
        let non_negative = |v: f64| v >= 0.0;
        let non_zero = |v: f64| v != 0.0;

        let s = Settings {
            offsets,
            max_angle,
            set_angle,
            stop_index,
            angle_divisor: opt("angle_divisor", DEFAULT_ANGLE_DIVISOR, non_zero),
            length_divisor: opt("length_divisor", DEFAULT_LENGTH_DIVISOR, non_zero),
            tolerance: opt("tolerance", defaults::TOLERANCE_DEG, non_negative),
            home_angle: opt("home_angle", defaults::HOME_ANGLE_DEG, non_negative),
            dwell_s: opt("dwell_s", defaults::DWELL_S, non_negative),
            stall_timeout_s: opt("stall_timeout_s", defaults::STALL_TIMEOUT_S, positive),
            stall_min_angle: opt(
                "stall_min_angle",
                defaults::STALL_MIN_ANGLE_DEG,
                non_negative,
            ),
            max_move_time_s: opt("max_move_time_s", defaults::MAX_MOVE_TIME_S, positive),
            // Hard safety limit: the dead time before reversing cannot be
            // configured below 50 ms.
            reverse_deadtime_ms: opt("reverse_deadtime_ms", defaults::REVERSE_DEADTIME_MS, |v| {
                v >= defaults::MIN_REVERSE_DEADTIME_MS
            }),
            angle_invert: false,
            length_invert: false,
            backend: Backend::Gpio,
        };
        drop(opt);

        let mut s = s;
        if let Some(raw) = get("set_angle") {
            // A value above max_angle is invalid (Python falls back to 0).
            if raw.trim().parse::<f64>().is_ok_and(|v| v > max_angle) {
                warn("set_angle");
            }
        }
        s.angle_invert = parse_bool(get("angle_invert"), "angle_invert", &mut warn);
        s.length_invert = parse_bool(get("length_invert"), "length_invert", &mut warn);
        s.backend = match get("backend") {
            None => Backend::Gpio,
            Some(raw) => Backend::parse(raw).unwrap_or_else(|| {
                warn("backend");
                Backend::Gpio
            }),
        };
        Ok(s)
    }

    /// Offset of the selected stop in mm.
    pub fn stop_offset(&self) -> f64 {
        stop_offset_for(self.stop_index, &self.offsets).unwrap_or(self.offsets[0])
    }

    /// Converts to machine parameters (counts and µs).
    pub fn machine_params(&self) -> MachineParams {
        let c = |deg: f64| units::units_to_counts(deg, self.angle_divisor).unwrap_or(0);
        let us = |s: f64| secs_to_us(s);
        MachineParams {
            seq: SeqParams {
                tolerance: c(self.tolerance),
                home: c(self.home_angle),
                dwell_us: us(self.dwell_s),
                stall_timeout_us: us(self.stall_timeout_s),
                stall_min: c(self.stall_min_angle),
                max_move_us: us(self.max_move_time_s),
                reverse_deadtime_us: us(self.reverse_deadtime_ms / 1000.0),
                max_angle: c(self.max_angle),
                overtravel_margin: c(defaults::OVERTRAVEL_MARGIN_DEG),
                wrong_direction_margin: c(defaults::WRONG_DIRECTION_MARGIN_DEG),
                min_plausible: c(defaults::MIN_PLAUSIBLE_ANGLE_DEG),
            },
            angle_divisor: self.angle_divisor,
            length_divisor: self.length_divisor,
            angle_invert: self.angle_invert,
            length_invert: self.length_invert,
        }
    }
}

fn parse_bool(raw: Option<&str>, key: &'static str, warn: &mut impl FnMut(&'static str)) -> bool {
    match raw.map(str::trim) {
        None => false,
        Some(v) => {
            // configparser.getboolean() accepts these.
            for t in ["1", "yes", "true", "on"] {
                if v.eq_ignore_ascii_case(t) {
                    return true;
                }
            }
            for f in ["0", "no", "false", "off"] {
                if v.eq_ignore_ascii_case(f) {
                    return false;
                }
            }
            warn(key);
            false
        }
    }
}

/// Seconds to microseconds, saturating, for non-negative finite values.
pub fn secs_to_us(s: f64) -> u64 {
    if s.is_nan() || s <= 0.0 {
        return 0;
    }
    let us = s * 1_000_000.0 + 0.5;
    if us >= u64::MAX as f64 {
        u64::MAX
    } else {
        us as u64
    }
}

/// Offset for stop button `index` (1-based, as stored in Settings.INI).
pub fn stop_offset_for(index: u8, offsets: &[f64; STOP_COUNT]) -> Option<f64> {
    if (1..=STOP_COUNT as u8).contains(&index) {
        Some(offsets[usize::from(index) - 1])
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::vec::Vec;

    fn base() -> Vec<(&'static str, &'static str)> {
        std::vec![
            ("set_angle", "55.9"),
            ("stop_offset", "1.0"),
            ("offset_0", "68.0"),
            ("offset_1", "700.0"),
            ("offset_2", "438.0"),
            ("offset_3", "1138.0"),
            ("max_angle", "120"),
        ]
    }

    fn load(
        kv: &[(&'static str, &'static str)],
    ) -> (Result<Settings, SettingsError>, Vec<&'static str>) {
        let mut warnings = Vec::new();
        let r = Settings::load(
            |k| kv.iter().rev().find(|(kk, _)| *kk == k).map(|(_, v)| *v),
            |k| warnings.push(k),
        );
        (r, warnings)
    }

    #[test]
    fn load_defaults() {
        let (s, w) = load(&base());
        let s = s.unwrap();
        assert!(w.is_empty());
        assert_eq!(s.offsets, [68.0, 700.0, 438.0, 1138.0]);
        assert_eq!(s.max_angle, 120.0);
        assert_eq!(s.set_angle, 55.9);
        assert_eq!(s.stop_index, 1);
        assert_eq!(s.stop_offset(), 68.0);
        assert_eq!(s.length_divisor, DEFAULT_LENGTH_DIVISOR);
        assert_eq!(s.angle_divisor, DEFAULT_ANGLE_DIVISOR);
        assert_eq!(s.backend, Backend::Gpio);
    }

    #[test]
    fn length_divisor_from_config() {
        let mut kv = base();
        kv.push(("length_divisor", "100"));
        assert_eq!(load(&kv).0.unwrap().length_divisor, 100.0);
    }

    #[test]
    fn invalid_values_fall_back() {
        let mut kv = base();
        kv.extend([
            ("set_angle", "999"),
            ("stop_offset", "7"),
            ("length_divisor", "0"),
            ("tolerance", "-1"),
            ("backend", "foo"),
            ("angle_invert", "maybe"),
        ]);
        let (s, w) = load(&kv);
        let s = s.unwrap();
        assert_eq!(s.set_angle, 0.0);
        assert_eq!(s.stop_index, 1);
        assert_eq!(s.length_divisor, DEFAULT_LENGTH_DIVISOR);
        assert_eq!(s.tolerance, defaults::TOLERANCE_DEG);
        assert_eq!(s.backend, Backend::Gpio);
        assert!(!s.angle_invert);
        for k in [
            "set_angle",
            "stop_offset",
            "length_divisor",
            "tolerance",
            "backend",
            "angle_invert",
        ] {
            assert!(w.contains(&k), "no warning for {k}: {w:?}");
        }
    }

    #[test]
    fn reverse_deadtime_below_minimum_is_refused() {
        for raw in ["0", "10", "49.9", "-5"] {
            let mut kv = base();
            kv.extend([("reverse_deadtime_ms", raw), ("dwell_s", "0")]);
            let (s, w) = load(&kv);
            let s = s.unwrap();
            assert_eq!(
                s.reverse_deadtime_ms,
                defaults::REVERSE_DEADTIME_MS,
                "{raw}"
            );
            assert!(w.contains(&"reverse_deadtime_ms"), "{raw}: {w:?}");
            let p = s.machine_params().seq;
            assert!(p.reverse_deadtime_us >= crate::sequencer::MIN_REVERSE_DEADTIME_US);
            assert!(p.is_safe());
        }
        let mut kv = base();
        kv.push(("reverse_deadtime_ms", "50"));
        let (s, w) = load(&kv);
        assert!(w.is_empty(), "{w:?}");
        assert_eq!(s.unwrap().machine_params().seq.reverse_deadtime_us, 50_000);
        let mut kv = base();
        kv.push(("reverse_deadtime_ms", "120"));
        let s = load(&kv).0.unwrap();
        assert_eq!(s.machine_params().seq.reverse_deadtime_us, 120_000);
    }

    #[test]
    fn stop_index_from_float_and_int() {
        let mut kv = base();
        kv.push(("stop_offset", "4"));
        assert_eq!(load(&kv).0.unwrap().stop_index, 4);
        kv.push(("stop_offset", "3.0"));
        let s = load(&kv).0.unwrap();
        assert_eq!(s.stop_index, 3);
        assert_eq!(s.stop_offset(), 438.0);
    }

    #[test]
    fn missing_required_value() {
        let kv: Vec<_> = base()
            .into_iter()
            .filter(|(k, _)| *k != "max_angle")
            .collect();
        assert_eq!(load(&kv).0, Err(SettingsError::Missing("max_angle")));
        let mut kv = base();
        kv.push(("offset_2", "abc"));
        assert_eq!(load(&kv).0, Err(SettingsError::Invalid("offset_2")));
    }

    #[test]
    fn new_keys_and_backend() {
        let mut kv = base();
        kv.extend([
            ("backend", " MCU "),
            ("angle_invert", "yes"),
            ("dwell_s", "0.5"),
        ]);
        let s = load(&kv).0.unwrap();
        assert_eq!(s.backend, Backend::Mcu);
        assert!(s.angle_invert);
        assert_eq!(s.dwell_s, 0.5);
    }

    #[test]
    fn stop_offset_for_range() {
        let o = [68.0, 700.0, 438.0, 1138.0];
        assert_eq!(stop_offset_for(1, &o), Some(68.0));
        assert_eq!(stop_offset_for(4, &o), Some(1138.0));
        assert_eq!(stop_offset_for(0, &o), None);
        assert_eq!(stop_offset_for(5, &o), None);
    }

    #[test]
    fn machine_params_in_counts() {
        let s = load(&base()).0.unwrap();
        let m = s.machine_params();
        assert_eq!(m.seq.tolerance, 36); // 0.9° * 10 * 4
        assert_eq!(m.seq.home, 40);
        assert_eq!(m.seq.stall_min, 200);
        assert_eq!(m.seq.max_angle, 4800);
        assert_eq!(m.seq.dwell_us, 1_000_000);
        assert_eq!(m.seq.max_move_us, 30_000_000);
        assert_eq!(m.seq.reverse_deadtime_us, 50_000);
        assert_eq!(m.seq.min_plausible, -1200);
        assert_eq!(m.angle_counts(90.0), 3600);
        assert!((m.angle_deg(3620) - 90.5).abs() < 1e-12);
        assert!((m.length_mm(8000) - 100.0).abs() < 1e-12);
    }
}
