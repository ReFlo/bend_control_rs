//! Encoder scaling and display formatting.
//!
//! The configuration keeps the *x1* divisors of the Python version
//! (`angle_divisor = 10` counts per degree, `length_divisor = 20` counts per
//! millimetre): `pigpio_encoder` counted one step per full quadrature cycle.
//! Every backend of the Rust version decodes all four edges of a cycle (x4),
//! so the internal counts per unit are `divisor * EDGES_PER_CYCLE`. The
//! existing calibration therefore stays valid while the resolution rises
//! four-fold.

use core::fmt::{self, Write as _};

/// Encoder counts per degree in the Python version (x1 decoding).
pub const DEFAULT_ANGLE_DIVISOR: f64 = 10.0;
/// Encoder counts per millimetre in the Python version (x1 decoding).
pub const DEFAULT_LENGTH_DIVISOR: f64 = 20.0;
/// Quadrature edges per x1 count: all backends decode x4.
pub const EDGES_PER_CYCLE: f64 = 4.0;
/// Length changes below this many millimetres are not redrawn.
pub const LENGTH_DISPLAY_THRESHOLD: f64 = 0.1;

/// Error for a divisor that cannot be used for scaling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ZeroDivisor;

impl fmt::Display for ZeroDivisor {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("divisor must be a finite, non-zero number")
    }
}

/// Converts x4 encoder counts to engineering units.
///
/// `divisor_x1` is the value from `Settings.INI` (counts per unit with x1
/// decoding, as in the Python version).
pub fn counts_to_units(counts: i64, divisor_x1: f64) -> Result<f64, ZeroDivisor> {
    if divisor_x1 == 0.0 || !divisor_x1.is_finite() {
        return Err(ZeroDivisor);
    }
    Ok(counts as f64 / (divisor_x1 * EDGES_PER_CYCLE))
}

/// Converts engineering units to x4 encoder counts, rounded to the nearest
/// count (half away from zero).
pub fn units_to_counts(value: f64, divisor_x1: f64) -> Result<i64, ZeroDivisor> {
    if divisor_x1 == 0.0 || !divisor_x1.is_finite() {
        return Err(ZeroDivisor);
    }
    Ok(round_half_away(value * divisor_x1 * EDGES_PER_CYCLE))
}

/// `f64::round` is not available in `core`; this is the same rounding
/// (half away from zero) for the value range that matters here.
pub(crate) fn round_half_away(x: f64) -> i64 {
    if !x.is_finite() {
        return if x.is_nan() {
            0
        } else if x > 0.0 {
            i64::MAX
        } else {
            i64::MIN
        };
    }
    if x >= 0.0 {
        (x + 0.5) as i64
    } else {
        (x - 0.5) as i64
    }
}

/// True if the length moved far enough to be worth redrawing.
///
/// The small epsilon keeps e.g. 10.0 -> 10.1 (0.0999999... in floating
/// point) from being treated as "no change".
pub fn length_changed(old: f64, new: f64) -> bool {
    let d = new - old;
    let d = if d < 0.0 { -d } else { d };
    d >= LENGTH_DISPLAY_THRESHOLD - 1e-9
}

/// Angle text for the "Ist" field: one decimal and a degree sign; negative
/// values are shown as `0.0°`.
#[derive(Debug, Clone, Copy)]
pub struct AngleText(pub f64);

impl fmt::Display for AngleText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let a = if self.0 > 0.0 { self.0 } else { 0.0 };
        write!(f, "{a:.1}°")
    }
}

/// Stop position text: encoder length plus the selected stop offset, one
/// decimal.
#[derive(Debug, Clone, Copy)]
pub struct LengthText {
    /// Length from the encoder in mm.
    pub length: f64,
    /// Offset of the selected stop in mm.
    pub stop_offset: f64,
}

impl fmt::Display for LengthText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:.1}", self.length + self.stop_offset)
    }
}

/// Target angle text as the Python GUI showed it (`f'{value:g}°'`): no
/// trailing zeros, e.g. `90°`, `55.9°`.
#[derive(Debug, Clone, Copy)]
pub struct SetAngleText(pub f64);

impl fmt::Display for SetAngleText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write_g(f, self.0)?;
        f.write_str("°")
    }
}

/// Writes a number like Python's `format(x, 'g')` for the values the keypad
/// can produce (at most 6 characters, non-negative): up to six significant
/// digits, trailing zeros removed.
pub fn write_g(f: &mut impl fmt::Write, value: f64) -> fmt::Result {
    if value == 0.0 {
        return f.write_str("0");
    }
    // Six significant digits: the number of decimals depends on magnitude.
    let abs = if value < 0.0 { -value } else { value };
    let mut int_digits = 1usize;
    let mut p = 10.0;
    while abs >= p && int_digits < 16 {
        p *= 10.0;
        int_digits += 1;
    }
    let decimals = 6usize.saturating_sub(int_digits);
    let mut buf = Buf::<32>::new();
    let _ = write!(buf, "{value:.decimals$}");
    let mut s = buf.as_str();
    if s.contains('.') {
        s = s.trim_end_matches('0').trim_end_matches('.');
    }
    f.write_str(s)
}

/// Tiny fixed-size string buffer for formatting without `alloc`.
pub(crate) struct Buf<const N: usize> {
    data: [u8; N],
    len: usize,
}

impl<const N: usize> Buf<N> {
    pub(crate) const fn new() -> Self {
        Self {
            data: [0; N],
            len: 0,
        }
    }
    pub(crate) fn as_str(&self) -> &str {
        // Only whole `&str`s are ever written, so this cannot fail.
        core::str::from_utf8(&self.data[..self.len]).unwrap_or("")
    }
}

impl<const N: usize> fmt::Write for Buf<N> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let b = s.as_bytes();
        if self.len + b.len() > N {
            return Err(fmt::Error);
        }
        self.data[self.len..self.len + b.len()].copy_from_slice(b);
        self.len += b.len();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    extern crate std;
    use std::string::ToString;

    #[test]
    fn counts_to_angle_x4() {
        // Python: counts_to_angle(905) == 90.5 with x1 counts; x4 = 3620.
        assert!((counts_to_units(3620, 10.0).unwrap() - 90.5).abs() < 1e-12);
        assert!((counts_to_units(-120, 10.0).unwrap() + 3.0).abs() < 1e-12);
    }

    #[test]
    fn counts_to_length_x4() {
        assert!((counts_to_units(8000, 20.0).unwrap() - 100.0).abs() < 1e-12);
        assert!((counts_to_units(8000, 100.0).unwrap() - 20.0).abs() < 1e-12);
    }

    #[test]
    fn zero_divisor_is_an_error() {
        assert_eq!(counts_to_units(1, 0.0), Err(ZeroDivisor));
        assert_eq!(units_to_counts(1.0, 0.0), Err(ZeroDivisor));
        assert_eq!(counts_to_units(1, f64::NAN), Err(ZeroDivisor));
    }

    #[test]
    fn units_to_counts_rounds() {
        assert_eq!(units_to_counts(90.0, 10.0).unwrap(), 3600);
        assert_eq!(units_to_counts(0.9, 10.0).unwrap(), 36);
        assert_eq!(units_to_counts(-0.01, 10.0).unwrap(), 0);
        assert_eq!(units_to_counts(-0.02, 10.0).unwrap(), -1);
    }

    #[test]
    fn length_changed_threshold() {
        assert!(!length_changed(10.0, 10.05));
        assert!(length_changed(10.0, 10.1));
        assert!(length_changed(10.0, 9.8));
    }

    #[test]
    fn format_angle_clamps_negative() {
        assert_eq!(AngleText(-2.3).to_string(), "0.0°");
        assert_eq!(AngleText(45.26).to_string(), "45.3°");
    }

    #[test]
    fn format_length_adds_offset() {
        let t = LengthText {
            length: 12.34,
            stop_offset: 68.0,
        };
        assert_eq!(t.to_string(), "80.3");
    }

    #[test]
    fn set_angle_text_like_python_g() {
        assert_eq!(SetAngleText(90.0).to_string(), "90°");
        assert_eq!(SetAngleText(55.9).to_string(), "55.9°");
        assert_eq!(SetAngleText(0.0).to_string(), "0°");
        assert_eq!(SetAngleText(120.0).to_string(), "120°");
        assert_eq!(SetAngleText(12.345).to_string(), "12.345°");
    }
}
