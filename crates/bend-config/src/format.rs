//! Number formatting exactly like Python, so values written by the Rust
//! version look the same as those written by the Python version.

/// Splits Rust's scientific representation (`"-6.8e1"`, `"1e-1"`) into
/// sign, significant digits (without the decimal point) and exponent.
fn sci_parts(s: &str) -> (bool, String, i32) {
    let (neg, s) = match s.strip_prefix('-') {
        Some(rest) => (true, rest),
        None => (false, s),
    };
    let (mantissa, exp) = s.split_once('e').unwrap_or((s, "0"));
    let digits: String = mantissa.chars().filter(char::is_ascii_digit).collect();
    (neg, digits, exp.parse().unwrap_or(0))
}

/// Digits `d1 d2 d3 …` with value `d1.d2d3… × 10^exp` in positional
/// notation; the fraction keeps all given digits (may end in zeros).
fn positional(digits: &str, exp: i32) -> String {
    if exp < 0 {
        let zeros = usize::try_from(-exp - 1).unwrap_or(0);
        return format!("0.{}{digits}", "0".repeat(zeros));
    }
    let int_len = usize::try_from(exp).unwrap_or(0) + 1;
    if digits.len() <= int_len {
        format!("{digits}{}", "0".repeat(int_len - digits.len()))
    } else {
        format!("{}.{}", &digits[..int_len], &digits[int_len..])
    }
}

/// Python exponent suffix: at least two digits and always a sign.
fn py_exp(exp: i32) -> String {
    let sign = if exp < 0 { '-' } else { '+' };
    format!("e{sign}{:02}", exp.unsigned_abs())
}

fn trim_fraction(s: &str) -> &str {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.')
    } else {
        s
    }
}

fn non_finite(v: f64) -> Option<String> {
    if v.is_nan() {
        Some("nan".into())
    } else if v.is_infinite() {
        Some(if v > 0.0 { "inf" } else { "-inf" }.into())
    } else {
        None
    }
}

/// Formats like Python's `f'{v:g}'` (6 significant digits, trailing zeros
/// removed, exponent form for exponents < -4 or ≥ 6).
///
/// This is how the Python GUI stored `set_angle`.
pub fn python_g(v: f64) -> String {
    if let Some(s) = non_finite(v) {
        return s;
    }
    let (neg, digits, exp) = sci_parts(&format!("{v:.5e}"));
    let sign = if neg { "-" } else { "" };
    if !(-4..6).contains(&exp) {
        let mantissa = positional(&digits, 0);
        format!("{sign}{}{}", trim_fraction(&mantissa), py_exp(exp))
    } else {
        format!("{sign}{}", trim_fraction(&positional(&digits, exp)))
    }
}

/// Formats like Python's `str(float)` / `repr(float)`: the shortest
/// representation that reads back to the same value, always with a decimal
/// point or exponent (`68.0`, `0.1`, `1e+16`, `1e-05`).
///
/// This is the format of the offsets in the original `Settings.INI`.
pub fn python_repr(v: f64) -> String {
    if let Some(s) = non_finite(v) {
        return s;
    }
    let (neg, digits, exp) = sci_parts(&format!("{v:e}"));
    let sign = if neg { "-" } else { "" };
    if !(-4..16).contains(&exp) {
        format!("{sign}{}{}", positional(&digits, 0), py_exp(exp))
    } else {
        let s = positional(&digits, exp);
        if s.contains('.') {
            format!("{sign}{s}")
        } else {
            format!("{sign}{s}.0")
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn g_like_python() {
        let cases: &[(f64, &str)] = &[
            (85.0, "85"),
            (55.9, "55.9"),
            (0.0, "0"),
            (-0.0, "-0"),
            (90.5, "90.5"),
            (0.1 + 0.2, "0.3"),
            (120.0, "120"),
            (123456.0, "123456"),
            (1234567.0, "1.23457e+06"),
            (999999.5, "1e+06"),
            (0.0001, "0.0001"),
            (0.00001, "1e-05"),
            (1.000004, "1"),
            (-12.25, "-12.25"),
            (1e100, "1e+100"),
            (f64::NAN, "nan"),
            (f64::NEG_INFINITY, "-inf"),
        ];
        for (v, want) in cases {
            assert_eq!(python_g(*v), *want, "{v}");
        }
    }

    #[test]
    fn repr_like_python() {
        let cases: &[(f64, &str)] = &[
            (68.0, "68.0"),
            (700.0, "700.0"),
            (1138.0, "1138.0"),
            (0.1, "0.1"),
            (0.1 + 0.2, "0.30000000000000004"),
            (-2.5, "-2.5"),
            (0.0, "0.0"),
            (-0.0, "-0.0"),
            (1e15, "1000000000000000.0"),
            (1e16, "1e+16"),
            (1.5e16, "1.5e+16"),
            (0.0001, "0.0001"),
            (0.00001, "1e-05"),
            (123.456, "123.456"),
            (f64::INFINITY, "inf"),
        ];
        for (v, want) in cases {
            assert_eq!(python_repr(*v), *want, "{v}");
        }
    }

    #[test]
    fn repr_round_trips() {
        for v in [68.0, 0.1, 1.0 / 3.0, 12345.678, 1e-7, 2.5e20, -0.001] {
            assert_eq!(python_repr(v).parse::<f64>().unwrap(), v);
        }
    }
}
