//! Keypad input: validation of numbers and the input state of the main page.
//!
//! [`KeypadModel`] holds everything the Python GUI kept in `str_angle`,
//! `str_offset`, `edit_angle` and `start_sett`, so the GUI only has to bind
//! its texts and buttons to the model.

use core::fmt;

/// Maximum number of characters accepted from the keypad.
pub const MAX_INPUT_LENGTH: usize = 6;
/// Number of consecutive `C` presses that open the settings page.
pub const SETTINGS_C_COUNT: u8 = 5;

/// Why a keypad text is not a usable number.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParseError {
    /// Nothing (or only white space) was entered.
    Empty,
    /// The text is not a decimal number.
    Invalid,
    /// `inf` / `nan` and similar.
    NotFinite,
    /// Negative values are not allowed.
    Negative,
    /// The angle is larger than `max_angle`.
    AboveMax,
}

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            ParseError::Empty => "empty input",
            ParseError::Invalid => "not a number",
            ParseError::NotFinite => "not a finite number",
            ParseError::Negative => "negative value",
            ParseError::AboveMax => "angle exceeds max_angle",
        })
    }
}

/// Parses keypad (or settings) text into a finite, non-negative number.
///
/// Leading and trailing white space is ignored, as in Python's `float()`.
pub fn parse_number(text: &str) -> Result<f64, ParseError> {
    let t = text.trim();
    if t.is_empty() {
        return Err(ParseError::Empty);
    }
    let v: f64 = t.parse().map_err(|_| ParseError::Invalid)?;
    if !v.is_finite() {
        return Err(ParseError::NotFinite);
    }
    if v < 0.0 {
        return Err(ParseError::Negative);
    }
    // -0.0 is accepted as 0 (as in Python), but normalised.
    Ok(if v == 0.0 { 0.0 } else { v })
}

/// Parses a target angle and checks it against the machine limit.
pub fn parse_angle(text: &str, max_angle: f64) -> Result<f64, ParseError> {
    let v = parse_number(text)?;
    if v > max_angle {
        return Err(ParseError::AboveMax);
    }
    Ok(v)
}

/// Offset that makes the display show `entered_position` at the current
/// encoder length (used when the operator types in the measured stop).
pub fn compute_stop_offset(entered_position: f64, current_length: f64) -> f64 {
    entered_position - current_length
}

/// A key of the keypad.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Key {
    /// `0`..=`9`
    Digit(u8),
    /// Decimal point.
    Point,
    /// Clear (`C`). Five in a row open the settings page.
    Clear,
    /// Confirm the input.
    Enter,
}

impl Key {
    /// Key for a character of the keypad (`0-9`, `.`, `C`), if any.
    pub fn from_char(c: char) -> Option<Key> {
        match c {
            '0'..='9' => Some(Key::Digit(c as u8 - b'0')),
            '.' => Some(Key::Point),
            'C' | 'c' => Some(Key::Clear),
            _ => None,
        }
    }
}

/// Up to [`MAX_INPUT_LENGTH`] characters typed on the keypad.
#[derive(Clone, Copy, PartialEq, Eq, Default)]
pub struct InputBuf {
    data: [u8; MAX_INPUT_LENGTH],
    len: usize,
}

impl InputBuf {
    /// Empty buffer.
    pub const fn new() -> Self {
        Self {
            data: [0; MAX_INPUT_LENGTH],
            len: 0,
        }
    }

    /// The text typed so far.
    pub fn as_str(&self) -> &str {
        core::str::from_utf8(&self.data[..self.len]).unwrap_or("")
    }

    /// True if nothing was typed.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Appends a digit or the decimal point. Keys that would make the
    /// number invalid (second decimal point, too many characters) are
    /// ignored; returns whether the key was taken.
    pub fn push(&mut self, key: Key) -> bool {
        let c = match key {
            Key::Digit(d) if d <= 9 => b'0' + d,
            Key::Point => b'.',
            _ => return false,
        };
        if c == b'.' && self.data[..self.len].contains(&b'.') {
            return false;
        }
        if self.len >= MAX_INPUT_LENGTH {
            return false;
        }
        self.data[self.len] = c;
        self.len += 1;
        true
    }

    /// Clears the buffer.
    pub fn clear(&mut self) {
        self.len = 0;
    }
}

impl fmt::Debug for InputBuf {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?}", self.as_str())
    }
}

/// Which field the keypad edits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EditTarget {
    /// The target angle ("Soll").
    Angle,
    /// The stop position ("Anschlag"): the operator types the measured
    /// position, which becomes a new offset.
    StopPosition,
}

/// What the GUI has to do after a key press.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum KeypadAction {
    /// Only the input text changed (see [`KeypadModel::input`]).
    Edited,
    /// The input was cleared.
    Cleared,
    /// A new, valid target angle in degrees was entered.
    SetAngle(f64),
    /// The entered angle was invalid: show `Error`.
    AngleError(ParseError),
    /// A stop position in mm was entered; the new stop offset is
    /// [`compute_stop_offset`]`(position, current_length)`.
    SetStopPosition(f64),
    /// The entered stop position was invalid and is ignored.
    StopPositionError(ParseError),
    /// Five `C` in a row: open the settings page.
    OpenSettings,
    /// The key was ignored.
    Ignored,
}

/// Input state of the main page.
#[derive(Debug, Clone, PartialEq)]
pub struct KeypadModel {
    target: EditTarget,
    input: InputBuf,
    clear_count: u8,
    enter_enabled: bool,
    max_angle: f64,
}

impl KeypadModel {
    /// New model editing the angle, as after start-up.
    pub fn new(max_angle: f64) -> Self {
        Self {
            target: EditTarget::Angle,
            input: InputBuf::new(),
            clear_count: 0,
            enter_enabled: false,
            max_angle,
        }
    }

    /// Field the keypad currently edits.
    pub fn target(&self) -> EditTarget {
        self.target
    }

    /// Switches the edited field. The typed text is kept, as in Python.
    pub fn set_target(&mut self, target: EditTarget) {
        self.target = target;
    }

    /// The text typed so far.
    pub fn input(&self) -> &str {
        self.input.as_str()
    }

    /// Whether the Enter button is enabled.
    pub fn enter_enabled(&self) -> bool {
        self.enter_enabled
    }

    /// Handles one key press.
    pub fn press(&mut self, key: Key) -> KeypadAction {
        match key {
            Key::Clear => {
                self.clear_count = self.clear_count.saturating_add(1);
                self.input.clear();
                self.enter_enabled = false;
                if self.clear_count >= SETTINGS_C_COUNT {
                    self.clear_count = 0;
                    return KeypadAction::OpenSettings;
                }
                KeypadAction::Cleared
            }
            Key::Enter => {
                // Like Python: Enter does not reset the `C` counter.
                self.enter_enabled = false;
                let text = self.input;
                self.input.clear();
                match self.target {
                    EditTarget::Angle => match parse_angle(text.as_str(), self.max_angle) {
                        Ok(v) => KeypadAction::SetAngle(v),
                        Err(e) => KeypadAction::AngleError(e),
                    },
                    EditTarget::StopPosition => match parse_number(text.as_str()) {
                        Ok(v) => KeypadAction::SetStopPosition(v),
                        Err(e) => KeypadAction::StopPositionError(e),
                    },
                }
            }
            Key::Digit(_) | Key::Point => {
                self.clear_count = 0;
                if self.input.push(key) {
                    self.enter_enabled = true;
                    KeypadAction::Edited
                } else {
                    // Python enables Enter after any digit key, even an
                    // ignored one.
                    self.enter_enabled = true;
                    KeypadAction::Ignored
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn typed(s: &str) -> InputBuf {
        let mut b = InputBuf::new();
        for c in s.chars() {
            b.push(Key::from_char(c).unwrap());
        }
        b
    }

    #[test]
    fn append_digits() {
        assert_eq!(typed("12.5").as_str(), "12.5");
    }

    #[test]
    fn second_decimal_point_ignored() {
        assert_eq!(typed("1.2.").as_str(), "1.2");
    }

    #[test]
    fn max_length() {
        assert_eq!(typed("1234567").as_str(), "123456");
    }

    #[test]
    fn invalid_keys_rejected() {
        for c in ['a', '-', '+', 'e', ' '] {
            assert_eq!(Key::from_char(c), None, "{c}");
        }
        let mut b = InputBuf::new();
        assert!(!b.push(Key::Digit(10)));
        assert!(!b.push(Key::Enter));
    }

    #[test]
    fn parse_angle_ok() {
        assert_eq!(parse_angle("90", 120.0), Ok(90.0));
        assert_eq!(parse_angle(" 55.9 ", 120.0), Ok(55.9));
        assert_eq!(parse_angle("120", 120.0), Ok(120.0));
        assert_eq!(parse_angle("5.", 120.0), Ok(5.0));
        assert_eq!(parse_angle(".5", 120.0), Ok(0.5));
    }

    #[test]
    fn parse_angle_rejects_bad_input() {
        for t in [
            "", "   ", ".", "abc", "-5", "nan", "inf", "121", "1e9", "40+40",
        ] {
            assert!(parse_angle(t, 120.0).is_err(), "{t:?}");
        }
        assert_eq!(parse_angle("", 120.0), Err(ParseError::Empty));
        assert_eq!(parse_angle("-5", 120.0), Err(ParseError::Negative));
        assert_eq!(parse_angle("inf", 120.0), Err(ParseError::NotFinite));
        assert_eq!(parse_angle("121", 120.0), Err(ParseError::AboveMax));
    }

    #[test]
    fn compute_stop_offset_works() {
        assert!((compute_stop_offset(500.0, 120.5) - 379.5).abs() < 1e-12);
    }

    fn press_all(m: &mut KeypadModel, s: &str) -> KeypadAction {
        let mut last = KeypadAction::Ignored;
        for c in s.chars() {
            let k = match c {
                '\n' => Key::Enter,
                c => Key::from_char(c).unwrap(),
            };
            last = m.press(k);
        }
        last
    }

    #[test]
    fn enter_new_angle() {
        let mut m = KeypadModel::new(120.0);
        assert_eq!(press_all(&mut m, "90"), KeypadAction::Edited);
        assert!(m.enter_enabled());
        assert_eq!(m.input(), "90");
        assert_eq!(m.press(Key::Enter), KeypadAction::SetAngle(90.0));
        assert_eq!(m.input(), "");
        assert!(!m.enter_enabled());
    }

    #[test]
    fn enter_with_empty_input_is_an_error_not_a_crash() {
        let mut m = KeypadModel::new(120.0);
        assert_eq!(
            m.press(Key::Enter),
            KeypadAction::AngleError(ParseError::Empty)
        );
    }

    #[test]
    fn angle_above_max_rejected() {
        let mut m = KeypadModel::new(120.0);
        assert_eq!(
            press_all(&mut m, "150\n"),
            KeypadAction::AngleError(ParseError::AboveMax)
        );
    }

    #[test]
    fn clear_key() {
        let mut m = KeypadModel::new(120.0);
        press_all(&mut m, "12");
        assert_eq!(m.press(Key::Clear), KeypadAction::Cleared);
        assert_eq!(m.input(), "");
        assert!(!m.enter_enabled());
    }

    #[test]
    fn five_c_open_settings() {
        let mut m = KeypadModel::new(120.0);
        for _ in 0..4 {
            assert_eq!(m.press(Key::Clear), KeypadAction::Cleared);
        }
        assert_eq!(m.press(Key::Clear), KeypadAction::OpenSettings);
        // counter starts over
        assert_eq!(m.press(Key::Clear), KeypadAction::Cleared);
    }

    #[test]
    fn digit_resets_c_counter() {
        let mut m = KeypadModel::new(120.0);
        press_all(&mut m, "CCCC1C");
        assert_eq!(m.press(Key::Clear), KeypadAction::Cleared);
    }

    #[test]
    fn manual_stop_position() {
        let mut m = KeypadModel::new(120.0);
        m.set_target(EditTarget::StopPosition);
        assert_eq!(
            press_all(&mut m, "500\n"),
            KeypadAction::SetStopPosition(500.0)
        );
        assert_eq!(
            press_all(&mut m, "\n"),
            KeypadAction::StopPositionError(ParseError::Empty)
        );
    }
}
