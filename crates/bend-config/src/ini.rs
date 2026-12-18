//! Minimal INI document with the reading and writing rules of Python's
//! `configparser.ConfigParser` in its default configuration.
//!
//! Reading (`ConfigParser.read`):
//!
//! * Lines whose first non-blank character is `#` or `;` are comments and
//!   are dropped (there are no inline comments).
//! * `[name]` starts a section; `[DEFAULT]` is the default section.
//! * `key = value` or `key: value`, split at the first `=` or `:`; key and
//!   value are stripped, keys are lower-cased (`optionxform = str.lower`).
//! * Lines indented deeper than the key line continue the value (joined
//!   with `\n`); blank lines inside a value are kept, trailing ones are
//!   removed.
//! * A key line before any section header, an empty key or a line without
//!   delimiter is a syntax error.
//!
//! Deviation: configparser rejects duplicate keys / sections (`strict`);
//! here the last value wins and a warning is reported, so a hand-edited
//! file does not stop the machine.
//!
//! Writing (`ConfigParser.write`): `[DEFAULT]` first (only if it has keys),
//! then every other section, each as `[name]`, one `key = value` line per
//! key (continuation lines prefixed with a tab) and a blank line. Interpolation
//! (`%(name)s`) is not evaluated; values are stored raw.

use std::fmt;

/// Name of the default section.
pub const DEFAULT_SECTION: &str = "DEFAULT";

/// Line terminator used when writing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Newline {
    /// `\n` (Linux; used for newly created files).
    Lf,
    /// `\r\n` (files written by Python on Windows).
    CrLf,
}

impl Newline {
    /// The terminator as string.
    pub fn as_str(self) -> &'static str {
        match self {
            Newline::Lf => "\n",
            Newline::CrLf => "\r\n",
        }
    }
}

/// One section with its keys in file order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Section {
    pub name: String,
    pub entries: Vec<(String, String)>,
}

impl Section {
    fn new(name: &str) -> Section {
        Section {
            name: name.to_owned(),
            entries: Vec::new(),
        }
    }

    pub fn get(&self, key: &str) -> Option<&str> {
        self.entries
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    /// Sets a value; keeps the position of an existing key. Returns
    /// whether the stored value changed.
    pub fn set(&mut self, key: &str, value: &str) -> bool {
        match self.entries.iter_mut().find(|(k, _)| k == key) {
            Some((_, v)) if v == value => false,
            Some((_, v)) => {
                value.clone_into(v);
                true
            }
            None => {
                self.entries.push((key.to_owned(), value.to_owned()));
                true
            }
        }
    }
}

/// Parsed INI document. `sections[0]` is always `[DEFAULT]`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) struct Document {
    pub sections: Vec<Section>,
    pub newline: Newline,
}

/// Syntax error while reading the file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SyntaxError {
    /// 1-based line number.
    pub line: usize,
    /// What is wrong.
    pub kind: SyntaxErrorKind,
}

/// Kind of [`SyntaxError`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SyntaxErrorKind {
    /// A key line before the first `[section]` header.
    MissingSectionHeader,
    /// A line that is neither section header, comment nor `key = value`.
    NoDelimiter,
    /// `= value` without key.
    EmptyKey,
}

impl fmt::Display for SyntaxError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let what = match self.kind {
            SyntaxErrorKind::MissingSectionHeader => "Eintrag vor dem ersten [Abschnitt]",
            SyntaxErrorKind::NoDelimiter => "Zeile ohne '=' oder ':'",
            SyntaxErrorKind::EmptyKey => "Eintrag ohne Namen",
        };
        write!(f, "Zeile {}: {what}", self.line)
    }
}

/// Non-fatal finding while parsing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum ParseNote {
    DuplicateKey {
        section: String,
        key: String,
        line: usize,
    },
    DuplicateSection {
        section: String,
        line: usize,
    },
}

/// Lower-cases a key like `str.lower`.
pub(crate) fn normalize_key(key: &str) -> String {
    key.trim().to_lowercase()
}

impl Document {
    /// Empty document with only the (empty) default section.
    pub fn new(newline: Newline) -> Document {
        Document {
            sections: vec![Section::new(DEFAULT_SECTION)],
            newline,
        }
    }

    pub fn default_section(&self) -> &Section {
        &self.sections[0]
    }

    pub fn default_section_mut(&mut self) -> &mut Section {
        &mut self.sections[0]
    }

    pub fn section(&self, name: &str) -> Option<&Section> {
        self.sections.iter().find(|s| s.name == name)
    }

    /// Parses `text` (a leading UTF-8 BOM is ignored).
    pub fn parse(text: &str) -> Result<(Document, Vec<ParseNote>), SyntaxError> {
        let text = text.strip_prefix('\u{feff}').unwrap_or(text);
        let newline = if text.contains("\r\n") {
            Newline::CrLf
        } else {
            Newline::Lf
        };
        let mut doc = Document::new(newline);
        let mut notes = Vec::new();

        // Index of the current section, the current key within it and the
        // pending value lines of that key.
        let mut cur_section: Option<usize> = None;
        let mut cur_key: Option<String> = None;
        let mut value_lines: Vec<String> = Vec::new();
        let mut indent_level = 0usize;
        let mut seen_sections: Vec<String> = Vec::new();
        let mut seen_keys: Vec<String> = Vec::new();

        fn flush(
            doc: &mut Document,
            section: Option<usize>,
            key: &mut Option<String>,
            lines: &mut Vec<String>,
        ) {
            if let (Some(s), Some(k)) = (section, key.take()) {
                let joined = lines.join("\n");
                doc.sections[s].set(&k, joined.trim_end());
            }
            lines.clear();
        }

        for (idx, raw) in text.split('\n').enumerate() {
            let lineno = idx + 1;
            let line = raw.strip_suffix('\r').unwrap_or(raw);
            let stripped = line.trim();
            if stripped.starts_with('#') || stripped.starts_with(';') {
                continue;
            }
            if stripped.is_empty() {
                if cur_key.is_some() {
                    value_lines.push(String::new());
                }
                continue;
            }
            let cur_indent = line.len() - line.trim_start().len();
            if cur_key.is_some() && cur_indent > indent_level {
                value_lines.push(stripped.to_owned());
                continue;
            }
            indent_level = cur_indent;

            if let Some(name) = section_header(stripped) {
                flush(&mut doc, cur_section, &mut cur_key, &mut value_lines);
                let pos = match doc.sections.iter().position(|s| s.name == name) {
                    Some(pos) => {
                        if seen_sections.iter().any(|s| s == name) {
                            notes.push(ParseNote::DuplicateSection {
                                section: name.to_owned(),
                                line: lineno,
                            });
                        }
                        pos
                    }
                    None => {
                        doc.sections.push(Section::new(name));
                        doc.sections.len() - 1
                    }
                };
                seen_sections.push(name.to_owned());
                seen_keys.clear();
                cur_section = Some(pos);
                continue;
            }

            let Some(section) = cur_section else {
                return Err(SyntaxError {
                    line: lineno,
                    kind: SyntaxErrorKind::MissingSectionHeader,
                });
            };
            let Some(delim) = stripped.find(['=', ':']) else {
                return Err(SyntaxError {
                    line: lineno,
                    kind: SyntaxErrorKind::NoDelimiter,
                });
            };
            let key = normalize_key(&stripped[..delim]);
            if key.is_empty() {
                return Err(SyntaxError {
                    line: lineno,
                    kind: SyntaxErrorKind::EmptyKey,
                });
            }
            flush(&mut doc, cur_section, &mut cur_key, &mut value_lines);
            if seen_keys.contains(&key) {
                notes.push(ParseNote::DuplicateKey {
                    section: doc.sections[section].name.clone(),
                    key: key.clone(),
                    line: lineno,
                });
            } else {
                seen_keys.push(key.clone());
            }
            value_lines.push(stripped[delim + 1..].trim().to_owned());
            cur_key = Some(key);
        }
        flush(&mut doc, cur_section, &mut cur_key, &mut value_lines);
        Ok((doc, notes))
    }

    /// Serialises like `ConfigParser.write`.
    pub fn write(&self) -> String {
        let nl = self.newline.as_str();
        let continuation = format!("{nl}\t");
        let mut out = String::new();
        for (i, section) in self.sections.iter().enumerate() {
            if i == 0 && section.entries.is_empty() {
                continue;
            }
            out.push('[');
            out.push_str(&section.name);
            out.push(']');
            out.push_str(nl);
            for (key, value) in &section.entries {
                out.push_str(key);
                out.push_str(" = ");
                out.push_str(&value.replace('\n', &continuation));
                out.push_str(nl);
            }
            out.push_str(nl);
        }
        out
    }
}

/// `[name]` → `name` (configparser: `\[(?P<header>.+)\]` matched at the
/// start, i.e. up to the last `]`).
fn section_header(stripped: &str) -> Option<&str> {
    let rest = stripped.strip_prefix('[')?;
    let end = rest.rfind(']')?;
    let name = &rest[..end];
    if name.is_empty() { None } else { Some(name) }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(text: &str) -> Document {
        Document::parse(text).unwrap().0
    }

    #[test]
    fn keys_lowercased_and_stripped() {
        let d = parse("[DEFAULT]\n  Set_Angle   =  85  \nMAX_ANGLE:120\n");
        assert_eq!(d.default_section().get("set_angle"), Some("85"));
        assert_eq!(d.default_section().get("max_angle"), Some("120"));
        assert_eq!(d.write(), "[DEFAULT]\nset_angle = 85\nmax_angle = 120\n\n");
    }

    #[test]
    fn comments_dropped_values_kept() {
        let d = parse("# head\n[DEFAULT]\n; c\na = 1 # not a comment\n  # indented comment\nb =\n");
        assert_eq!(d.default_section().get("a"), Some("1 # not a comment"));
        assert_eq!(d.default_section().get("b"), Some(""));
        assert_eq!(d.write(), "[DEFAULT]\na = 1 # not a comment\nb = \n\n");
    }

    #[test]
    fn first_delimiter_splits() {
        let d = parse("[DEFAULT]\nport = /dev/tty:1=2\nx: a=b\n");
        assert_eq!(d.default_section().get("port"), Some("/dev/tty:1=2"));
        assert_eq!(d.default_section().get("x"), Some("a=b"));
    }

    #[test]
    fn continuation_lines() {
        let text = "[DEFAULT]\na = one\n  two\n\n  three\n\nb = 2\n";
        let d = parse(text);
        assert_eq!(d.default_section().get("a"), Some("one\ntwo\n\nthree"));
        assert_eq!(d.default_section().get("b"), Some("2"));
        assert_eq!(
            d.write(),
            "[DEFAULT]\na = one\n\ttwo\n\t\n\tthree\nb = 2\n\n"
        );
        // and what we write reads back the same
        assert_eq!(parse(&d.write()), d);
    }

    #[test]
    fn other_sections_kept_default_first() {
        let text = "[extra]\nk = v\n[DEFAULT]\na = 1\n[empty]\n";
        let d = parse(text);
        assert_eq!(d.section("extra").unwrap().get("k"), Some("v"));
        assert_eq!(
            d.write(),
            "[DEFAULT]\na = 1\n\n[extra]\nk = v\n\n[empty]\n\n"
        );
    }

    #[test]
    fn empty_default_not_written() {
        let d = parse("[s]\nk = v\n");
        assert_eq!(d.write(), "[s]\nk = v\n\n");
        assert_eq!(Document::new(Newline::Lf).write(), "");
    }

    #[test]
    fn crlf_detected_and_kept() {
        let d = parse("[DEFAULT]\r\na = 1\r\n\r\n");
        assert_eq!(d.newline, Newline::CrLf);
        assert_eq!(d.default_section().get("a"), Some("1"));
        assert_eq!(d.write(), "[DEFAULT]\r\na = 1\r\n\r\n");
    }

    #[test]
    fn bom_ignored() {
        let d = parse("\u{feff}[DEFAULT]\na = 1\n");
        assert_eq!(d.default_section().get("a"), Some("1"));
    }

    #[test]
    fn duplicates_last_wins_with_note() {
        let (d, notes) =
            Document::parse("[DEFAULT]\na = 1\nb = 2\nA = 3\n[DEFAULT]\nb = 4\n").unwrap();
        assert_eq!(d.default_section().get("a"), Some("3"));
        assert_eq!(d.default_section().get("b"), Some("4"));
        // order of first appearance is kept
        assert_eq!(d.write(), "[DEFAULT]\na = 3\nb = 4\n\n");
        assert_eq!(
            notes,
            vec![
                ParseNote::DuplicateKey {
                    section: "DEFAULT".into(),
                    key: "a".into(),
                    line: 4
                },
                ParseNote::DuplicateSection {
                    section: "DEFAULT".into(),
                    line: 5
                },
            ]
        );
    }

    #[test]
    fn syntax_errors() {
        let kind = |t: &str| Document::parse(t).unwrap_err();
        assert_eq!(
            kind("a = 1\n"),
            SyntaxError {
                line: 1,
                kind: SyntaxErrorKind::MissingSectionHeader
            }
        );
        assert_eq!(
            kind("[DEFAULT]\n\njunk\n"),
            SyntaxError {
                line: 3,
                kind: SyntaxErrorKind::NoDelimiter
            }
        );
        assert_eq!(kind("[DEFAULT]\n = 1\n").kind, SyntaxErrorKind::EmptyKey);
        assert_eq!(kind("[]\n").kind, SyntaxErrorKind::MissingSectionHeader);
        assert_eq!(kind("[DEFAULT]\n[]\n").kind, SyntaxErrorKind::NoDelimiter);
    }

    #[test]
    fn section_set_reports_change() {
        let mut s = Section::new("DEFAULT");
        assert!(s.set("a", "1"));
        assert!(!s.set("a", "1"));
        assert!(s.set("a", "2"));
        assert!(s.set("b", "1"));
        assert_eq!(s.entries.len(), 2);
    }
}
