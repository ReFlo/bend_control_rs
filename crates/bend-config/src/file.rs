//! [`ConfigFile`]: loading, changing and atomically saving `Settings.INI`.

use std::fmt;
use std::fs::{self, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};

use bend_core::Settings;
use bend_core::settings::{STOP_COUNT, SettingsError};

use crate::format::{python_g, python_repr};
use crate::ini::{Document, Newline, ParseNote, SyntaxError, normalize_key};

/// Contents written when `Settings.INI` does not exist.
///
/// These are the values of the `Settings.INI` shipped with the Python
/// version (target angle reset to 0, first stop selected) plus the encoder
/// divisors with their built-in defaults, so they can be calibrated without
/// looking up key names. The offsets are machine specific: check them at
/// commissioning.
pub const DEFAULT_ENTRIES: &[(&str, &str)] = &[
    ("set_angle", "0"),
    ("stop_offset", "1"),
    ("offset_0", "68.0"),
    ("offset_1", "700.0"),
    ("offset_2", "438.0"),
    ("offset_3", "1138.0"),
    ("max_angle", "120"),
    ("angle_divisor", "10"),
    ("length_divisor", "20"),
];

/// Fatal problem while loading `Settings.INI`.
#[derive(Debug)]
pub enum Error {
    /// The file exists but cannot be read.
    Io {
        /// File path.
        path: PathBuf,
        /// Cause.
        source: io::Error,
    },
    /// The file is not valid UTF-8.
    NotUtf8 {
        /// File path.
        path: PathBuf,
    },
    /// The file is no valid INI file (configparser would refuse it too).
    Syntax {
        /// File path.
        path: PathBuf,
        /// Where and what.
        error: SyntaxError,
    },
    /// A required setting (`offset_0..3`, `max_angle`) is missing or
    /// invalid; there is no safe default for these.
    Settings {
        /// File path.
        path: PathBuf,
        /// Which setting.
        error: SettingsError,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Io { path, source } => {
                write!(f, "{} kann nicht gelesen werden: {source}", path.display())
            }
            Error::NotUtf8 { path } => {
                write!(f, "{} ist keine gültige UTF-8-Textdatei", path.display())
            }
            Error::Syntax { path, error } => {
                write!(f, "{} ist fehlerhaft: {error}", path.display())
            }
            Error::Settings { path, error } => {
                let (key, what) = match error {
                    SettingsError::Missing(k) => (k, "fehlt"),
                    SettingsError::Invalid(k) => (k, "ist ungültig"),
                };
                write!(f, "{}: Pflichtwert '{key}' {what}", path.display())
            }
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Error::Io { source, .. } => Some(source),
            _ => None,
        }
    }
}

/// Non-fatal finding while loading; the application keeps running.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Warning {
    /// An optional value is invalid; its safe default is used instead.
    InvalidValue {
        /// Key in the file.
        key: &'static str,
        /// The raw value found.
        value: String,
    },
    /// A key occurs twice in a section; the last value is used.
    DuplicateKey {
        /// Section name.
        section: String,
        /// Key (lower case).
        key: String,
        /// 1-based line of the repetition.
        line: usize,
    },
    /// A section header occurs twice; the sections are merged.
    DuplicateSection {
        /// Section name.
        section: String,
        /// 1-based line of the repetition.
        line: usize,
    },
    /// The file did not exist and was created with [`DEFAULT_ENTRIES`].
    CreatedDefaults {
        /// File path.
        path: PathBuf,
    },
    /// The file did not exist and could not be created; the defaults are
    /// used in memory only.
    CreateFailed {
        /// File path.
        path: PathBuf,
        /// Cause.
        error: String,
    },
}

impl fmt::Display for Warning {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Warning::InvalidValue { key, value } => write!(
                f,
                "Ungültiger Wert für '{key}' ('{value}'), Standardwert wird verwendet"
            ),
            Warning::DuplicateKey { section, key, line } => write!(
                f,
                "'{key}' in [{section}] doppelt (Zeile {line}), letzter Wert gilt"
            ),
            Warning::DuplicateSection { section, line } => {
                write!(f, "Abschnitt [{section}] doppelt (Zeile {line})")
            }
            Warning::CreatedDefaults { path } => write!(
                f,
                "{} fehlte und wurde mit Standardwerten angelegt",
                path.display()
            ),
            Warning::CreateFailed { path, error } => write!(
                f,
                "{} fehlt und konnte nicht angelegt werden ({error}), Standardwerte gelten",
                path.display()
            ),
        }
    }
}

/// A change to the file, with the value formatting of the Python version.
#[derive(Debug, Clone, PartialEq)]
pub enum Update {
    /// `set_angle`, written like Python `f'{v:g}'` (as `gui.py` did).
    /// Must be finite and ≥ 0.
    SetAngle(f64),
    /// `stop_offset`: the selected stop button 1..=4, written as integer
    /// (Python `str(int)`).
    StopIndex(u8),
    /// `offset_<index>` (index 0..=3) in mm, written like Python
    /// `str(float)` (`68.0`), the format of the original file.
    Offset {
        /// Stop index 0..=3.
        index: usize,
        /// Offset in mm, finite.
        mm: f64,
    },
    /// Any numeric key, written like Python `str(float)`.
    Number {
        /// Key (case-insensitive).
        key: String,
        /// Finite value.
        value: f64,
    },
    /// Any key with a raw single-line value (surrounding blanks are
    /// removed, as configparser would on reading).
    Text {
        /// Key (case-insensitive).
        key: String,
        /// Value without line breaks and without `%` (the Python version's
        /// interpolation would choke on it).
        value: String,
    },
}

/// An [`Update`] that cannot be stored.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum UpdateError {
    /// The key cannot be written as INI key.
    InvalidKey(String),
    /// The value is out of range or cannot be written.
    InvalidValue {
        /// Key.
        key: String,
        /// Offending value.
        value: String,
    },
}

impl fmt::Display for UpdateError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            UpdateError::InvalidKey(k) => write!(f, "Ungültiger Einstellungsname '{k}'"),
            UpdateError::InvalidValue { key, value } => {
                write!(f, "Ungültiger Wert '{value}' für '{key}'")
            }
        }
    }
}

impl std::error::Error for UpdateError {}

/// Result of [`ConfigFile::load`].
#[derive(Debug, Clone)]
pub struct Loaded {
    /// The file contents, for later changes and saving.
    pub file: ConfigFile,
    /// Interpreted settings (invalid optional values replaced by defaults).
    pub settings: Settings,
    /// Everything that was not as expected; show to the operator.
    pub warnings: Vec<Warning>,
}

/// Stage of [`ConfigFile::save`], for fault injection in tests.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum SaveStage {
    /// Data written to the temporary file (not yet synced).
    Written,
    /// Temporary file synced and closed, not yet renamed.
    Synced,
}

/// `Settings.INI` in memory: all sections and keys in file order, including
/// keys this program does not know. Comments are dropped like configparser
/// does.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConfigFile {
    path: PathBuf,
    doc: Document,
}

impl ConfigFile {
    /// Loads the file and interprets the settings.
    ///
    /// A missing file is created with [`DEFAULT_ENTRIES`] (reported as
    /// warning, also when creating fails). Invalid optional values give a
    /// warning and their default; missing or invalid required values, a
    /// syntax error or an unreadable file are errors.
    pub fn load(path: impl AsRef<Path>) -> Result<Loaded, Error> {
        let path = path.as_ref();
        let mut warnings = Vec::new();
        let file = match fs::read(path) {
            Ok(bytes) => {
                let text = String::from_utf8(bytes).map_err(|_| Error::NotUtf8 {
                    path: path.to_owned(),
                })?;
                let (file, notes) = ConfigFile::parse(path, &text)?;
                warnings.extend(notes);
                file
            }
            Err(e) if e.kind() == io::ErrorKind::NotFound => {
                let file = ConfigFile::with_defaults(path);
                warnings.push(match file.save() {
                    Ok(()) => Warning::CreatedDefaults {
                        path: path.to_owned(),
                    },
                    Err(e) => Warning::CreateFailed {
                        path: path.to_owned(),
                        error: e.to_string(),
                    },
                });
                file
            }
            Err(source) => {
                return Err(Error::Io {
                    path: path.to_owned(),
                    source,
                });
            }
        };
        let (settings, more) = file.settings()?;
        warnings.extend(more);
        Ok(Loaded {
            file,
            settings,
            warnings,
        })
    }

    /// Parses INI text that belongs to `path` (used by [`ConfigFile::save`]).
    pub fn parse(
        path: impl Into<PathBuf>,
        text: &str,
    ) -> Result<(ConfigFile, Vec<Warning>), Error> {
        let path = path.into();
        match Document::parse(text) {
            Ok((doc, notes)) => {
                let warnings = notes
                    .into_iter()
                    .map(|n| match n {
                        ParseNote::DuplicateKey { section, key, line } => {
                            Warning::DuplicateKey { section, key, line }
                        }
                        ParseNote::DuplicateSection { section, line } => {
                            Warning::DuplicateSection { section, line }
                        }
                    })
                    .collect();
                Ok((ConfigFile { path, doc }, warnings))
            }
            Err(error) => Err(Error::Syntax { path, error }),
        }
    }

    /// A file with [`DEFAULT_ENTRIES`] (not yet written).
    pub fn with_defaults(path: impl Into<PathBuf>) -> ConfigFile {
        let mut doc = Document::new(Newline::Lf);
        for (k, v) in DEFAULT_ENTRIES {
            doc.default_section_mut().set(k, v);
        }
        ConfigFile {
            path: path.into(),
            doc,
        }
    }

    /// Interprets the `[DEFAULT]` section with [`Settings::load`].
    pub fn settings(&self) -> Result<(Settings, Vec<Warning>), Error> {
        let mut keys: Vec<&'static str> = Vec::new();
        let settings = Settings::load(
            |k| self.get(k),
            |k| {
                if !keys.contains(&k) {
                    keys.push(k);
                }
            },
        )
        .map_err(|error| Error::Settings {
            path: self.path.clone(),
            error,
        })?;
        let warnings = keys
            .into_iter()
            .map(|key| Warning::InvalidValue {
                key,
                value: self.get(key).unwrap_or_default().to_owned(),
            })
            .collect();
        Ok((settings, warnings))
    }

    /// Path the file is saved to.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Line terminator used when saving (that of the loaded file; `\n` for
    /// new files).
    pub fn newline(&self) -> Newline {
        self.doc.newline
    }

    /// Raw value of `key` (case-insensitive) in `[DEFAULT]`.
    pub fn get(&self, key: &str) -> Option<&str> {
        self.doc.default_section().get(&normalize_key(key))
    }

    /// Raw value of `key` (case-insensitive) in `section` (case-sensitive,
    /// as in configparser). Unlike configparser, `[DEFAULT]` values are not
    /// inherited by other sections.
    pub fn get_in(&self, section: &str, key: &str) -> Option<&str> {
        self.doc.section(section)?.get(&normalize_key(key))
    }

    /// Keys and raw values of `[DEFAULT]` in file order.
    pub fn entries(&self) -> impl Iterator<Item = (&str, &str)> {
        self.doc
            .default_section()
            .entries
            .iter()
            .map(|(k, v)| (k.as_str(), v.as_str()))
    }

    /// Applies an update to `[DEFAULT]` (in memory). Returns whether the
    /// stored text changed. Existing keys keep their position, new keys
    /// are appended.
    pub fn apply(&mut self, update: &Update) -> Result<bool, UpdateError> {
        let invalid = |key: &str, value: String| UpdateError::InvalidValue {
            key: key.to_owned(),
            value,
        };
        let (key, value) = match update {
            Update::SetAngle(v) => {
                if !(v.is_finite() && *v >= 0.0) {
                    return Err(invalid("set_angle", python_g(*v)));
                }
                ("set_angle".to_owned(), python_g(*v))
            }
            Update::StopIndex(i) => {
                if !(1..=STOP_COUNT).contains(&usize::from(*i)) {
                    return Err(invalid("stop_offset", i.to_string()));
                }
                ("stop_offset".to_owned(), i.to_string())
            }
            Update::Offset { index, mm } => {
                let key = format!("offset_{index}");
                if *index >= STOP_COUNT {
                    return Err(UpdateError::InvalidKey(key));
                }
                if !mm.is_finite() {
                    return Err(invalid(&key, python_repr(*mm)));
                }
                (key, python_repr(*mm))
            }
            Update::Number { key, value } => {
                let key = valid_key(key)?;
                if !value.is_finite() {
                    return Err(invalid(&key, python_repr(*value)));
                }
                let value = python_repr(*value);
                (key, value)
            }
            Update::Text { key, value } => {
                let key = valid_key(key)?;
                let value = value.trim();
                if value.contains(['\n', '\r', '%']) {
                    return Err(invalid(&key, value.to_owned()));
                }
                (key, value.to_owned())
            }
        };
        Ok(self.doc.default_section_mut().set(&key, &value))
    }

    /// Shorthand for [`Update::Text`].
    pub fn set(&mut self, key: &str, value: &str) -> Result<bool, UpdateError> {
        self.apply(&Update::Text {
            key: key.to_owned(),
            value: value.to_owned(),
        })
    }

    /// Shorthand for [`Update::SetAngle`].
    pub fn set_angle(&mut self, deg: f64) -> Result<bool, UpdateError> {
        self.apply(&Update::SetAngle(deg))
    }

    /// Shorthand for [`Update::StopIndex`].
    pub fn set_stop_index(&mut self, index: u8) -> Result<bool, UpdateError> {
        self.apply(&Update::StopIndex(index))
    }

    /// Shorthand for [`Update::Offset`].
    pub fn set_offset(&mut self, index: usize, mm: f64) -> Result<bool, UpdateError> {
        self.apply(&Update::Offset { index, mm })
    }

    /// The file contents as `ConfigParser.write` would produce them.
    pub fn to_ini_string(&self) -> String {
        self.doc.write()
    }

    /// Writes the file atomically: the contents go to a temporary file
    /// `.<name>.tmp` in the same directory, which is synced and then
    /// renamed over the original (replacing it on Linux and Windows); on
    /// Unix the directory is synced afterwards (best effort, errors there
    /// are ignored because the data is already in place). If anything
    /// fails, the original file is left untouched and the temporary file
    /// is removed.
    pub fn save(&self) -> io::Result<()> {
        self.save_with(&mut |_| Ok(()))
    }

    pub(crate) fn save_with(
        &self,
        hook: &mut dyn FnMut(SaveStage) -> io::Result<()>,
    ) -> io::Result<()> {
        let name = self
            .path
            .file_name()
            .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "path has no file name"))?;
        let mut tmp_name = std::ffi::OsString::from(".");
        tmp_name.push(name);
        tmp_name.push(".tmp");
        let tmp = self.path.with_file_name(tmp_name);
        let data = self.doc.write();

        if let Err(e) =
            write_synced(&tmp, data.as_bytes(), hook).and_then(|()| fs::rename(&tmp, &self.path))
        {
            // Never leave a half-written temporary file behind; the
            // original was not touched. (Fails harmlessly if `tmp` is not
            // a file.)
            let _ = fs::remove_file(&tmp);
            return Err(e);
        }
        sync_parent_dir(&self.path);
        Ok(())
    }
}

fn write_synced(
    tmp: &Path,
    data: &[u8],
    hook: &mut dyn FnMut(SaveStage) -> io::Result<()>,
) -> io::Result<()> {
    let mut f = OpenOptions::new()
        .write(true)
        .create(true)
        .truncate(true)
        .open(tmp)?;
    f.write_all(data)?;
    hook(SaveStage::Written)?;
    f.sync_all()?;
    // Closed before the rename (required on Windows).
    drop(f);
    hook(SaveStage::Synced)
}

#[cfg(unix)]
fn sync_parent_dir(path: &Path) {
    let dir = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    if let Ok(d) = fs::File::open(dir) {
        let _ = d.sync_all();
    }
}

#[cfg(not(unix))]
fn sync_parent_dir(_path: &Path) {}

/// Normalises a key like configparser and checks it can be written and
/// read back as the same key.
fn valid_key(key: &str) -> Result<String, UpdateError> {
    let k = normalize_key(key);
    let bad = k.is_empty() || k.starts_with(['#', ';', '[']) || k.contains(['=', ':', '\n', '\r']);
    if bad {
        Err(UpdateError::InvalidKey(key.to_owned()))
    } else {
        Ok(k)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicU32, Ordering};

    const ORIGINAL: &str = "[DEFAULT]\nset_angle = 85\noffset_0 = 1.0\noffset_1 = 2.0\noffset_2 = 3.0\noffset_3 = 4.0\nmax_angle = 120\n\n";

    struct TempDir(PathBuf);

    impl TempDir {
        fn new() -> TempDir {
            static N: AtomicU32 = AtomicU32::new(0);
            let p = std::env::temp_dir().join(format!(
                "bend-config-unit-{}-{}",
                std::process::id(),
                N.fetch_add(1, Ordering::Relaxed)
            ));
            let _ = fs::remove_dir_all(&p);
            fs::create_dir_all(&p).unwrap();
            TempDir(p)
        }
    }

    impl Drop for TempDir {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }

    fn setup() -> (TempDir, ConfigFile) {
        let dir = TempDir::new();
        let path = dir.0.join("Settings.INI");
        fs::write(&path, ORIGINAL).unwrap();
        let mut file = ConfigFile::load(&path).unwrap().file;
        assert!(file.set_angle(42.0).unwrap());
        (dir, file)
    }

    fn only_original_left(dir: &TempDir) {
        let path = dir.0.join("Settings.INI");
        assert_eq!(fs::read_to_string(path).unwrap(), ORIGINAL);
        let names: Vec<_> = fs::read_dir(&dir.0)
            .unwrap()
            .map(|e| e.unwrap().file_name())
            .collect();
        assert_eq!(names, vec![std::ffi::OsString::from("Settings.INI")]);
    }

    #[test]
    fn failure_while_writing_keeps_original() {
        let (dir, file) = setup();
        let err = file
            .save_with(&mut |stage| {
                if stage == SaveStage::Written {
                    Err(io::Error::other("disk full"))
                } else {
                    Ok(())
                }
            })
            .unwrap_err();
        assert_eq!(err.to_string(), "disk full");
        only_original_left(&dir);
    }

    #[test]
    fn failure_before_rename_keeps_original() {
        let (dir, file) = setup();
        let mut stages = Vec::new();
        let r = file.save_with(&mut |stage| {
            stages.push(stage);
            if stage == SaveStage::Synced {
                Err(io::Error::other("power loss"))
            } else {
                Ok(())
            }
        });
        assert!(r.is_err());
        assert_eq!(stages, [SaveStage::Written, SaveStage::Synced]);
        only_original_left(&dir);
    }

    #[test]
    fn successful_save_replaces_and_cleans_up() {
        let (dir, file) = setup();
        file.save().unwrap();
        let text = fs::read_to_string(dir.0.join("Settings.INI")).unwrap();
        assert_eq!(text, ORIGINAL.replace("set_angle = 85", "set_angle = 42"));
        let count = fs::read_dir(&dir.0).unwrap().count();
        assert_eq!(count, 1);
    }

    #[test]
    fn update_validation() {
        let mut f = ConfigFile::with_defaults("x.ini");
        assert!(f.set_angle(f64::NAN).is_err());
        assert!(f.set_angle(-1.0).is_err());
        assert!(f.set_stop_index(0).is_err());
        assert!(f.set_stop_index(5).is_err());
        assert_eq!(
            f.set_offset(4, 1.0),
            Err(UpdateError::InvalidKey("offset_4".into()))
        );
        assert!(f.set_offset(0, f64::INFINITY).is_err());
        for key in ["", "  ", "a=b", "a:b", "[x", "#c", ";c", "a\nb"] {
            assert!(f.set(key, "1").is_err(), "{key:?}");
        }
        for value in ["a\nb", "50%", "x\ry"] {
            assert!(f.set("k", value).is_err(), "{value:?}");
        }
        assert!(
            f.apply(&Update::Number {
                key: "dwell_s".into(),
                value: f64::NAN
            })
            .is_err()
        );
        // nothing was stored
        assert_eq!(f.entries().count(), DEFAULT_ENTRIES.len());
    }

    #[test]
    fn update_formatting() {
        let mut f = ConfigFile::with_defaults("x.ini");
        assert!(f.set_angle(90.0).unwrap());
        assert_eq!(f.get("set_angle"), Some("90"));
        assert!(!f.set_angle(90.0).unwrap());
        f.set_angle(55.9).unwrap();
        assert_eq!(f.get("set_angle"), Some("55.9"));
        f.set_stop_index(3).unwrap();
        assert_eq!(f.get("stop_offset"), Some("3"));
        f.set_offset(2, 440.0).unwrap();
        assert_eq!(f.get("offset_2"), Some("440.0"));
        f.set_offset(2, 440.25).unwrap();
        assert_eq!(f.get("offset_2"), Some("440.25"));
        f.apply(&Update::Number {
            key: "Dwell_S".into(),
            value: 0.5,
        })
        .unwrap();
        assert_eq!(f.get("DWELL_S"), Some("0.5"));
        f.set(" Backend ", "  mcu ").unwrap();
        assert_eq!(f.get("backend"), Some("mcu"));
        // new keys are appended, existing keep their place
        let keys: Vec<_> = f.entries().map(|(k, _)| k).collect();
        assert_eq!(keys[0], "set_angle");
        assert_eq!(&keys[keys.len() - 2..], ["dwell_s", "backend"]);
    }

    #[test]
    fn error_and_warning_texts_are_german() {
        let e = Error::Settings {
            path: "S.INI".into(),
            error: SettingsError::Missing("max_angle"),
        };
        assert_eq!(e.to_string(), "S.INI: Pflichtwert 'max_angle' fehlt");
        let w = Warning::InvalidValue {
            key: "set_angle",
            value: "abc".into(),
        };
        assert_eq!(
            w.to_string(),
            "Ungültiger Wert für 'set_angle' ('abc'), Standardwert wird verwendet"
        );
    }
}
