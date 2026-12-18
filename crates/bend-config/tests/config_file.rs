//! Integration tests with the original `Settings.INI` of the Python version.

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU32, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use bend_config::{
    ConfigFile, DEFAULT_ENTRIES, Error, Newline, Persister, SyntaxErrorKind, Update, Warning,
};
use bend_core::settings::{Backend, SettingsError, defaults};

/// The file exactly as written by the Python version (CRLF, trailing blank
/// line); see `.gitattributes`.
const FIXTURE: &[u8] = include_bytes!("fixtures/Settings.INI");

struct TempDir(PathBuf);

impl TempDir {
    fn new(name: &str) -> TempDir {
        static N: AtomicU32 = AtomicU32::new(0);
        let p = std::env::temp_dir().join(format!(
            "bend-config-{name}-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = fs::remove_dir_all(&p);
        fs::create_dir_all(&p).unwrap();
        TempDir(p)
    }

    fn file(&self, contents: &[u8]) -> PathBuf {
        let p = self.0.join("Settings.INI");
        fs::write(&p, contents).unwrap();
        p
    }
}

impl Drop for TempDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn fixture_text() -> String {
    String::from_utf8(FIXTURE.to_vec()).unwrap()
}

fn wait_for(what: &str, timeout: Duration, mut cond: impl FnMut() -> bool) {
    let start = Instant::now();
    while !cond() {
        assert!(start.elapsed() < timeout, "timeout waiting for {what}");
        thread::sleep(Duration::from_millis(10));
    }
}

#[test]
fn fixture_is_the_python_file() {
    assert!(FIXTURE.starts_with(b"[DEFAULT]\r\nset_angle = 85\r\n"));
    assert!(FIXTURE.ends_with(b"max_angle = 120\r\n\r\n"));
}

#[test]
fn fixture_settings() {
    let dir = TempDir::new("settings");
    let loaded = ConfigFile::load(dir.file(FIXTURE)).unwrap();
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
    let s = loaded.settings;
    assert_eq!(s.set_angle, 85.0);
    assert_eq!(s.stop_index, 4);
    assert_eq!(s.offsets, [68.0, 700.0, 438.0, 1138.0]);
    assert_eq!(s.stop_offset(), 1138.0);
    assert_eq!(s.max_angle, 120.0);
    assert_eq!(s.length_divisor, 20.0);
    assert_eq!(s.backend, Backend::Gpio);
    // keys the Rust version does not use are still there
    assert_eq!(loaded.file.get("angle"), Some("0"));
    assert_eq!(loaded.file.get("LENGTH"), Some("949"));
    assert_eq!(loaded.file.newline(), Newline::CrLf);
}

#[test]
fn fixture_round_trip_is_byte_identical() {
    let dir = TempDir::new("roundtrip");
    let path = dir.file(FIXTURE);
    let loaded = ConfigFile::load(&path).unwrap();
    assert_eq!(loaded.file.to_ini_string().as_bytes(), FIXTURE);
    loaded.file.save().unwrap();
    assert_eq!(fs::read(&path).unwrap(), FIXTURE);
}

#[test]
fn changing_one_key_changes_only_its_line() {
    let dir = TempDir::new("change");
    let path = dir.file(FIXTURE);
    let mut file = ConfigFile::load(&path).unwrap().file;
    assert!(file.set_angle(90.5).unwrap());
    assert!(file.set_stop_index(2).unwrap());
    assert!(file.set_offset(1, 701.0).unwrap());
    file.save().unwrap();
    let expected = fixture_text()
        .replace("set_angle = 85\r\n", "set_angle = 90.5\r\n")
        .replace("stop_offset = 4\r\n", "stop_offset = 2\r\n")
        .replace("offset_1 = 700.0\r\n", "offset_1 = 701.0\r\n");
    assert_eq!(fs::read_to_string(&path).unwrap(), expected);

    let again = ConfigFile::load(&path).unwrap();
    assert_eq!(again.settings.set_angle, 90.5);
    assert_eq!(again.settings.stop_index, 2);
    assert_eq!(again.settings.stop_offset(), 701.0);
}

#[test]
fn set_angle_written_like_python_g() {
    let dir = TempDir::new("g");
    let path = dir.file(FIXTURE);
    let mut file = ConfigFile::load(&path).unwrap().file;
    file.set_angle(90.0).unwrap();
    assert_eq!(file.get("set_angle"), Some("90"));
    file.set_angle(12.3456789).unwrap();
    assert_eq!(file.get("set_angle"), Some("12.3457"));
}

#[test]
fn unknown_keys_comments_and_sections() {
    let text = "; written by hand\n[DEFAULT]\nMy_Key = Some Value\nset_angle = 10\n# note\noffset_0 = 1.0\noffset_1 = 2.0\noffset_2 = 3.0\noffset_3 = 4.0\nmax_angle = 90\nserial_port = /dev/ttyACM0\n\n[extra]\nfoo: bar\n";
    let dir = TempDir::new("unknown");
    let path = dir.file(text.as_bytes());
    let loaded = ConfigFile::load(&path).unwrap();
    assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
    let mut file = loaded.file;
    assert_eq!(file.get("my_key"), Some("Some Value"));
    assert_eq!(file.get_in("extra", "FOO"), Some("bar"));
    assert_eq!(file.get("serial_port"), Some("/dev/ttyACM0"));
    file.set("backend", "mcu").unwrap();
    file.save().unwrap();
    assert_eq!(
        fs::read_to_string(&path).unwrap(),
        "[DEFAULT]\nmy_key = Some Value\nset_angle = 10\noffset_0 = 1.0\noffset_1 = 2.0\noffset_2 = 3.0\noffset_3 = 4.0\nmax_angle = 90\nserial_port = /dev/ttyACM0\nbackend = mcu\n\n[extra]\nfoo = bar\n\n"
    );
    assert_eq!(
        ConfigFile::load(&path).unwrap().settings.backend,
        Backend::Mcu
    );
}

#[test]
fn invalid_values_give_warnings_and_defaults() {
    let text = fixture_text()
        .replace("set_angle = 85", "set_angle = abc")
        .replace("stop_offset = 4", "stop_offset = 9")
        + "[DEFAULT]\ntolerance = -1\nbackend = foo\ndwell_s = 0.5\n";
    let dir = TempDir::new("invalid");
    let loaded = ConfigFile::load(dir.file(text.as_bytes())).unwrap();
    let s = &loaded.settings;
    assert_eq!(s.set_angle, 0.0);
    assert_eq!(s.stop_index, 1);
    assert_eq!(s.tolerance, defaults::TOLERANCE_DEG);
    assert_eq!(s.backend, Backend::Gpio);
    assert_eq!(s.dwell_s, 0.5);
    let w = &loaded.warnings;
    assert!(w.contains(&Warning::DuplicateSection {
        section: "DEFAULT".into(),
        line: 12
    }));
    for (key, value) in [
        ("set_angle", "abc"),
        ("stop_offset", "9"),
        ("tolerance", "-1"),
        ("backend", "foo"),
    ] {
        assert!(
            w.contains(&Warning::InvalidValue {
                key,
                value: value.into()
            }),
            "{key}: {w:?}"
        );
    }
    assert_eq!(w.len(), 5, "{w:?}");
    assert!(w.iter().all(|w| !w.to_string().is_empty()));
}

#[test]
fn set_angle_above_max_angle_warns() {
    let text = fixture_text().replace("set_angle = 85", "set_angle = 130");
    let dir = TempDir::new("above");
    let loaded = ConfigFile::load(dir.file(text.as_bytes())).unwrap();
    assert_eq!(loaded.settings.set_angle, 0.0);
    assert_eq!(
        loaded.warnings,
        [Warning::InvalidValue {
            key: "set_angle",
            value: "130".into()
        }]
    );
}

#[test]
fn missing_file_is_created_with_defaults() {
    let dir = TempDir::new("missing");
    let path = dir.0.join("Settings.INI");
    let loaded = ConfigFile::load(&path).unwrap();
    assert_eq!(
        loaded.warnings,
        [Warning::CreatedDefaults { path: path.clone() }]
    );
    assert_eq!(loaded.settings.offsets, [68.0, 700.0, 438.0, 1138.0]);
    assert_eq!(loaded.settings.max_angle, 120.0);
    assert_eq!(loaded.settings.set_angle, 0.0);
    assert_eq!(loaded.settings.stop_index, 1);

    let written = fs::read_to_string(&path).unwrap();
    let mut expected = String::from("[DEFAULT]\n");
    for (k, v) in DEFAULT_ENTRIES {
        expected += &format!("{k} = {v}\n");
    }
    expected += "\n";
    assert_eq!(written, expected);

    let again = ConfigFile::load(&path).unwrap();
    assert!(again.warnings.is_empty(), "{:?}", again.warnings);
    assert_eq!(again.settings, loaded.settings);
}

#[test]
fn missing_file_in_missing_dir_uses_defaults_in_memory() {
    let dir = TempDir::new("nodir");
    let path = dir.0.join("does-not-exist").join("Settings.INI");
    let loaded = ConfigFile::load(&path).unwrap();
    assert!(matches!(
        &loaded.warnings[..],
        [Warning::CreateFailed { path: p, .. }] if p == &path
    ));
    assert_eq!(loaded.settings.max_angle, 120.0);
}

#[test]
fn fatal_errors() {
    let dir = TempDir::new("fatal");
    let no_max = fixture_text().replace("max_angle = 120\r\n", "");
    match ConfigFile::load(dir.file(no_max.as_bytes())) {
        Err(Error::Settings { error, .. }) => {
            assert_eq!(error, SettingsError::Missing("max_angle"));
        }
        other => panic!("{other:?}"),
    }
    let bad_offset = fixture_text().replace("offset_2 = 438.0", "offset_2 = x");
    assert!(matches!(
        ConfigFile::load(dir.file(bad_offset.as_bytes())),
        Err(Error::Settings {
            error: SettingsError::Invalid("offset_2"),
            ..
        })
    ));
    match ConfigFile::load(dir.file(b"[DEFAULT]\nset_angle 85\n")) {
        Err(Error::Syntax { error, .. }) => {
            assert_eq!(error.line, 2);
            assert_eq!(error.kind, SyntaxErrorKind::NoDelimiter);
        }
        other => panic!("{other:?}"),
    }
    assert!(matches!(
        ConfigFile::load(dir.file(b"[DEFAULT]\nset_angle = \xff\n")),
        Err(Error::NotUtf8 { .. })
    ));
    // a directory where the file should be
    let as_dir = dir.0.join("sub");
    fs::create_dir_all(as_dir.join("Settings.INI")).unwrap();
    assert!(matches!(
        ConfigFile::load(as_dir.join("Settings.INI")),
        Err(Error::Io { .. })
    ));
}

#[test]
fn failed_save_leaves_original_intact() {
    let dir = TempDir::new("blocked");
    let path = dir.file(FIXTURE);
    let mut file = ConfigFile::load(&path).unwrap().file;
    file.set_angle(10.0).unwrap();
    // The temporary file cannot be created: its name is taken by a
    // directory.
    let blocker = dir.0.join(".Settings.INI.tmp");
    fs::create_dir(&blocker).unwrap();
    assert!(file.save().is_err());
    assert_eq!(fs::read(&path).unwrap(), FIXTURE);
    assert!(blocker.is_dir());

    fs::remove_dir(&blocker).unwrap();
    file.save().unwrap();
    assert!(!blocker.exists());
    assert_eq!(ConfigFile::load(&path).unwrap().settings.set_angle, 10.0);
}

#[cfg(unix)]
#[test]
fn failed_save_in_read_only_dir_leaves_original_intact() {
    use std::os::unix::fs::PermissionsExt;
    let dir = TempDir::new("readonly");
    let path = dir.file(FIXTURE);
    let mut file = ConfigFile::load(&path).unwrap().file;
    file.set_angle(10.0).unwrap();
    fs::set_permissions(&dir.0, fs::Permissions::from_mode(0o555)).unwrap();
    // root ignores directory permissions; then there is nothing to test
    let probe = dir.0.join("probe");
    let writable = fs::write(&probe, b"").is_ok();
    let result = file.save();
    fs::set_permissions(&dir.0, fs::Permissions::from_mode(0o755)).unwrap();
    if !writable {
        assert!(result.is_err());
        assert_eq!(fs::read(&path).unwrap(), FIXTURE);
    }
}

fn settings_text(path: &Path) -> String {
    fs::read_to_string(path).unwrap()
}

#[test]
fn persister_coalesces_changes() {
    let dir = TempDir::new("debounce");
    let path = dir.file(FIXTURE);
    let file = ConfigFile::load(&path).unwrap().file;
    let p = Persister::with_debounce(file, Duration::from_millis(300)).unwrap();
    for i in 10..20 {
        p.set(Update::SetAngle(f64::from(i)));
    }
    p.set(Update::StopIndex(3));
    // still within the debounce time: nothing written yet
    assert_eq!(p.status().saves, 0);
    assert_eq!(fs::read(&path).unwrap(), FIXTURE);

    wait_for("first save", Duration::from_secs(10), || {
        p.status().saves > 0
    });
    thread::sleep(Duration::from_millis(700));
    let st = p.status();
    assert_eq!(st.saves, 1, "{st:?}");
    assert_eq!(st.failures, 0);
    let text = settings_text(&path);
    assert!(text.contains("set_angle = 19\r\n"), "{text}");
    assert!(text.contains("stop_offset = 3\r\n"), "{text}");

    // a change to the same value does not cause another write
    p.set(Update::SetAngle(19.0));
    thread::sleep(Duration::from_millis(700));
    assert_eq!(p.status().saves, 1);
}

#[test]
fn persister_flushes_on_drop() {
    let dir = TempDir::new("drop");
    let path = dir.file(FIXTURE);
    let file = ConfigFile::load(&path).unwrap().file;
    let p = Persister::with_debounce(file, Duration::from_secs(60)).unwrap();
    p.set(Update::Offset { index: 0, mm: 70.0 });
    let start = Instant::now();
    drop(p);
    assert!(start.elapsed() < Duration::from_secs(10));
    assert!(settings_text(&path).contains("offset_0 = 70.0\r\n"));
}

#[test]
fn persister_explicit_flush_and_rejects() {
    let dir = TempDir::new("flush");
    let path = dir.file(FIXTURE);
    let file = ConfigFile::load(&path).unwrap().file;
    let p = Persister::with_debounce(file, Duration::from_secs(60)).unwrap();
    // nothing pending: flush writes nothing
    p.flush().unwrap();
    assert_eq!(p.status().saves, 0);

    p.set(Update::StopIndex(9));
    p.set(Update::Text {
        key: "backend".into(),
        value: "sim".into(),
    });
    p.flush().unwrap();
    let st = p.status();
    assert_eq!(st.saves, 1);
    assert_eq!(st.rejected, 1);
    assert_eq!(st.last_error, None);
    let text = settings_text(&path);
    assert!(
        text.ends_with("max_angle = 120\r\nbackend = sim\r\n\r\n"),
        "{text}"
    );
    assert!(text.contains("stop_offset = 4\r\n"));
}

#[test]
fn persister_retries_after_failed_save() {
    let dir = TempDir::new("retry");
    let path = dir.file(FIXTURE);
    let file = ConfigFile::load(&path).unwrap().file;
    let p = Persister::with_debounce(file, Duration::from_millis(50)).unwrap();
    let blocker = dir.0.join(".Settings.INI.tmp");
    fs::create_dir(&blocker).unwrap();
    p.set(Update::SetAngle(33.0));
    wait_for("failed save", Duration::from_secs(10), || {
        p.status().failures > 0
    });
    assert!(p.status().last_error.is_some());
    assert_eq!(fs::read(&path).unwrap(), FIXTURE);
    fs::remove_dir(&blocker).unwrap();
    // retried after RETRY_DELAY without further changes
    wait_for("retry", Duration::from_secs(10), || p.status().saves > 0);
    assert_eq!(p.status().last_error, None);
    assert!(settings_text(&path).contains("set_angle = 33\r\n"));
}
