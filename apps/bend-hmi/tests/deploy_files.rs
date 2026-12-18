//! Consistency of the deployment files (`deploy/`, cargo-deb metadata in
//! `Cargo.toml`) with the application: default settings, command lines of
//! the systemd unit, installed paths.

use std::path::{Path, PathBuf};

use bend_api::Backend;
use bend_config::{ConfigFile, DEFAULT_ENTRIES};
use bend_hmi::cli::{Cli, LINUX_CONFIG_PATH};
use clap::Parser;

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn read(rel: &str) -> String {
    std::fs::read_to_string(repo().join(rel)).unwrap_or_else(|e| panic!("{rel}: {e}"))
}

/// Value lines `Key=...` of the unit file.
fn unit_values<'a>(unit: &'a str, key: &str) -> Vec<&'a str> {
    unit.lines()
        .filter_map(|l| l.trim().strip_prefix(key)?.strip_prefix('='))
        .collect()
}

/// Parses a unit command line (without the `+`/`-` prefixes) as the CLI of
/// `bend-control`; returns the program path and the parsed CLI.
fn parse_command(line: &str) -> (String, Cli) {
    let line = line.trim_start_matches(['+', '-', '@', '!', ':']);
    let words: Vec<&str> = line.split_whitespace().collect();
    let cli = Cli::try_parse_from(words.iter().copied())
        .unwrap_or_else(|e| panic!("command line `{line}`: {e}"));
    (words[0].to_owned(), cli)
}

#[test]
fn default_settings_load_without_warnings() {
    let text = read("deploy/Settings.INI");
    let (file, warnings) = ConfigFile::parse("Settings.INI", &text).unwrap();
    assert!(warnings.is_empty(), "{warnings:?}");
    let (settings, warnings) = file.settings().unwrap();
    assert!(warnings.is_empty(), "{warnings:?}");
    assert_eq!(settings.backend, Backend::Gpio);
    assert_eq!(settings.max_angle, 120.0);
    assert_eq!(settings.stop_index, 1);
    // Same values as a file created by the application itself.
    for (key, value) in DEFAULT_ENTRIES {
        assert_eq!(file.get(key), Some(*value), "{key}");
    }
}

#[test]
fn service_runs_the_application_with_valid_arguments() {
    let unit = read("deploy/bend-control.service");
    let start = unit_values(&unit, "ExecStart");
    assert_eq!(start.len(), 1);
    let (program, cli) = parse_command(start[0]);
    assert_eq!(program, "/usr/bin/bend-control");
    assert!(!cli.relays_off && !cli.simulate);
    assert_eq!(cli.config_path(), PathBuf::from(LINUX_CONFIG_PATH));

    let stop = unit_values(&unit, "ExecStopPost");
    assert_eq!(stop.len(), 1);
    assert!(stop[0].starts_with('+'), "relays-off must run as root");
    let (program, cli) = parse_command(stop[0]);
    assert_eq!(program, "/usr/bin/bend-control");
    assert!(cli.relays_off);
    // Same settings file, so --relays-off sees the same backend.
    assert_eq!(cli.config_path(), PathBuf::from(LINUX_CONFIG_PATH));
}

#[test]
fn service_fail_safe_and_realtime_settings() {
    let unit = read("deploy/bend-control.service");
    for (key, value) in [
        ("Type", "notify"),
        ("WatchdogSec", "1s"),
        ("TimeoutAbortSec", "1s"),
        ("Restart", "on-failure"),
        ("User", "bend"),
        ("LimitRTPRIO", "95"),
        ("LimitMEMLOCK", "infinity"),
        ("AmbientCapabilities", "CAP_SYS_NICE CAP_IPC_LOCK"),
        ("Environment", "SLINT_BACKEND=linuxkms-femtovg"),
        ("Conflicts", "getty@tty1.service"),
        ("StateDirectory", "bend-control"),
    ] {
        assert_eq!(unit_values(&unit, key), [value], "{key}");
    }
    // The control thread asks for SCHED_FIFO 80; the limit must allow it,
    // and the IRQ threads (90) stay above it.
    let rt = bend_io_linux::RtConfig::default();
    assert!(rt.fifo_priority.is_some_and(|p| p < 90));
    let post = unit_values(&unit, "ExecStartPost");
    assert_eq!(post, ["-+/usr/lib/bend-control/irq-tune.sh"]);
}

#[test]
fn deb_assets_exist_and_match_the_unit() {
    let manifest = read("apps/bend-hmi/Cargo.toml");
    let deb = manifest
        .split("[package.metadata.deb]")
        .nth(1)
        .expect("[package.metadata.deb] missing");
    // Every repository file named as an asset or script directory exists.
    let mut sources = 0;
    for part in deb.split('"').skip(1).step_by(2) {
        if let Some(rel) = part.strip_prefix("../../") {
            assert!(repo().join(rel).exists(), "asset {part} missing");
            sources += 1;
        }
    }
    assert!(sources >= 10, "only {sources} repository assets");
    // Installed where the unit and setup.sh expect them.
    for needle in [
        r#"["target/release/bend-control", "usr/bin/", "755"]"#,
        r#"["target/release/enc-probe", "usr/bin/", "755"]"#,
        r#"["../../deploy/bend-control.service", "usr/lib/systemd/system/", "644"]"#,
        r#"["../../deploy/irq-tune.sh", "usr/lib/bend-control/", "755"]"#,
        r#"["../../deploy/99-bend.rules", "usr/lib/udev/rules.d/", "644"]"#,
        r#"["../../deploy/Settings.INI", "usr/share/bend-control/", "644"]"#,
        r#"["../../deploy/setup.sh", "usr/share/bend-control/deploy/", "755"]"#,
        r#"["../../deploy/config.txt.fragment", "usr/share/bend-control/deploy/", "644"]"#,
        r#"maintainer-scripts = "../../deploy/debian/""#,
    ] {
        assert!(deb.contains(needle), "missing in metadata: {needle}");
    }
    // postinst copies the default settings from where the package puts them
    // to where the unit reads them.
    let postinst = read("deploy/debian/postinst");
    assert!(postinst.contains("DEFAULT_INI=/usr/share/bend-control/Settings.INI"));
    assert!(postinst.contains("STATE=/var/lib/bend-control"));
    assert_eq!(
        Path::new(LINUX_CONFIG_PATH),
        Path::new("/var/lib/bend-control/Settings.INI")
    );
    for group in ["gpio", "input", "video", "render", "dialout"] {
        assert!(postinst.contains(group), "group {group}");
    }
}

#[test]
fn udev_rule_matches_the_firmware_usb_ids() {
    let rules = read("deploy/99-bend.rules");
    let fw = read("firmware/stm32f103/src/link.rs");
    // VID:PID of the USB CDC-ACM firmware (16c0:27dd).
    assert!(fw.contains("0x16c0") && fw.contains("0x27dd"));
    assert!(rules.contains(r#"ATTRS{idVendor}=="16c0", ATTRS{idProduct}=="27dd""#));
    assert!(rules.contains(r#"SYMLINK+="bend-mcu""#));
}
