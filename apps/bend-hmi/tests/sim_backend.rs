//! The operator application with the real simulator backend (control loop
//! thread, simulated machine in real time) and a real `Settings.INI`:
//! port of the remaining cases of `tests/test_gui.py` of the Python version.

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use bend_api::{Backend, PhaseKind, Relays};
use bend_config::{ConfigFile, Persister};
use bend_core::keypad::{EditTarget, Key};
use bend_ctl::Axis;
use bend_ctl::sim::{SimClock, SimConfig, SimControl, spawn_sim_with};
use bend_hmi::backend::sim_ctl_config;
use bend_hmi::controller::{Controller, UiInput, lock_machine, share};
use bend_hmi::sim_panel::SimAction;
use bend_hmi::ui_model::UiModel;

/// Settings of `tests/test_gui.py`.
const SETTINGS: &str = "[DEFAULT]
set_angle = 55.9
stop_offset = 1
offset_0 = 68.0
offset_1 = 700.0
offset_2 = 438.0
offset_3 = 1138.0
max_angle = 120
";

const TIMEOUT: Duration = Duration::from_secs(10);

struct Harness {
    ctrl: Controller,
    sim: SimControl,
    dir: PathBuf,
}

impl Harness {
    fn new(name: &str, zero_dialogs: bool) -> Harness {
        let dir = std::env::temp_dir().join(format!("bend-hmi-{}-{}", name, std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("Settings.INI");
        std::fs::write(&path, SETTINGS).unwrap();
        let loaded = ConfigFile::load(path).unwrap();
        assert!(loaded.warnings.is_empty(), "{:?}", loaded.warnings);
        let params = loaded.settings.machine_params();
        let (machine, sim) = spawn_sim_with(
            params,
            SimConfig::for_params(&params, SimClock::RealTime),
            sim_ctl_config(),
        )
        .unwrap();
        let (model, effects) = UiModel::create(loaded.settings, Backend::Sim, zero_dialogs);
        let persister = Persister::with_debounce(loaded.file, Duration::from_millis(20)).unwrap();
        let ctrl = Controller::new(
            model,
            effects,
            share(machine),
            Some(persister),
            Some(sim.clone()),
        );
        Harness { ctrl, sim, dir }
    }

    fn path(&self) -> PathBuf {
        self.dir.join("Settings.INI")
    }

    fn keys(&mut self, keys: &str) {
        for c in keys.chars() {
            let key = if c == '\n' {
                Key::Enter
            } else {
                Key::from_char(c).unwrap()
            };
            self.ctrl.input(UiInput::Key(key));
        }
    }

    /// Ticks (like the GUI timer) until `cond` holds.
    fn wait_for(&mut self, what: &str, cond: impl Fn(&Controller, &SimControl) -> bool) {
        let end = Instant::now() + TIMEOUT;
        loop {
            self.ctrl.tick();
            if cond(&self.ctrl, &self.sim) {
                return;
            }
            assert!(
                Instant::now() < end,
                "timeout waiting for {what}: {:?} / {:?}",
                self.ctrl.view(),
                self.ctrl.model().snapshot()
            );
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// Start-up zeroing dialogs: beam, then stop.
    fn zero(&mut self) {
        self.ctrl.input(UiInput::InitConfirm);
        self.ctrl.input(UiInput::InitConfirm);
        self.wait_for("zeroed and connected", |c, _| {
            let s = c.model().snapshot();
            s.link_ok && s.angle_zeroed && s.length_zeroed && c.view().start_enabled
        });
    }
}

impl Drop for Harness {
    fn drop(&mut self) {
        lock_machine(self.ctrl.machine()).shutdown();
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn file_text(path: &Path) -> String {
    std::fs::read_to_string(path).unwrap()
}

#[test]
fn startup_loads_settings_and_shows_texts() {
    let mut h = Harness::new("startup", true);
    let v = h.ctrl.view();
    assert_eq!(v.soll_text, "55.9°");
    assert_eq!(v.anschlag_text, "68.0");
    assert_eq!(v.selected_stop, 1);
    assert_eq!(v.init_text, Some(bend_hmi::ui_model::INIT_ANGLE_TEXT));
    // the stored target reached the machine
    h.wait_for("target", |c, _| c.model().snapshot().target == 2236);
    h.zero();
    assert_eq!(h.ctrl.view().init_text, None);
}

#[test]
fn enter_new_angle_is_saved() {
    let mut h = Harness::new("angle", false);
    h.keys("90\n");
    assert_eq!(h.ctrl.model().set_angle(), 90.0);
    h.ctrl.flush().unwrap();
    assert!(file_text(&h.path()).contains("set_angle = 90\n"));
    h.wait_for("target 90°", |c, _| c.model().snapshot().target == 3600);
}

#[test]
fn empty_enter_and_above_max_keep_the_angle() {
    let mut h = Harness::new("invalid", false);
    h.keys("\n");
    assert_eq!(h.ctrl.model().set_angle(), 55.9);
    h.keys("150\n");
    assert_eq!(h.ctrl.model().set_angle(), 55.9);
    assert_eq!(h.ctrl.view().soll_text, "Error");
    h.ctrl.flush().unwrap();
    assert!(file_text(&h.path()).contains("set_angle = 55.9"));
}

#[test]
fn select_stop_button_is_saved() {
    let mut h = Harness::new("stop", false);
    h.ctrl.input(UiInput::SelectStop(3));
    let v = h.ctrl.view();
    assert_eq!(v.selected_stop, 3);
    assert_eq!(v.anschlag_text, "438.0");
    h.ctrl.flush().unwrap();
    assert!(file_text(&h.path()).contains("stop_offset = 3\n"));
}

#[test]
fn length_follows_the_stop_and_manual_position_sets_offset() {
    let mut h = Harness::new("length", true);
    h.zero();
    h.ctrl.input(UiInput::Sim(SimAction::MoveStop(100)));
    h.wait_for("stop at 100 mm", |c, _| c.view().anschlag_text == "168.0");
    // The display always ends on the current value, however the slow
    // movement was sampled on the way.
    h.wait_for("stop settled at 100 mm", |c, _| {
        c.model().snapshot().length == 8000
    });
    assert_eq!(h.ctrl.view().anschlag_text, "168.0");
    assert_eq!(h.ctrl.model().length_mm(), 100.0);
    h.ctrl.input(UiInput::SelectEdit(EditTarget::StopPosition));
    h.keys("500");
    assert_eq!(h.ctrl.view().anschlag_text, "500");
    h.keys("\n");
    assert!((h.ctrl.model().stop_offset() - 400.0).abs() < 1e-9);
    assert_eq!(h.ctrl.view().anschlag_text, "500.0");
}

#[test]
fn start_and_stop_bending() {
    let mut h = Harness::new("startstop", true);
    h.zero();
    h.ctrl.input(UiInput::Start);
    h.wait_for("bend running", |c, sim| {
        let v = c.view();
        sim.relays() == Relays::Up && v.stop_enabled && !v.start_enabled
    });
    h.ctrl.input(UiInput::Stop);
    h.wait_for("stopped", |c, sim| {
        let v = c.view();
        sim.relays() == Relays::Off
            && c.model().snapshot().phase == PhaseKind::Idle
            && v.start_enabled
            && !v.stop_enabled
            && v.banner_text == "Biegung gestoppt"
    });
}

#[test]
fn bend_stalls_without_encoder() {
    let mut h = Harness::new("stall", true);
    h.zero();
    h.sim.set_encoder_stuck(Axis::Angle, true);
    h.ctrl.input(UiInput::Start);
    h.wait_for("stall", |c, sim| {
        sim.relays() == Relays::Off
            && c.view().banner_text == "Biegung abgebrochen: Biegewange bewegt sich nicht"
    });
    assert!(h.ctrl.view().start_enabled);
}

#[test]
fn full_bend_to_done() {
    let mut h = Harness::new("done", true);
    h.zero();
    h.keys("10\n");
    h.wait_for("target 10°", |c, _| c.model().snapshot().target == 400);
    h.ctrl.input(UiInput::Sim(SimAction::SpeedUp)); // 60 °/s
    h.ctrl.input(UiInput::Start);
    h.wait_for("done", |c, _| c.view().banner_text == "Biegung fertig");
    let v = h.ctrl.view();
    assert!(v.start_enabled);
    let angle: f64 = v.ist_text.trim_end_matches('°').parse().unwrap();
    assert!(angle <= 1.5, "{angle}");
}

#[test]
fn start_without_zeroing_is_rejected() {
    let mut h = Harness::new("notzeroed", false);
    h.wait_for("connected", |c, _| c.view().start_enabled);
    h.ctrl.input(UiInput::Start);
    h.wait_for("rejection", |c, _| {
        c.view().banner_text == "Start abgelehnt: Winkel nicht genullt"
    });
    // the zeroing dialog opens by itself
    assert_eq!(
        h.ctrl.view().init_text,
        Some(bend_hmi::ui_model::INIT_ANGLE_TEXT)
    );
    h.ctrl.input(UiInput::InitConfirm);
    h.wait_for("zeroed", |c, _| {
        c.model().snapshot().angle_zeroed && c.view().init_text.is_none()
    });
}

#[test]
fn remote_start_from_the_simulator_panel() {
    let mut h = Harness::new("remote", true);
    h.zero();
    h.ctrl.input(UiInput::Sim(SimAction::RemoteStart));
    h.wait_for("remote start", |_, sim| sim.relays() == Relays::Up);
    h.ctrl.input(UiInput::Sim(SimAction::RemoteStop));
    h.wait_for("remote stop", |c, sim| {
        sim.relays() == Relays::Off && c.view().banner_text == "Biegung gestoppt"
    });
}

#[test]
fn lost_angle_edges_need_new_zeroing() {
    let mut h = Harness::new("edges", true);
    h.zero();
    h.ctrl.input(UiInput::Sim(SimAction::LoseAngleEdges));
    h.ctrl.input(UiInput::Start);
    h.wait_for("encoder fault or rejection", |c, sim| {
        sim.relays() == Relays::Off && !c.model().snapshot().angle_zeroed
    });
    // the zeroing dialog for the beam opens again by itself
    assert_eq!(
        h.ctrl.view().init_text,
        Some(bend_hmi::ui_model::INIT_ANGLE_TEXT)
    );
    h.ctrl.input(UiInput::InitConfirm);
    h.wait_for("zeroed again", |c, _| c.model().snapshot().angle_zeroed);
    assert_eq!(h.ctrl.view().init_text, None);
    assert!(h.ctrl.view().status_ok);

    // zeroing from the settings page still works
    h.keys("CCCCC");
    h.ctrl.input(UiInput::ZeroAngle);
    assert!(h.ctrl.view().init_text.is_some());
    h.ctrl.input(UiInput::InitConfirm);
    h.ctrl.input(UiInput::SettingsDone);
    assert_eq!(h.ctrl.view().init_text, None);
    h.wait_for("still zeroed", |c, _| c.model().snapshot().angle_zeroed);
    assert!(h.ctrl.view().status_ok);
}

#[test]
fn remote_start_is_refused_while_settings_or_a_dialog_is_open() {
    let mut h = Harness::new("inhibit", true);
    // Start-up zeroing dialog open: the remote START is refused.
    h.wait_for("connected", |c, _| c.model().snapshot().start_inhibited);
    h.ctrl.input(UiInput::Sim(SimAction::RemoteStart));
    h.wait_for("rejection in the dialog", |c, _| {
        c.view().banner_text == "Start abgelehnt: Einstellungen oder Dialog geöffnet"
    });
    h.zero();
    h.wait_for("released after zeroing", |c, _| {
        !c.model().snapshot().start_inhibited
    });

    // Settings page open: refused, no relay.
    h.ctrl.input(UiInput::DismissBanner);
    h.keys("CCCCC");
    h.wait_for("inhibited", |c, _| c.model().snapshot().start_inhibited);
    // A new press needs the previous one (50 ms) released first.
    h.wait_for("remote START released", |c, _| {
        !c.model().snapshot().remote_start
    });
    h.ctrl.input(UiInput::Sim(SimAction::RemoteStart));
    h.wait_for("rejection on the settings page", |c, _| {
        c.view().banner_text == "Start abgelehnt: Einstellungen oder Dialog geöffnet"
    });
    assert_eq!(h.sim.relays(), Relays::Off);
    assert_eq!(h.ctrl.model().snapshot().phase, PhaseKind::Idle);

    // Back on the main page: the remote START works, STOP as always.
    h.ctrl.input(UiInput::SettingsDone);
    h.wait_for("released", |c, _| {
        let s = c.model().snapshot();
        !s.start_inhibited && !s.remote_start
    });
    h.ctrl.input(UiInput::Sim(SimAction::RemoteStart));
    h.wait_for("remote start", |_, sim| sim.relays() == Relays::Up);
    // Opening the settings page during the bend does not stop it ...
    h.keys("CCCCC");
    h.wait_for("inhibited during the bend", |c, _| {
        c.model().snapshot().start_inhibited
    });
    assert_eq!(h.sim.relays(), Relays::Up);
    // ... and Stop ends it from there.
    h.ctrl.input(UiInput::Stop);
    h.wait_for("stopped", |c, sim| {
        sim.relays() == Relays::Off && c.view().banner_text == "Biegung gestoppt"
    });
}
