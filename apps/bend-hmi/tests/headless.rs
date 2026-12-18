//! The real `ui/app.slint` window on Slint's headless testing backend:
//! buttons are "clicked" through their accessibility default action and the
//! window properties are checked. One test function, because the testing
//! platform can be installed only once per process.

use bend_api::{Backend, BendResult, Cmd, Snapshot};
use bend_core::Settings;
use bend_hmi::controller::{Controller, share};
use bend_hmi::testing::FakeMachine;
use bend_hmi::ui::{AppWindow, Ui};
use bend_hmi::ui_model::{INIT_ANGLE_TEXT, INIT_LENGTH_TEXT, UiModel};
use i_slint_backend_testing::ElementHandle;
use slint::ComponentHandle;

fn settings() -> Settings {
    let pairs = [
        ("set_angle", "55.9"),
        ("stop_offset", "1"),
        ("offset_0", "68.0"),
        ("offset_1", "700.0"),
        ("offset_2", "438.0"),
        ("offset_3", "1138.0"),
        ("max_angle", "120"),
    ];
    Settings::load(
        |k| pairs.iter().find(|(key, _)| *key == k).map(|(_, v)| *v),
        |_| {},
    )
    .unwrap()
}

fn click(window: &AppWindow, label: &str) {
    let elements: Vec<ElementHandle> = ElementHandle::find_by_accessible_label(window, label)
        .filter(|e| e.accessible_role() == Some(i_slint_backend_testing::AccessibleRole::Button))
        .collect();
    assert_eq!(elements.len(), 1, "button {label:?}");
    elements[0].invoke_accessible_default_action();
}

#[test]
fn operator_flow_on_the_real_window() {
    i_slint_backend_testing::init_no_event_loop();

    let fake = FakeMachine::new();
    let (model, effects) = UiModel::create(settings(), Backend::Sim, true);
    let ctrl = Controller::new(model, effects, share(fake.clone()), None, None);
    let window = AppWindow::new().unwrap();
    let ui = Ui::new(window, ctrl, false);
    let w = ui.window();
    w.show().unwrap();

    // start-up: texts from the settings, zeroing dialog for the beam
    assert_eq!(w.get_soll_text(), "55.9°");
    assert_eq!(w.get_anschlag_text(), "68.0");
    assert_eq!(w.get_selected_stop(), 1);
    assert!(w.get_init_visible());
    assert_eq!(w.get_init_text(), INIT_ANGLE_TEXT);
    assert!(!w.get_sim_visible());

    click(w, "Bestätigen");
    assert_eq!(w.get_init_text(), INIT_LENGTH_TEXT);
    click(w, "Bestätigen");
    assert!(!w.get_init_visible());
    assert_eq!(
        fake.sent(),
        vec![Cmd::SetTarget(2236), Cmd::ZeroAngle, Cmd::ZeroLength]
    );

    // keypad: 90 Enter
    assert!(!w.get_enter_enabled());
    click(w, "9");
    click(w, "0");
    assert_eq!(w.get_soll_text(), "90°");
    assert!(w.get_enter_enabled());
    click(w, "Enter");
    assert_eq!(w.get_soll_text(), "90°");
    assert!(!w.get_enter_enabled());
    assert_eq!(fake.sent().last(), Some(&Cmd::SetTarget(3600)));

    // invalid angle
    click(w, "1");
    click(w, "5");
    click(w, "0");
    click(w, "Enter");
    assert_eq!(w.get_soll_text(), "Error");

    // stop buttons
    click(w, "Anschlag 3");
    assert_eq!(w.get_selected_stop(), 3);
    assert_eq!(w.get_anschlag_text(), "438.0");

    // manual stop position
    click(w, "Anschlag:");
    assert!(!w.get_edit_angle());
    click(w, "5");
    assert_eq!(w.get_anschlag_text(), "5");
    click(w, "Soll:");
    assert!(w.get_edit_angle());
    assert_eq!(w.get_anschlag_text(), "438.0");

    // Start / Stop follow the machine state
    assert!(!w.get_start_enabled());
    fake.set_snapshot(Snapshot {
        link_ok: true,
        angle_zeroed: true,
        length_zeroed: true,
        angle: 400,
        ..Snapshot::default()
    });
    ui.tick();
    assert!(w.get_start_enabled());
    assert!(!w.get_stop_enabled());
    assert!(w.get_status_ok());
    assert_eq!(w.get_ist_text(), "10.0°");
    click(w, "Start");
    assert_eq!(fake.sent().last(), Some(&Cmd::Start));
    fake.set_snapshot(Snapshot {
        link_ok: true,
        angle_zeroed: true,
        length_zeroed: true,
        phase: bend_api::PhaseKind::MovingUp,
        relays: bend_api::Relays::Up,
        ..Snapshot::default()
    });
    ui.tick();
    assert!(!w.get_start_enabled());
    assert!(w.get_stop_enabled());
    click(w, "Stop");
    assert_eq!(fake.sent().last(), Some(&Cmd::Stop));

    // latched fault: banner with Quittieren
    fake.set_snapshot(Snapshot {
        link_ok: true,
        fault: Some(BendResult::WrongDirection),
        ..Snapshot::default()
    });
    ui.tick();
    assert_eq!(w.get_banner_kind(), 3);
    assert!(w.get_banner_ack());
    assert_eq!(
        w.get_banner_text(),
        "Störung: Falsche Bewegungsrichtung – bitte quittieren"
    );
    click(w, "Quittieren");
    assert_eq!(fake.sent().last(), Some(&Cmd::Acknowledge));

    // CCCCC opens the settings page, Fertig closes it
    assert_eq!(w.get_page(), 0);
    for _ in 0..5 {
        click(w, "C");
    }
    assert_eq!(w.get_page(), 1);
    assert!(w.get_diag_text().contains("Backend: sim (Simulator)"));
    click(w, "Winkel nullen");
    assert!(w.get_init_visible());
    assert_eq!(w.get_init_text(), INIT_ANGLE_TEXT);
    click(w, "Bestätigen");
    assert!(!w.get_init_visible());
    assert_eq!(w.get_page(), 1);
    assert_eq!(fake.sent().last(), Some(&Cmd::ZeroAngle));
    click(w, "Fertig");
    assert_eq!(w.get_page(), 0);
}
