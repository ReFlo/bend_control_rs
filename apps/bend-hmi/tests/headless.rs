//! The real `ui/app.slint` window on Slint's headless testing backend:
//! buttons are "clicked" through their accessibility default action and the
//! window properties are checked. The Stop button is also tapped with real
//! pointer events ([`tap`]), which checks that it is visible, on top and
//! enabled on every page. One test function, because the testing platform
//! can be installed only once per process.

use bend_api::{Backend, BendResult, Cmd, MachineEvent, PhaseKind, Relays, Snapshot};
use bend_core::Settings;
use bend_hmi::controller::{Controller, share};
use bend_hmi::testing::FakeMachine;
use bend_hmi::ui::{AppWindow, FAULT_PAGE, Ui, show_fault};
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

fn button(window: &AppWindow, label: &str) -> ElementHandle {
    let elements: Vec<ElementHandle> = ElementHandle::find_by_accessible_label(window, label)
        .filter(|e| e.accessible_role() == Some(i_slint_backend_testing::AccessibleRole::Button))
        .collect();
    assert_eq!(elements.len(), 1, "button {label:?}");
    elements[0].clone()
}

/// Taps the button with real pointer events at its centre: only reaches
/// its TouchArea if it is visible, enabled and not covered.
fn tap(window: &AppWindow, label: &str) {
    button(window, label).mock_single_click(slint::platform::PointerEventButton::Left);
}

/// Taps Stop and checks that exactly one `Cmd::Stop` was sent.
fn tap_stop(window: &AppWindow, fake: &FakeMachine) {
    let before = fake.sent().iter().filter(|c| **c == Cmd::Stop).count();
    tap(window, "Stop");
    let after = fake.sent().iter().filter(|c| **c == Cmd::Stop).count();
    assert_eq!(
        after,
        before + 1,
        "Stop tap was swallowed: {:?}",
        fake.sent()
    );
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
    w.window().set_size(slint::LogicalSize::new(1280.0, 800.0));

    // start-up: texts from the settings, zeroing dialog for the beam
    assert_eq!(w.get_soll_text(), "55.9°");
    assert_eq!(w.get_anschlag_text(), "68.0");
    assert_eq!(w.get_selected_stop(), 1);
    assert!(w.get_init_visible());
    assert_eq!(w.get_init_text(), INIT_ANGLE_TEXT);
    assert!(!w.get_sim_visible());

    // Stop is reachable in the zeroing dialog, also while a (remote)
    // bend runs, and the banner shows over the dialog.
    assert_eq!(button(w, "Stop").absolute_position().x, 835.0);
    fake.set_snapshot(Snapshot {
        link_ok: true,
        angle_zeroed: true,
        phase: PhaseKind::MovingUp,
        relays: Relays::Up,
        ..Snapshot::default()
    });
    fake.push_event(MachineEvent::Diagnostic("Testmeldung".to_owned()));
    ui.tick();
    assert!(w.get_init_visible());
    assert!(w.get_stop_enabled());
    assert_eq!(w.get_banner_text(), "Testmeldung");
    assert_ne!(w.get_banner_kind(), 0);
    tap_stop(w, &fake);
    fake.set_snapshot(Snapshot::default());
    ui.tick();
    click(w, "Bestätigen");
    assert_eq!(w.get_init_text(), INIT_LENGTH_TEXT);
    click(w, "Bestätigen");
    assert!(!w.get_init_visible());
    assert_eq!(
        fake.sent(),
        vec![
            Cmd::SetTarget(2236),
            // starts inhibited while the zeroing dialogs are open
            Cmd::InhibitStart(true),
            Cmd::Stop,
            Cmd::ZeroAngle,
            Cmd::ZeroLength,
            Cmd::InhibitStart(false),
        ]
    );
    // main page: Stop at the position of the Python version
    assert_eq!(button(w, "Stop").absolute_position().x, 484.0);
    w.invoke_dismiss_banner();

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
    // Stop right after Start, before the next snapshot shows the bend:
    // the tap must not be swallowed.
    tap_stop(w, &fake);
    fake.set_snapshot(Snapshot {
        link_ok: true,
        angle_zeroed: true,
        length_zeroed: true,
        phase: PhaseKind::MovingUp,
        relays: Relays::Up,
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
        angle_zeroed: true,
        length_zeroed: true,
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
    // settings page: starts inhibited (also the remote START), Start off
    assert_eq!(fake.sent().last(), Some(&Cmd::InhibitStart(true)));
    assert!(!w.get_start_enabled());
    assert!(w.get_diag_text().contains("Backend: sim (Simulator)"));
    // settings page: Stop and a latched fault are visible there, too
    assert_eq!(button(w, "Stop").absolute_position().x, 835.0);
    tap_stop(w, &fake);
    assert_eq!(w.get_banner_kind(), 3, "fault banner on the settings page");
    click(w, "Quittieren");
    assert_eq!(fake.sent().last(), Some(&Cmd::Acknowledge));
    click(w, "Winkel nullen");
    assert!(w.get_init_visible());
    assert_eq!(w.get_init_text(), INIT_ANGLE_TEXT);
    tap_stop(w, &fake);
    click(w, "Bestätigen");
    assert!(!w.get_init_visible());
    assert_eq!(w.get_page(), 1);
    assert_eq!(fake.sent().last(), Some(&Cmd::ZeroAngle));
    click(w, "Fertig");
    assert_eq!(w.get_page(), 0);
    assert_eq!(fake.sent().last(), Some(&Cmd::InhibitStart(false)));

    // a rejected zeroing reopens the dialog (and inhibits starts again)
    fake.push_event(MachineEvent::CommandRejected(Cmd::ZeroAngle));
    ui.tick();
    assert!(w.get_init_visible());
    assert_eq!(w.get_init_text(), INIT_ANGLE_TEXT);
    assert_eq!(fake.sent().last(), Some(&Cmd::InhibitStart(true)));
    click(w, "Bestätigen");
    assert!(!w.get_init_visible());
    assert_eq!(
        fake.sent()[fake.sent().len() - 2..],
        [Cmd::ZeroAngle, Cmd::InhibitStart(false)]
    );

    // start-up fault page (settings / machine failed): message, no Stop
    drop(ui);
    let fault = AppWindow::new().unwrap();
    show_fault(
        &fault,
        "Maschine konnte nicht gestartet werden: GPIO belegt",
    );
    fault.show().unwrap();
    assert_eq!(fault.get_page(), FAULT_PAGE);
    assert_eq!(
        fault.get_fault_text(),
        "Maschine konnte nicht gestartet werden: GPIO belegt"
    );
    assert!(!fault.get_init_visible());
    assert_eq!(fault.get_banner_kind(), 0);
}
