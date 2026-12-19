//! Connects the [`UiModel`] with the machine, the settings persister and
//! the simulator, without Slint (so the whole flow is testable with the
//! simulator backend).

use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use bend_api::{Machine, MachineEvent, Snapshot};
use bend_config::Persister;
use bend_core::keypad::{EditTarget, Key};
use bend_ctl::sim::SimControl;

use crate::sim_panel::{SimAction, SimPanel, SimView};
use crate::ui_model::{Effect, UiModel, View};

/// The machine, shared between the GUI and the panic hook.
pub type SharedMachine = Arc<Mutex<Box<dyn Machine>>>;

/// Wraps a machine for sharing.
pub fn share(machine: impl Machine + 'static) -> SharedMachine {
    Arc::new(Mutex::new(Box::new(machine)))
}

/// Locks the machine; a poisoned lock is used anyway (the machine itself
/// stays consistent, it only queues commands).
pub fn lock_machine(machine: &SharedMachine) -> MutexGuard<'_, Box<dyn Machine>> {
    machine.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Events taken from the machine per [`Controller::tick`].
pub const MAX_EVENTS_PER_TICK: usize = 64;

/// Operator input from the GUI.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum UiInput {
    /// Keypad key.
    Key(Key),
    /// "Soll:" / "Anschlag:" pressed.
    SelectEdit(EditTarget),
    /// Stop button 1..=4.
    SelectStop(u8),
    /// Start button.
    Start,
    /// Stop button.
    Stop,
    /// `Quittieren`.
    Acknowledge,
    /// Tap on the banner.
    DismissBanner,
    /// Settings page: zero the angle.
    ZeroAngle,
    /// Settings page: zero the stop.
    ZeroLength,
    /// Settings page: `Fertig`.
    SettingsDone,
    /// Enter in the zeroing dialog.
    InitConfirm,
    /// Simulator panel.
    Sim(SimAction),
}

/// The operator application without its window.
pub struct Controller {
    model: UiModel,
    machine: SharedMachine,
    persister: Option<Persister>,
    sim: Option<(SimControl, SimPanel)>,
}

impl Controller {
    /// Creates the controller and carries out the start-up `effects` of
    /// [`UiModel::create`].
    pub fn new(
        model: UiModel,
        effects: Vec<Effect>,
        machine: SharedMachine,
        persister: Option<Persister>,
        sim: Option<SimControl>,
    ) -> Controller {
        let mut c = Controller {
            model,
            machine,
            persister,
            sim: sim.map(|s| (s, SimPanel::default())),
        };
        c.execute(effects);
        c.sync_start_inhibit();
        c
    }

    /// Handles one operator input.
    pub fn input(&mut self, input: UiInput) {
        let m = &mut self.model;
        let effects = match input {
            UiInput::Key(k) => m.press_key(k),
            UiInput::SelectEdit(t) => {
                m.select_edit(t);
                Vec::new()
            }
            UiInput::SelectStop(i) => m.select_stop(i),
            UiInput::Start => m.start(),
            UiInput::Stop => m.stop(),
            UiInput::Acknowledge => m.acknowledge(),
            UiInput::DismissBanner => {
                m.dismiss_banner();
                Vec::new()
            }
            UiInput::ZeroAngle => {
                m.open_zero_angle();
                Vec::new()
            }
            UiInput::ZeroLength => {
                m.open_zero_length();
                Vec::new()
            }
            UiInput::SettingsDone => {
                m.settings_done();
                Vec::new()
            }
            UiInput::InitConfirm => m.init_confirm(),
            UiInput::Sim(action) => {
                if let Some((control, panel)) = &mut self.sim {
                    panel.apply(action, control);
                }
                Vec::new()
            }
        };
        self.execute(effects);
        self.sync_start_inhibit();
    }

    /// Pulls the latest snapshot and the pending events into the model;
    /// returns the snapshot.
    pub fn tick(&mut self) -> Snapshot {
        let (snapshot, events) = {
            let machine = lock_machine(&self.machine);
            let mut events: Vec<MachineEvent> = Vec::new();
            while events.len() < MAX_EVENTS_PER_TICK {
                match machine.try_event() {
                    Some(e) => events.push(e),
                    None => break,
                }
            }
            (machine.snapshot(), events)
        };
        for e in events {
            self.model.apply_event(e);
        }
        self.model.apply_snapshot(&snapshot);
        if let Some(p) = &self.persister {
            self.model.set_persist_error(p.status().last_error);
        }
        // Events and snapshots can open a zeroing dialog by themselves.
        self.sync_start_inhibit();
        snapshot
    }

    /// Everything the main window shows.
    pub fn view(&self) -> View {
        self.model.view()
    }

    /// Simulator panel texts (only with the simulator backend).
    pub fn sim_view(&self) -> Option<SimView> {
        self.sim
            .as_ref()
            .map(|(control, panel)| panel.view(control))
    }

    /// The model.
    pub fn model(&self) -> &UiModel {
        &self.model
    }

    /// The machine.
    pub fn machine(&self) -> &SharedMachine {
        &self.machine
    }

    /// The application should end.
    pub fn should_quit(&self) -> bool {
        self.model.should_quit()
    }

    /// Saves pending settings changes now.
    pub fn flush(&self) -> Result<(), String> {
        match &self.persister {
            Some(p) => p.flush(),
            None => Ok(()),
        }
    }

    /// Sends the start inhibit if the page state changed it (the single
    /// place where [`UiModel::sync_start_inhibit`] is applied).
    fn sync_start_inhibit(&mut self) {
        if let Some(e) = self.model.sync_start_inhibit() {
            self.execute(vec![e]);
        }
    }

    fn execute(&mut self, effects: Vec<Effect>) {
        for e in effects {
            match e {
                Effect::Cmd(cmd) => lock_machine(&self.machine).send(cmd),
                Effect::Persist(update) => {
                    if let Some(p) = &self.persister {
                        p.set(update);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::testing::FakeMachine;
    use bend_api::{Backend, BendResult, Cmd, MachineEvent};
    use bend_core::Settings;

    fn settings() -> Settings {
        let pairs = [
            ("set_angle", "10"),
            ("offset_0", "1.0"),
            ("offset_1", "2.0"),
            ("offset_2", "3.0"),
            ("offset_3", "4.0"),
            ("max_angle", "120"),
        ];
        Settings::load(
            |k| pairs.iter().find(|(key, _)| *key == k).map(|(_, v)| *v),
            |_| {},
        )
        .unwrap()
    }

    fn controller(fake: &FakeMachine) -> Controller {
        let (model, effects) = UiModel::create(settings(), Backend::Sim, true);
        Controller::new(model, effects, share(fake.clone()), None, None)
    }

    #[test]
    fn startup_sends_target() {
        let fake = FakeMachine::new();
        let _c = controller(&fake);
        // Zeroing dialogs open: starts inhibited.
        assert_eq!(
            fake.sent(),
            vec![Cmd::SetTarget(400), Cmd::InhibitStart(true)]
        );
    }

    #[test]
    fn inputs_become_commands() {
        let fake = FakeMachine::new();
        let mut c = controller(&fake);
        c.input(UiInput::InitConfirm);
        c.input(UiInput::InitConfirm);
        c.input(UiInput::Key(Key::Digit(5)));
        c.input(UiInput::Key(Key::Enter));
        c.input(UiInput::Stop);
        c.input(UiInput::Acknowledge);
        assert_eq!(
            fake.sent(),
            vec![
                Cmd::SetTarget(400),
                Cmd::InhibitStart(true),
                Cmd::ZeroAngle,
                Cmd::ZeroLength,
                Cmd::InhibitStart(false),
                Cmd::SetTarget(200),
                Cmd::Stop,
                Cmd::Acknowledge,
            ]
        );
        // without a simulator the panel is ignored
        c.input(UiInput::Sim(SimAction::RemoteStart));
        assert!(c.sim_view().is_none());
        assert!(c.flush().is_ok());
    }

    #[test]
    fn tick_takes_snapshot_and_events() {
        let fake = FakeMachine::new();
        let mut c = controller(&fake);
        fake.set_snapshot(Snapshot {
            link_ok: true,
            angle: 400,
            seq: 7,
            ..Snapshot::default()
        });
        fake.push_event(MachineEvent::Finished(BendResult::Done));
        let s = c.tick();
        assert_eq!(s.seq, 7);
        let v = c.view();
        assert_eq!(v.ist_text, "10.0°");
        assert_eq!(v.banner_text, "Biegung fertig");
        assert!(fake.state().events.is_empty());
    }

    #[test]
    fn tick_limits_events() {
        let fake = FakeMachine::new();
        let mut c = controller(&fake);
        for _ in 0..(MAX_EVENTS_PER_TICK + 5) {
            fake.push_event(MachineEvent::LinkUp);
        }
        c.tick();
        assert_eq!(fake.state().events.len(), 5);
        c.tick();
        assert!(fake.state().events.is_empty());
    }

    #[test]
    fn start_inhibit_is_sent_on_every_page_change() {
        let fake = FakeMachine::new();
        let mut c = controller(&fake);
        let inhibits = |fake: &FakeMachine| {
            fake.sent()
                .into_iter()
                .filter_map(|cmd| match cmd {
                    Cmd::InhibitStart(on) => Some(on),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };
        c.input(UiInput::InitConfirm);
        c.input(UiInput::InitConfirm);
        assert_eq!(inhibits(&fake), [true, false]);
        for _ in 0..5 {
            c.input(UiInput::Key(Key::Clear));
        }
        c.input(UiInput::ZeroLength);
        c.input(UiInput::InitConfirm);
        c.input(UiInput::SettingsDone);
        assert_eq!(inhibits(&fake), [true, false, true, false]);
        // A zeroing dialog reopened by a machine event (refresh).
        fake.push_event(MachineEvent::CommandRejected(Cmd::ZeroLength));
        c.tick();
        assert_eq!(inhibits(&fake), [true, false, true, false, true]);
        c.input(UiInput::InitConfirm);
        assert_eq!(fake.sent().last(), Some(&Cmd::InhibitStart(false)));
        // Ticks without a change send nothing.
        let n = fake.sent().len();
        c.tick();
        c.tick();
        assert_eq!(fake.sent().len(), n);
    }

    #[test]
    fn link_down_of_local_loop_requests_quit() {
        let fake = FakeMachine::new();
        let mut c = controller(&fake);
        fake.push_event(MachineEvent::LinkDown);
        c.tick();
        assert!(c.should_quit());
    }
}
