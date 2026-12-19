//! State and decisions of the operator interface, independent of Slint.
//!
//! [`UiModel`] receives operator input (keypad, buttons), machine
//! snapshots and machine events, and answers with [`Effect`]s (commands
//! for the machine, changes for `Settings.INI`). [`UiModel::view`] renders
//! everything the `.slint` file shows into a plain [`View`], so the GUI
//! only copies fields into properties.
//!
//! Behaviour follows `gui.py` of the Python version:
//!
//! * The keypad edits either the target angle ("Soll") or the stop
//!   position ("Anschlag"), see [`bend_core::keypad::KeypadModel`]. While
//!   typing, the edited field shows the typed text (`"90°"` / `"500"`).
//! * Enter on an invalid angle shows `Error`; a valid angle is stored as
//!   `set_angle` and sent to the machine as the new target.
//! * Enter on a stop position computes a new offset so that the display
//!   shows the entered value at the current length (kept in memory only,
//!   like Python; selecting a stop button restores the stored offset).
//! * Five `C` in a row open the settings page.
//! * The four stop buttons select `offset_0..3`; the selection is stored
//!   as `stop_offset` (1..4).
//! * The length and angle fields show the current value rounded to 0.1;
//!   the GUI redraws a field only when its text changes (see
//!   `ui::apply_view`), so noise below the display resolution causes no
//!   redraw. The length display has a hysteresis of one encoder count (at
//!   most [`LENGTH_HYSTERESIS_MAX_MM`]) around the rounding boundary: a
//!   stop resting exactly on a boundary (e.g. 100.05 mm) whose encoder
//!   dithers by one count keeps its text instead of toggling every tick.
//!   Computations (stop offset) use the exact length. (Python skipped
//!   length changes below 0.1 mm relative to the last *displayed* value,
//!   which could leave e.g. `99.9` on screen after a slow approach to
//!   100.0 mm; the band here is narrower than a display step, so the
//!   display ends on the correctly rounded value unless the stop rests
//!   within one count of a boundary.)
//! * Negative angles are shown as `0.0°`.
//! * At start-up the zeroing dialogs ask for the beam and then the stop
//!   zero position.
//! * New compared to Python (a start needs a zeroed angle): the zeroing
//!   dialog opens again by itself when a zeroing command is rejected (e.g.
//!   `mcu` link not up yet), when a start is rejected as not zeroed, and
//!   when the machine loses the zero (lost encoder edges, MCU restart).
//! * New: start inhibit. While the settings page or a zeroing dialog is
//!   open, the machine refuses every start, also the hard-wired remote
//!   START ([`Cmd::InhibitStart`]). The state is derived from the page in
//!   one place ([`UiModel::start_inhibited`]) and sent whenever it changes
//!   ([`UiModel::sync_start_inhibit`], called by the controller after
//!   every input and refresh). STOP is never affected; opening the
//!   settings page during a bend is allowed (the bend keeps running, the
//!   Stop button stays on top of every page), zeroing is refused by the
//!   machine while a bend runs.

use std::collections::VecDeque;
use std::fmt::Write as _;

use bend_api::{Backend, BendResult, Cmd, MachineEvent, PhaseKind, Relays, Snapshot, StartError};
use bend_config::Update;
use bend_core::keypad::{EditTarget, Key, KeypadAction, KeypadModel, compute_stop_offset};
use bend_core::settings::stop_offset_for;
use bend_core::units::{AngleText, LengthText, SetAngleText};
use bend_core::{MachineParams, Settings};

/// Text of the zeroing dialog for the beam (from `gui.py`).
pub const INIT_ANGLE_TEXT: &str = "Biegewange auf Nullstellung fahren und mit Enter bestätigen";
/// Text of the zeroing dialog for the stop (from `gui.py`).
pub const INIT_LENGTH_TEXT: &str = "Anschlag auf Nullstellung fahren und mit Enter bestätigen";
/// Upper limit of the length display hysteresis (one encoder count, see
/// [`UiModel::apply_snapshot`]); below half a display step, so a change of
/// a full 0.1 mm step is always shown.
pub const LENGTH_HYSTERESIS_MAX_MM: f64 = 0.04;
/// Text shown in the target field after an invalid entry (as in Python).
pub const ERROR_TEXT: &str = "Error";
/// Number of diagnostic messages kept for the diagnosis panel.
pub const MAX_MESSAGES: usize = 8;

/// Something the GUI has to carry out for the model.
#[derive(Debug, Clone, PartialEq)]
pub enum Effect {
    /// Send a command to the machine.
    Cmd(Cmd),
    /// Store a change in `Settings.INI` (through the persister).
    Persist(Update),
}

/// Page shown below the dialogs.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Page {
    /// Main page with the keypad.
    #[default]
    Main,
    /// Settings page (zeroing, diagnosis), opened with `CCCCC`.
    Settings,
}

impl Page {
    /// Number used by the `.slint` file.
    pub fn code(self) -> i32 {
        match self {
            Page::Main => 0,
            Page::Settings => 1,
        }
    }
}

/// Open zeroing dialog.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InitStep {
    /// Beam to zero; with `then_length` the stop dialog follows (start-up).
    Angle {
        /// Continue with [`InitStep::Length`] after confirming.
        then_length: bool,
    },
    /// Stop to zero.
    Length,
}

impl InitStep {
    /// Dialog text.
    pub fn text(self) -> &'static str {
        match self {
            InitStep::Angle { .. } => INIT_ANGLE_TEXT,
            InitStep::Length => INIT_LENGTH_TEXT,
        }
    }
}

/// Colour class of the message banner.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BannerKind {
    /// No banner.
    #[default]
    None,
    /// Normal result (bend done).
    Info,
    /// Something the operator should notice (stop, rejected start).
    Warning,
    /// Fault or lost connection.
    Error,
}

impl BannerKind {
    /// Number used by the `.slint` file.
    pub fn code(self) -> i32 {
        match self {
            BannerKind::None => 0,
            BannerKind::Info => 1,
            BannerKind::Warning => 2,
            BannerKind::Error => 3,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
struct Banner {
    kind: BannerKind,
    text: String,
    /// Set for the "connection lost" banner, cleared by `LinkUp`.
    link: bool,
}

/// Everything the GUI shows, as plain values.
#[derive(Debug, Clone, PartialEq)]
pub struct View {
    /// Target angle field ("Soll").
    pub soll_text: String,
    /// Current angle field ("Ist").
    pub ist_text: String,
    /// Stop position field ("Anschlag").
    pub anschlag_text: String,
    /// The keypad edits the angle (otherwise the stop position).
    pub edit_angle: bool,
    /// Enter key enabled.
    pub enter_enabled: bool,
    /// Start button enabled.
    pub start_enabled: bool,
    /// A bend is active or a relay is on. Informational only: the Stop
    /// button is always enabled and visible (a tap right after Start must
    /// never be swallowed because the snapshot still shows idle).
    pub stop_enabled: bool,
    /// Selected stop button 1..=4 (shown red).
    pub selected_stop: u8,
    /// Banner colour.
    pub banner_kind: BannerKind,
    /// Banner text.
    pub banner_text: String,
    /// Show the `Quittieren` button (latched fault).
    pub banner_ack: bool,
    /// Status line (connection, zeroing).
    pub status_text: String,
    /// Everything in the status line is fine.
    pub status_ok: bool,
    /// Page below the dialogs.
    pub page: Page,
    /// Text of the open zeroing dialog.
    pub init_text: Option<&'static str>,
    /// Diagnosis panel of the settings page.
    pub diag_text: String,
}

/// State of the operator interface.
#[derive(Debug, Clone)]
pub struct UiModel {
    settings: Settings,
    params: MachineParams,
    backend: Backend,
    keypad: KeypadModel,
    /// The edited field shows the typed text.
    typing: bool,
    /// The target field shows [`ERROR_TEXT`].
    angle_error: bool,
    set_angle: f64,
    stop_index: u8,
    stop_offset: f64,
    /// Current length from the encoder in mm (exact).
    length_mm: f64,
    /// Length the display is formatted from (rounded to 0.1 mm): follows
    /// `length_mm` with a hysteresis around the rounding boundary.
    length_shown: f64,
    angle_deg: f64,
    page: Page,
    init: Option<InitStep>,
    banner: Option<Banner>,
    snapshot: Snapshot,
    messages: VecDeque<String>,
    persist_error: Option<String>,
    quit: bool,
    /// The backend reported [`MachineEvent::ShutdownRequested`].
    shutdown_requested: bool,
    /// Start inhibit last sent to the machine (`None` = not sent yet, or
    /// the command was rejected and must be sent again).
    inhibit_sent: Option<bool>,
}

impl UiModel {
    /// Model for loaded `settings` on `backend`. With `zero_dialogs` the
    /// start-up zeroing dialogs are shown (beam, then stop).
    ///
    /// Returns the effects of the start-up: the stored target angle and the
    /// start inhibit (set while the zeroing dialogs are open) are sent to
    /// the machine.
    pub fn create(
        settings: Settings,
        backend: Backend,
        zero_dialogs: bool,
    ) -> (UiModel, Vec<Effect>) {
        let params = settings.machine_params();
        let stop_index = if stop_offset_for(settings.stop_index, &settings.offsets).is_some() {
            settings.stop_index
        } else {
            1
        };
        let mut model = UiModel {
            keypad: KeypadModel::new(settings.max_angle),
            typing: false,
            angle_error: false,
            set_angle: settings.set_angle,
            stop_index,
            stop_offset: settings.stop_offset(),
            length_mm: 0.0,
            length_shown: 0.0,
            angle_deg: 0.0,
            page: Page::Main,
            init: zero_dialogs.then_some(InitStep::Angle { then_length: true }),
            banner: None,
            snapshot: Snapshot::default(),
            messages: VecDeque::new(),
            persist_error: None,
            quit: false,
            shutdown_requested: false,
            inhibit_sent: None,
            params,
            backend,
            settings,
        };
        let mut effects = vec![Effect::Cmd(Cmd::SetTarget(
            model.params.angle_counts(model.set_angle),
        ))];
        effects.extend(model.sync_start_inhibit());
        (model, effects)
    }

    /// Machine parameters derived from the settings.
    pub fn params(&self) -> &MachineParams {
        &self.params
    }

    /// Stored target angle in degrees.
    pub fn set_angle(&self) -> f64 {
        self.set_angle
    }

    /// Offset of the stop in use, in mm.
    pub fn stop_offset(&self) -> f64 {
        self.stop_offset
    }

    /// Selected stop button 1..=4.
    pub fn stop_index(&self) -> u8 {
        self.stop_index
    }

    /// Current length from the encoder in mm (without offset).
    pub fn length_mm(&self) -> f64 {
        self.length_mm
    }

    /// Field the keypad edits.
    pub fn edit_target(&self) -> EditTarget {
        self.keypad.target()
    }

    /// Page below the dialogs.
    pub fn page(&self) -> Page {
        self.page
    }

    /// Open zeroing dialog.
    pub fn init_step(&self) -> Option<InitStep> {
        self.init
    }

    /// Starts must be inhibited: the settings page or a zeroing dialog is
    /// open. The only place that decides it; every page transition
    /// (including a zeroing dialog that reopens by itself) is covered.
    pub fn start_inhibited(&self) -> bool {
        self.page != Page::Main || self.init.is_some()
    }

    /// The [`Cmd::InhibitStart`] to send if [`Self::start_inhibited`]
    /// differs from what the machine was told last (`None` otherwise).
    /// Called after every input, event and snapshot.
    pub fn sync_start_inhibit(&mut self) -> Option<Effect> {
        let want = self.start_inhibited();
        if self.inhibit_sent == Some(want) {
            return None;
        }
        self.inhibit_sent = Some(want);
        Some(Effect::Cmd(Cmd::InhibitStart(want)))
    }

    /// Latest snapshot.
    pub fn snapshot(&self) -> &Snapshot {
        &self.snapshot
    }

    /// The application should end (the local control loop is gone).
    pub fn should_quit(&self) -> bool {
        self.quit
    }

    /// The backend announced a requested shutdown (SIGTERM/SIGINT). If the
    /// local control loop ends without this, it died (e.g. GPIO I/O error)
    /// and the application exits with a failure code, so systemd restarts
    /// it.
    pub fn shutdown_requested(&self) -> bool {
        self.shutdown_requested
    }

    /// Messages for the diagnosis panel, oldest first.
    pub fn messages(&self) -> impl Iterator<Item = &str> {
        self.messages.iter().map(String::as_str)
    }

    // ---- operator input ---------------------------------------------

    /// A keypad key on the main page.
    pub fn press_key(&mut self, key: Key) -> Vec<Effect> {
        if self.init.is_some() || self.page != Page::Main {
            return Vec::new();
        }
        let editing_angle = self.keypad.target() == EditTarget::Angle;
        match self.keypad.press(key) {
            KeypadAction::Edited | KeypadAction::Ignored | KeypadAction::Cleared => {
                self.typing = true;
                if editing_angle {
                    self.angle_error = false;
                }
                Vec::new()
            }
            KeypadAction::SetAngle(v) => {
                self.typing = false;
                self.angle_error = false;
                self.set_angle = v;
                vec![
                    Effect::Persist(Update::SetAngle(v)),
                    Effect::Cmd(Cmd::SetTarget(self.params.angle_counts(v))),
                ]
            }
            KeypadAction::AngleError(_) => {
                self.typing = false;
                self.angle_error = true;
                Vec::new()
            }
            KeypadAction::SetStopPosition(position) => {
                self.typing = false;
                self.stop_offset = compute_stop_offset(position, self.length_mm());
                // Show exactly the entered position.
                self.length_shown = self.length_mm;
                Vec::new()
            }
            KeypadAction::StopPositionError(_) => {
                self.typing = false;
                Vec::new()
            }
            KeypadAction::OpenSettings => {
                self.typing = false;
                self.page = Page::Settings;
                Vec::new()
            }
        }
    }

    /// Selects the field the keypad edits ("Soll:" / "Anschlag:").
    /// Switching the field discards a half-typed input.
    pub fn select_edit(&mut self, target: EditTarget) {
        if self.init.is_some() || self.page != Page::Main {
            return;
        }
        if self.keypad.target() != target {
            self.keypad = KeypadModel::new(self.settings.max_angle);
            self.keypad.set_target(target);
            self.typing = false;
        }
    }

    /// One of the four stop buttons (1..=4).
    pub fn select_stop(&mut self, index: u8) -> Vec<Effect> {
        if self.init.is_some() || self.page != Page::Main {
            return Vec::new();
        }
        let Some(offset) = stop_offset_for(index, &self.settings.offsets) else {
            return Vec::new();
        };
        self.stop_index = index;
        self.stop_offset = offset;
        self.length_shown = self.length_mm;
        if self.keypad.target() == EditTarget::StopPosition && self.typing {
            // The field shows the stop position again: drop the input.
            self.keypad = KeypadModel::new(self.settings.max_angle);
            self.keypad.set_target(EditTarget::StopPosition);
            self.typing = false;
        }
        vec![Effect::Persist(Update::StopIndex(index))]
    }

    /// Start button.
    pub fn start(&mut self) -> Vec<Effect> {
        if !self.start_enabled() {
            return Vec::new();
        }
        if self.banner.as_ref().is_some_and(|b| !b.link) {
            self.banner = None;
        }
        vec![Effect::Cmd(Cmd::Start)]
    }

    /// Stop button. Always sent, whatever the GUI state (page, dialog,
    /// snapshot); the button is never disabled in `app.slint`.
    pub fn stop(&mut self) -> Vec<Effect> {
        vec![Effect::Cmd(Cmd::Stop)]
    }

    /// `Quittieren` in the banner.
    pub fn acknowledge(&mut self) -> Vec<Effect> {
        if self.banner.as_ref().is_some_and(|b| !b.link) {
            self.banner = None;
        }
        vec![Effect::Cmd(Cmd::Acknowledge)]
    }

    /// Tap on the banner: hide it (a latched fault stays visible).
    pub fn dismiss_banner(&mut self) {
        if self.banner.as_ref().is_some_and(|b| !b.link) {
            self.banner = None;
        }
    }

    /// Settings page: "Winkel nullen" opens the beam zeroing dialog.
    pub fn open_zero_angle(&mut self) {
        if self.page == Page::Settings && self.init.is_none() {
            self.init = Some(InitStep::Angle { then_length: false });
        }
    }

    /// Settings page: "Anschlag nullen" opens the stop zeroing dialog.
    pub fn open_zero_length(&mut self) {
        if self.page == Page::Settings && self.init.is_none() {
            self.init = Some(InitStep::Length);
        }
    }

    /// Settings page: "Fertig".
    pub fn settings_done(&mut self) {
        if self.init.is_none() {
            self.page = Page::Main;
        }
    }

    /// Enter in the zeroing dialog.
    pub fn init_confirm(&mut self) -> Vec<Effect> {
        match self.init {
            None => Vec::new(),
            Some(InitStep::Angle { then_length }) => {
                self.init = then_length.then_some(InitStep::Length);
                vec![Effect::Cmd(Cmd::ZeroAngle)]
            }
            Some(InitStep::Length) => {
                self.init = None;
                vec![Effect::Cmd(Cmd::ZeroLength)]
            }
        }
    }

    // ---- machine and environment ------------------------------------

    /// New snapshot from the machine.
    ///
    /// If the angle or the stop loses its zero (lost encoder edges, MCU
    /// restart), the matching zeroing dialog opens again.
    pub fn apply_snapshot(&mut self, snapshot: &Snapshot) {
        let angle_lost = self.snapshot.angle_zeroed && !snapshot.angle_zeroed;
        let length_lost = self.snapshot.length_zeroed && !snapshot.length_zeroed;
        self.reopen_zeroing(angle_lost, length_lost);
        self.snapshot = *snapshot;
        // Always the current values: the texts (0.1 resolution) change
        // only when the rounded value does, and only then the GUI redraws.
        self.angle_deg = self.params.angle_deg(snapshot.angle);
        self.length_mm = self.params.length_mm(snapshot.length);
        self.length_shown = self.next_length_shown();
    }

    /// The length to format the display from after a new `length_mm`.
    ///
    /// A new rounded value is shown only if the current length lies more
    /// than one encoder count (at most [`LENGTH_HYSTERESIS_MAX_MM`]) beyond
    /// the rounding boundary of the value on screen. Otherwise a stop
    /// resting on a boundary whose encoder dithers by one count would
    /// toggle the text (and the redraw) every tick.
    fn next_length_shown(&self) -> f64 {
        let text = |length| {
            LengthText {
                length,
                stop_offset: self.stop_offset,
            }
            .to_string()
        };
        let shown = text(self.length_shown);
        if text(self.length_mm) == shown {
            return self.length_mm;
        }
        let Ok(shown_value) = shown.parse::<f64>() else {
            return self.length_mm;
        };
        let band = self.params.length_mm(1).abs().min(LENGTH_HYSTERESIS_MAX_MM);
        // Half a display step to the boundary, plus the band; the epsilon
        // keeps a value exactly one count past the boundary inside.
        let distance = (self.length_mm + self.stop_offset - shown_value).abs();
        if distance < 0.05 + band + 1e-6 {
            self.length_shown
        } else {
            self.length_mm
        }
    }

    /// An event from the machine.
    pub fn apply_event(&mut self, event: MachineEvent) {
        match event {
            MachineEvent::Finished(result) => {
                let (kind, text) = match result {
                    BendResult::Done => (BannerKind::Info, "Biegung fertig".to_owned()),
                    BendResult::Stopped => (BannerKind::Warning, "Biegung gestoppt".to_owned()),
                    other => (BannerKind::Error, format!("Biegung abgebrochen: {other}")),
                };
                self.set_banner(kind, text);
            }
            MachineEvent::StartRejected(e) => {
                self.set_banner(BannerKind::Warning, format!("Start abgelehnt: {e}"));
                if e == StartError::NotZeroed {
                    self.reopen_zeroing(true, false);
                }
            }
            MachineEvent::CommandRejected(cmd) => {
                self.set_banner(
                    BannerKind::Warning,
                    format!("Befehl abgelehnt: {}", cmd_name(&cmd)),
                );
                // The dialog was closed when the operator confirmed it; the
                // zero was not taken, so ask again.
                match cmd {
                    Cmd::ZeroAngle => self.reopen_zeroing(true, false),
                    Cmd::ZeroLength => self.reopen_zeroing(false, true),
                    // Not taken (e.g. command ring full): send it again.
                    Cmd::InhibitStart(_) => self.inhibit_sent = None,
                    _ => {}
                }
            }
            MachineEvent::ShutdownRequested => {
                self.shutdown_requested = true;
                self.push_message("Steuerung wird beendet".to_owned());
            }
            MachineEvent::LinkUp => {
                self.push_message("Steuerung verbunden".to_owned());
                if self.banner.as_ref().is_some_and(|b| b.link) {
                    self.banner = None;
                }
            }
            MachineEvent::LinkDown => {
                let text = "Verbindung zur Steuerung getrennt".to_owned();
                self.push_message(text.clone());
                self.banner = Some(Banner {
                    kind: BannerKind::Error,
                    text,
                    link: true,
                });
                if self.backend != Backend::Mcu {
                    // The local control loop has ended: end the
                    // application. After a requested shutdown (SIGTERM,
                    // see `ShutdownRequested`) with exit code 0; otherwise
                    // (I/O error) with a failure code, so systemd
                    // (Restart=on-failure) starts it again.
                    self.quit = true;
                }
            }
            MachineEvent::Diagnostic(text) => {
                self.push_message(text.clone());
                self.set_banner(BannerKind::Warning, text);
            }
        }
    }

    /// Warnings found while loading the settings (shown at start-up).
    pub fn add_warnings(&mut self, warnings: impl IntoIterator<Item = String>) {
        let mut first = None;
        for w in warnings {
            if first.is_none() {
                first = Some(w.clone());
            }
            self.push_message(w);
        }
        if let Some(w) = first {
            self.set_banner(BannerKind::Warning, w);
        }
    }

    /// Last save error of the persister (`None` = saved fine).
    pub fn set_persist_error(&mut self, error: Option<String>) {
        self.persist_error = error;
    }

    /// Opens the zeroing dialog for the angle and/or the stop again,
    /// merged with a dialog that is already open (the angle always comes
    /// first).
    fn reopen_zeroing(&mut self, angle: bool, length: bool) {
        self.init = match (self.init, angle, length) {
            (current, false, false) => current,
            (None, true, then_length) => Some(InitStep::Angle { then_length }),
            (None, false, true) => Some(InitStep::Length),
            (Some(InitStep::Angle { then_length }), _, l) => Some(InitStep::Angle {
                then_length: then_length || l,
            }),
            (Some(InitStep::Length), true, _) => Some(InitStep::Angle { then_length: true }),
            (Some(InitStep::Length), false, true) => Some(InitStep::Length),
        };
    }

    fn set_banner(&mut self, kind: BannerKind, text: String) {
        self.banner = Some(Banner {
            kind,
            text,
            link: false,
        });
    }

    fn push_message(&mut self, text: String) {
        if self.messages.len() >= MAX_MESSAGES {
            self.messages.pop_front();
        }
        self.messages.push_back(text);
    }

    // ---- view -------------------------------------------------------

    fn start_enabled(&self) -> bool {
        !self.snapshot.phase.is_active() && self.snapshot.link_ok && !self.start_inhibited()
    }

    fn stop_enabled(&self) -> bool {
        self.snapshot.phase.is_active() || self.snapshot.relays != Relays::Off
    }

    /// Target field text.
    pub fn soll_text(&self) -> String {
        if self.typing && self.keypad.target() == EditTarget::Angle {
            format!("{}°", self.keypad.input())
        } else if self.angle_error {
            ERROR_TEXT.to_owned()
        } else {
            SetAngleText(self.set_angle).to_string()
        }
    }

    /// Current angle text.
    pub fn ist_text(&self) -> String {
        AngleText(self.angle_deg).to_string()
    }

    /// Stop position text.
    pub fn anschlag_text(&self) -> String {
        if self.typing && self.keypad.target() == EditTarget::StopPosition {
            self.keypad.input().to_owned()
        } else {
            LengthText {
                length: self.length_shown,
                stop_offset: self.stop_offset,
            }
            .to_string()
        }
    }

    fn status(&self) -> (String, bool) {
        let s = &self.snapshot;
        let mut text = String::new();
        text.push_str(if s.link_ok {
            "Steuerung verbunden"
        } else {
            "Steuerung nicht verbunden"
        });
        text.push_str(if s.angle_zeroed {
            "  |  Winkel genullt"
        } else {
            "  |  Winkel nicht genullt"
        });
        text.push_str(if s.length_zeroed {
            "  |  Anschlag genullt"
        } else {
            "  |  Anschlag nicht genullt"
        });
        if let Some(e) = &self.persist_error {
            let _ = write!(text, "  |  {e}");
        }
        let ok = s.link_ok && s.angle_zeroed && s.length_zeroed && self.persist_error.is_none();
        (text, ok)
    }

    /// Diagnosis panel text.
    pub fn diag_text(&self) -> String {
        let s = &self.snapshot;
        let mut t = String::new();
        let backend = s.backend.unwrap_or(self.backend);
        let _ = writeln!(t, "Backend: {}", backend_name(backend));
        let _ = writeln!(
            t,
            "Verbindung: {}",
            if s.link_ok { "OK" } else { "getrennt" }
        );
        match s.firmware {
            Some((a, b, c)) => {
                let _ = writeln!(t, "Firmware: {a}.{b}.{c}");
            }
            None => {
                let _ = writeln!(t, "Firmware: –");
            }
        }
        let _ = writeln!(
            t,
            "Verlorene Flanken: Winkel {}, Länge {}",
            s.lost_edges_angle, s.lost_edges_length
        );
        let _ = writeln!(t, "Max. Latenz: {} µs", s.max_latency_us);
        let _ = writeln!(
            t,
            "Fern-START: {}  Fern-STOP: {}",
            on_off(s.remote_start),
            on_off(s.remote_stop)
        );
        let _ = writeln!(t, "Start-Sperre: {}", on_off(s.start_inhibited));
        let _ = writeln!(t, "Relais: {}", relays_name(s.relays));
        let _ = writeln!(t, "Phase: {}", phase_name(s.phase));
        if let Some(f) = s.fault {
            let _ = writeln!(t, "Störung: {f}");
        }
        if let Some(e) = &self.persist_error {
            let _ = writeln!(t, "Einstellungen: {e}");
        }
        if !self.messages.is_empty() {
            let _ = writeln!(t, "Meldungen:");
            for m in &self.messages {
                let _ = writeln!(t, "  {m}");
            }
        }
        while t.ends_with('\n') {
            t.pop();
        }
        t
    }

    /// Everything the GUI shows.
    pub fn view(&self) -> View {
        let (banner_kind, banner_text, banner_ack) = match (self.snapshot.fault, &self.banner) {
            (Some(fault), _) => (
                BannerKind::Error,
                format!("Störung: {fault} – bitte quittieren"),
                true,
            ),
            (None, Some(b)) => (b.kind, b.text.clone(), false),
            (None, None) => (BannerKind::None, String::new(), false),
        };
        let (status_text, status_ok) = self.status();
        View {
            soll_text: self.soll_text(),
            ist_text: self.ist_text(),
            anschlag_text: self.anschlag_text(),
            edit_angle: self.keypad.target() == EditTarget::Angle,
            enter_enabled: self.keypad.enter_enabled(),
            start_enabled: self.start_enabled(),
            stop_enabled: self.stop_enabled(),
            selected_stop: self.stop_index,
            banner_kind,
            banner_text,
            banner_ack,
            status_text,
            status_ok,
            page: self.page,
            init_text: self.init.map(InitStep::text),
            diag_text: self.diag_text(),
        }
    }
}

/// Keypad key for a key name of the `.slint` file (`"0"`..`"9"`, `"."`,
/// `"C"`, `"Enter"`).
pub fn key_from_name(name: &str) -> Option<Key> {
    if name == "Enter" {
        return Some(Key::Enter);
    }
    let mut chars = name.chars();
    match (chars.next(), chars.next()) {
        (Some(c), None) => Key::from_char(c),
        _ => None,
    }
}

/// German name of a command (rejection messages).
pub fn cmd_name(cmd: &Cmd) -> &'static str {
    match cmd {
        Cmd::SetParams(_) => "Parameter übernehmen",
        Cmd::SetTarget(_) => "Sollwinkel übernehmen",
        Cmd::Start => "Start",
        Cmd::Stop => "Stop",
        Cmd::ZeroAngle => "Winkel nullen",
        Cmd::ZeroLength => "Anschlag nullen",
        Cmd::Acknowledge => "Quittieren",
        Cmd::InhibitStart(true) => "Start sperren",
        Cmd::InhibitStart(false) => "Start freigeben",
    }
}

/// German description of a backend.
pub fn backend_name(backend: Backend) -> &'static str {
    match backend {
        Backend::Gpio => "gpio (Raspberry Pi GPIO)",
        Backend::Mcu => "mcu (STM32-Steuerung)",
        Backend::Sim => "sim (Simulator)",
    }
}

fn on_off(active: bool) -> &'static str {
    if active { "aktiv" } else { "aus" }
}

fn relays_name(relays: Relays) -> &'static str {
    match relays {
        Relays::Off => "aus",
        Relays::Up => "AUF",
        Relays::Down => "AB",
    }
}

fn phase_name(phase: PhaseKind) -> &'static str {
    match phase {
        PhaseKind::Idle => "bereit",
        PhaseKind::MovingUp => "fährt hoch",
        PhaseKind::Dwell => "verweilt",
        PhaseKind::MovingDown => "fährt zurück",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Settings of `tests/test_gui.py`.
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

    fn model() -> UiModel {
        UiModel::create(settings(), Backend::Sim, false).0
    }

    fn keys(m: &mut UiModel, keys: &[&str]) -> Vec<Effect> {
        let mut all = Vec::new();
        for k in keys {
            all.extend(m.press_key(key_from_name(k).unwrap()));
        }
        all
    }

    /// x4 length counts for `mm` with length_divisor 20.
    fn length_counts(mm: f64) -> i64 {
        (mm * 80.0).round() as i64
    }

    fn snap_length(m: &mut UiModel, mm: f64) {
        let s = Snapshot {
            length: length_counts(mm),
            ..*m.snapshot()
        };
        m.apply_snapshot(&s);
    }

    #[test]
    fn startup_loads_settings_and_shows_texts() {
        let (m, effects) = UiModel::create(settings(), Backend::Sim, false);
        assert_eq!(m.set_angle(), 55.9);
        assert_eq!(m.stop_offset(), 68.0);
        let v = m.view();
        assert_eq!(v.soll_text, "55.9°");
        assert_eq!(v.anschlag_text, "68.0");
        assert_eq!(v.ist_text, "0.0°");
        assert_eq!(v.selected_stop, 1);
        assert!(v.edit_angle);
        assert!(!v.enter_enabled);
        assert_eq!(v.page, Page::Main);
        assert_eq!(v.init_text, None);
        // 55.9° * 10 * 4 = 2236 counts; main page: starts allowed
        assert_eq!(
            effects,
            vec![
                Effect::Cmd(Cmd::SetTarget(2236)),
                Effect::Cmd(Cmd::InhibitStart(false)),
            ]
        );
    }

    #[test]
    fn startup_with_zero_dialogs() {
        let (mut m, _) = UiModel::create(settings(), Backend::Gpio, true);
        assert_eq!(m.view().init_text, Some(INIT_ANGLE_TEXT));
        // keypad and stop buttons are blocked while the dialog is open
        assert!(keys(&mut m, &["9"]).is_empty());
        assert_eq!(m.soll_text(), "55.9°");
        assert!(m.select_stop(2).is_empty());
        assert_eq!(m.init_confirm(), vec![Effect::Cmd(Cmd::ZeroAngle)]);
        assert_eq!(m.view().init_text, Some(INIT_LENGTH_TEXT));
        assert_eq!(m.init_confirm(), vec![Effect::Cmd(Cmd::ZeroLength)]);
        assert_eq!(m.view().init_text, None);
        assert!(m.init_confirm().is_empty());
    }

    #[test]
    fn enter_new_angle_is_saved_and_sent() {
        let mut m = model();
        assert!(keys(&mut m, &["9", "0"]).is_empty());
        assert_eq!(m.soll_text(), "90°");
        assert!(m.view().enter_enabled);
        let e = keys(&mut m, &["Enter"]);
        assert_eq!(
            e,
            vec![
                Effect::Persist(Update::SetAngle(90.0)),
                Effect::Cmd(Cmd::SetTarget(3600)),
            ]
        );
        assert_eq!(m.set_angle(), 90.0);
        assert_eq!(m.soll_text(), "90°");
        assert!(!m.view().enter_enabled);
    }

    #[test]
    fn enter_with_empty_input_does_not_crash() {
        let mut m = model();
        assert!(keys(&mut m, &["Enter"]).is_empty());
        assert_eq!(m.set_angle(), 55.9);
        // Python showed "Error" here, too.
        assert_eq!(m.soll_text(), ERROR_TEXT);
    }

    #[test]
    fn angle_above_max_rejected() {
        let mut m = model();
        assert!(keys(&mut m, &["1", "5", "0", "Enter"]).is_empty());
        assert_eq!(m.set_angle(), 55.9);
        assert_eq!(m.soll_text(), "Error");
        // typing again replaces the error text
        keys(&mut m, &["4"]);
        assert_eq!(m.soll_text(), "4°");
    }

    #[test]
    fn clear_key() {
        let mut m = model();
        keys(&mut m, &["4", "5", "C"]);
        assert_eq!(m.soll_text(), "°");
        assert!(!m.view().enter_enabled);
        // a following Enter is an empty input
        keys(&mut m, &["Enter"]);
        assert_eq!(m.set_angle(), 55.9);
    }

    #[test]
    fn five_c_open_settings_again_and_again() {
        let mut m = model();
        keys(&mut m, &["C", "C", "C", "C"]);
        assert_eq!(m.page(), Page::Main);
        keys(&mut m, &["C"]);
        assert_eq!(m.page(), Page::Settings);
        // keypad is not active on the settings page
        assert!(keys(&mut m, &["9", "Enter"]).is_empty());
        m.settings_done();
        assert_eq!(m.page(), Page::Main);
        assert_eq!(m.soll_text(), "55.9°");
        keys(&mut m, &["C"; 5]);
        assert_eq!(m.page(), Page::Settings);
        m.settings_done();
    }

    #[test]
    fn settings_page_zero_dialogs_are_single() {
        let mut m = model();
        m.open_zero_angle(); // only on the settings page
        assert_eq!(m.init_step(), None);
        keys(&mut m, &["C"; 5]);
        m.open_zero_angle();
        assert_eq!(m.view().init_text, Some(INIT_ANGLE_TEXT));
        m.settings_done(); // ignored while the dialog is open
        assert_eq!(m.page(), Page::Settings);
        assert_eq!(m.init_confirm(), vec![Effect::Cmd(Cmd::ZeroAngle)]);
        assert_eq!(m.init_step(), None);
        assert_eq!(m.page(), Page::Settings);
        m.open_zero_length();
        assert_eq!(m.view().init_text, Some(INIT_LENGTH_TEXT));
        assert_eq!(m.init_confirm(), vec![Effect::Cmd(Cmd::ZeroLength)]);
        assert_eq!(m.init_step(), None);
        m.settings_done();
        assert_eq!(m.page(), Page::Main);
    }

    #[test]
    fn select_stop_button() {
        let mut m = model();
        assert_eq!(
            m.select_stop(3),
            vec![Effect::Persist(Update::StopIndex(3))]
        );
        assert_eq!(m.stop_offset(), 438.0);
        assert_eq!(m.view().selected_stop, 3);
        assert_eq!(m.anschlag_text(), "438.0");
        assert!(m.select_stop(0).is_empty());
        assert!(m.select_stop(5).is_empty());
        assert_eq!(m.view().selected_stop, 3);
        m.select_stop(4);
        assert_eq!(m.stop_offset(), 1138.0);
    }

    #[test]
    fn invalid_stored_stop_index_falls_back_to_one() {
        let mut s = settings();
        s.stop_index = 9;
        let (m, _) = UiModel::create(s, Backend::Sim, false);
        assert_eq!(m.stop_index(), 1);
        assert_eq!(m.stop_offset(), 68.0);
    }

    #[test]
    fn length_encoder_updates_display() {
        let mut m = model();
        snap_length(&mut m, 100.0);
        assert!((m.length_mm() - 100.0).abs() < 1e-9);
        assert_eq!(m.anschlag_text(), "168.0");
    }

    #[test]
    fn slow_approach_ends_on_the_rounded_current_value() {
        // Small steps towards 100 mm, as a slowly moving stop is read
        // between event batches. Python's 0.1 mm filter (relative to the
        // last displayed value) kept 99.94 here and showed "167.9".
        let mut m = model();
        for mm in [99.5, 99.8, 99.9375] {
            snap_length(&mut m, mm);
        }
        assert_eq!(m.anschlag_text(), "167.9");
        snap_length(&mut m, 100.0);
        assert_eq!(m.anschlag_text(), "168.0");
        assert_eq!(m.length_mm(), 100.0);
        // Sub-resolution noise does not change the text (no redraw).
        snap_length(&mut m, 100.0125);
        assert_eq!(m.anschlag_text(), "168.0");
        snap_length(&mut m, 99.9875);
        assert_eq!(m.anschlag_text(), "168.0");
        snap_length(&mut m, 100.0);
        // A manual position is relative to the exact current length.
        m.select_edit(EditTarget::StopPosition);
        keys(&mut m, &["5", "0", "0", "Enter"]);
        assert!((m.stop_offset() - 400.0).abs() < 1e-9);
        assert_eq!(m.anschlag_text(), "500.0");
    }

    #[test]
    fn length_dithering_on_a_rounding_boundary_does_not_toggle_the_text() {
        // x4, divisor 20: one count is 0.0125 mm, so the boundary 100.05 mm
        // falls exactly on count 8004.
        let mut m = model();
        let snap = |m: &mut UiModel, counts: i64| {
            let s = Snapshot {
                length: counts,
                ..*m.snapshot()
            };
            m.apply_snapshot(&s);
            m.anschlag_text()
        };
        let raw = |m: &UiModel, counts: i64| {
            LengthText {
                length: m.params().length_mm(counts),
                stop_offset: m.stop_offset(),
            }
            .to_string()
        };
        // The two counts really are on both sides of the boundary.
        assert_eq!(raw(&m, 8003), "168.0");
        assert_eq!(raw(&m, 8004), "168.1");

        // Approached from below: stays on "168.0".
        assert_eq!(snap(&mut m, 8000), "168.0");
        for _ in 0..5 {
            assert_eq!(snap(&mut m, 8004), "168.0");
            assert_eq!(snap(&mut m, 8003), "168.0");
        }
        // The exact length is still used for computations.
        assert_eq!(snap(&mut m, 8004), "168.0");
        assert!((m.length_mm() - 100.05).abs() < 1e-9);
        // One count past the boundary is still inside the band, two are
        // shown.
        assert_eq!(snap(&mut m, 8005), "168.0");
        assert_eq!(snap(&mut m, 8006), "168.1");

        // Approached from above: stays on "168.1".
        assert_eq!(snap(&mut m, 8010), "168.1");
        for _ in 0..5 {
            assert_eq!(snap(&mut m, 8003), "168.1");
            assert_eq!(snap(&mut m, 8004), "168.1");
        }
        // A real move of a display step is shown at once.
        assert_eq!(snap(&mut m, 8000), "168.0");
        assert_eq!(snap(&mut m, 8008), "168.1");

        // A stop button shows the exact length with the new offset.
        assert_eq!(snap(&mut m, 8003), "168.1");
        m.select_stop(2);
        assert_eq!(m.anschlag_text(), raw(&m, 8003));
    }

    #[test]
    fn angle_display_follows_the_rounded_current_value() {
        let mut m = model();
        let snap = |m: &mut UiModel, counts: i64| {
            let s = Snapshot {
                angle: counts,
                ..*m.snapshot()
            };
            m.apply_snapshot(&s);
        };
        // 40 counts per degree: approaching 90° in single counts.
        snap(&mut m, 3597); // 89.925°
        assert_eq!(m.ist_text(), "89.9°");
        snap(&mut m, 3599); // 89.975°
        assert_eq!(m.ist_text(), "90.0°");
        snap(&mut m, 3600);
        assert_eq!(m.ist_text(), "90.0°");
    }

    #[test]
    fn manual_stop_position_sets_offset() {
        let mut m = model();
        snap_length(&mut m, 100.0);
        m.select_edit(EditTarget::StopPosition);
        assert!(!m.view().edit_angle);
        assert!(keys(&mut m, &["5", "0", "0"]).is_empty());
        assert_eq!(m.anschlag_text(), "500");
        assert_eq!(m.soll_text(), "55.9°");
        assert!(keys(&mut m, &["Enter"]).is_empty());
        assert!((m.stop_offset() - 400.0).abs() < 1e-9);
        assert_eq!(m.anschlag_text(), "500.0");
        // empty input is ignored
        keys(&mut m, &["Enter"]);
        assert!((m.stop_offset() - 400.0).abs() < 1e-9);
        // a stop button restores the stored offset
        m.select_stop(1);
        assert_eq!(m.anschlag_text(), "168.0");
    }

    #[test]
    fn switching_field_drops_half_typed_input() {
        let mut m = model();
        keys(&mut m, &["1", "2"]);
        m.select_edit(EditTarget::StopPosition);
        assert_eq!(m.soll_text(), "55.9°");
        assert_eq!(m.anschlag_text(), "68.0");
        keys(&mut m, &["7"]);
        assert_eq!(m.anschlag_text(), "7");
        m.select_edit(EditTarget::Angle);
        keys(&mut m, &["3", "Enter"]);
        assert_eq!(m.set_angle(), 3.0);
    }

    #[test]
    fn negative_angle_shown_as_zero() {
        let mut m = model();
        m.apply_snapshot(&Snapshot {
            angle: -100, // -2.5°
            ..Snapshot::default()
        });
        assert_eq!(m.ist_text(), "0.0°");
        m.apply_snapshot(&Snapshot {
            angle: 1812,
            ..Snapshot::default()
        });
        assert_eq!(m.ist_text(), "45.3°");
    }

    #[test]
    fn start_stop_enabled_by_phase() {
        let mut m = model();
        // no snapshot yet: not connected
        assert!(!m.view().start_enabled);
        assert!(m.start().is_empty());
        let idle = Snapshot {
            link_ok: true,
            angle_zeroed: true,
            length_zeroed: true,
            ..Snapshot::default()
        };
        m.apply_snapshot(&idle);
        let v = m.view();
        assert!(v.start_enabled);
        assert!(!v.stop_enabled);
        assert!(v.status_ok);
        assert_eq!(m.start(), vec![Effect::Cmd(Cmd::Start)]);
        m.apply_snapshot(&Snapshot {
            phase: PhaseKind::MovingUp,
            relays: Relays::Up,
            ..idle
        });
        let v = m.view();
        assert!(!v.start_enabled);
        assert!(v.stop_enabled);
        assert!(m.start().is_empty());
        assert_eq!(m.stop(), vec![Effect::Cmd(Cmd::Stop)]);
        // Stop is always actionable: idle snapshot (e.g. right after Start,
        // before the next snapshot), settings page, zeroing dialog.
        m.apply_snapshot(&idle);
        assert!(!m.view().stop_enabled, "informational flag only");
        assert_eq!(m.stop(), vec![Effect::Cmd(Cmd::Stop)]);
        keys(&mut m, &["C"; 5]);
        assert_eq!(m.page(), Page::Settings);
        assert_eq!(m.stop(), vec![Effect::Cmd(Cmd::Stop)]);
        m.open_zero_angle();
        assert!(m.init_step().is_some());
        assert_eq!(m.stop(), vec![Effect::Cmd(Cmd::Stop)]);
    }

    fn zeroed_idle() -> Snapshot {
        Snapshot {
            link_ok: true,
            angle_zeroed: true,
            length_zeroed: true,
            ..Snapshot::default()
        }
    }

    #[test]
    fn rejected_zeroing_reopens_the_dialog() {
        // Start-up dialogs confirmed while the mcu link is not up: both
        // zero commands come back rejected.
        let (mut m, _) = UiModel::create(settings(), Backend::Mcu, true);
        assert_eq!(m.init_confirm(), vec![Effect::Cmd(Cmd::ZeroAngle)]);
        assert_eq!(m.init_confirm(), vec![Effect::Cmd(Cmd::ZeroLength)]);
        assert_eq!(m.init_step(), None);
        m.apply_event(MachineEvent::CommandRejected(Cmd::ZeroAngle));
        assert_eq!(m.init_step(), Some(InitStep::Angle { then_length: false }));
        m.apply_event(MachineEvent::CommandRejected(Cmd::ZeroLength));
        assert_eq!(m.init_step(), Some(InitStep::Angle { then_length: true }));
        assert_eq!(m.view().banner_text, "Befehl abgelehnt: Anschlag nullen");
        assert!(!m.view().start_enabled);
        // Second try works: dialog walks through both steps again.
        assert_eq!(m.init_confirm(), vec![Effect::Cmd(Cmd::ZeroAngle)]);
        assert_eq!(m.init_step(), Some(InitStep::Length));
        assert_eq!(m.init_confirm(), vec![Effect::Cmd(Cmd::ZeroLength)]);
        assert_eq!(m.init_step(), None);

        // Rejected ZeroAngle while the length step is already shown.
        let (mut m, _) = UiModel::create(settings(), Backend::Mcu, true);
        m.init_confirm();
        assert_eq!(m.init_step(), Some(InitStep::Length));
        m.apply_event(MachineEvent::CommandRejected(Cmd::ZeroAngle));
        assert_eq!(m.init_step(), Some(InitStep::Angle { then_length: true }));

        // Rejected ZeroLength alone reopens only the stop dialog; other
        // rejections do not open anything.
        let mut m = model();
        m.apply_event(MachineEvent::CommandRejected(Cmd::Acknowledge));
        assert_eq!(m.init_step(), None);
        m.apply_event(MachineEvent::CommandRejected(Cmd::ZeroLength));
        assert_eq!(m.init_step(), Some(InitStep::Length));
    }

    #[test]
    fn start_rejected_as_not_zeroed_opens_the_dialog() {
        let mut m = model();
        m.apply_event(MachineEvent::StartRejected(StartError::TargetOutOfRange));
        assert_eq!(m.init_step(), None);
        m.apply_event(MachineEvent::StartRejected(StartError::NotZeroed));
        assert_eq!(m.init_step(), Some(InitStep::Angle { then_length: false }));
        assert_eq!(m.view().init_text, Some(INIT_ANGLE_TEXT));
        assert_eq!(m.init_confirm(), vec![Effect::Cmd(Cmd::ZeroAngle)]);
        assert_eq!(m.init_step(), None);
    }

    #[test]
    fn lost_zero_reopens_the_dialog() {
        let mut m = model();
        m.apply_snapshot(&zeroed_idle());
        assert_eq!(m.init_step(), None);
        // EncoderFault / MCU restart: the angle is no longer zeroed.
        m.apply_snapshot(&Snapshot {
            angle_zeroed: false,
            ..zeroed_idle()
        });
        assert_eq!(m.init_step(), Some(InitStep::Angle { then_length: false }));
        // Further snapshots without zero do not stack anything.
        m.apply_snapshot(&Snapshot {
            angle_zeroed: false,
            ..zeroed_idle()
        });
        assert_eq!(m.init_step(), Some(InitStep::Angle { then_length: false }));
        assert_eq!(m.init_confirm(), vec![Effect::Cmd(Cmd::ZeroAngle)]);
        m.apply_snapshot(&zeroed_idle());
        assert_eq!(m.init_step(), None);

        // Both axes lost at once (MCU restart): angle, then stop.
        m.apply_snapshot(&Snapshot {
            angle_zeroed: false,
            length_zeroed: false,
            ..zeroed_idle()
        });
        assert_eq!(m.init_step(), Some(InitStep::Angle { then_length: true }));

        // Only the stop lost.
        let mut m = model();
        m.apply_snapshot(&zeroed_idle());
        m.apply_snapshot(&Snapshot {
            length_zeroed: false,
            ..zeroed_idle()
        });
        assert_eq!(m.init_step(), Some(InitStep::Length));

        // Never zeroed (first snapshot): nothing opens by itself.
        let mut m = model();
        m.apply_snapshot(&Snapshot {
            link_ok: true,
            ..Snapshot::default()
        });
        assert_eq!(m.init_step(), None);
    }

    #[test]
    fn banner_for_results_rejections_and_faults() {
        let mut m = model();
        m.apply_event(MachineEvent::Finished(BendResult::Done));
        let v = m.view();
        assert_eq!(v.banner_kind, BannerKind::Info);
        assert_eq!(v.banner_text, "Biegung fertig");
        m.apply_event(MachineEvent::StartRejected(StartError::NotZeroed));
        let v = m.view();
        assert_eq!(v.banner_kind, BannerKind::Warning);
        assert_eq!(v.banner_text, "Start abgelehnt: Winkel nicht genullt");
        m.apply_event(MachineEvent::Finished(BendResult::Stall));
        assert_eq!(
            m.view().banner_text,
            "Biegung abgebrochen: Biegewange bewegt sich nicht"
        );
        m.dismiss_banner();
        assert_eq!(m.view().banner_kind, BannerKind::None);
        m.apply_event(MachineEvent::CommandRejected(Cmd::ZeroAngle));
        assert_eq!(m.view().banner_text, "Befehl abgelehnt: Winkel nullen");

        // a latched fault overrides everything and offers Quittieren
        m.apply_snapshot(&Snapshot {
            fault: Some(BendResult::Overtravel),
            link_ok: true,
            ..Snapshot::default()
        });
        let v = m.view();
        assert_eq!(v.banner_kind, BannerKind::Error);
        assert!(v.banner_ack);
        assert_eq!(
            v.banner_text,
            "Störung: Maximalwinkel überschritten – bitte quittieren"
        );
        m.dismiss_banner();
        assert!(m.view().banner_ack);
        assert_eq!(m.acknowledge(), vec![Effect::Cmd(Cmd::Acknowledge)]);
        m.apply_snapshot(&Snapshot {
            link_ok: true,
            ..Snapshot::default()
        });
        assert_eq!(m.view().banner_kind, BannerKind::None);
    }

    #[test]
    fn link_down_and_up() {
        let mut m = UiModel::create(settings(), Backend::Mcu, false).0;
        m.apply_event(MachineEvent::LinkDown);
        let v = m.view();
        assert_eq!(v.banner_kind, BannerKind::Error);
        assert_eq!(v.banner_text, "Verbindung zur Steuerung getrennt");
        assert!(!m.should_quit(), "mcu reconnects by itself");
        m.dismiss_banner();
        assert_eq!(m.view().banner_kind, BannerKind::Error);
        m.apply_event(MachineEvent::LinkUp);
        assert_eq!(m.view().banner_kind, BannerKind::None);

        let mut local = UiModel::create(settings(), Backend::Gpio, false).0;
        local.apply_event(MachineEvent::LinkUp);
        assert!(!local.should_quit());
        local.apply_event(MachineEvent::LinkDown);
        assert!(local.should_quit());
        assert!(!local.shutdown_requested(), "loop died: failure exit");

        // SIGTERM: the loop announces the shutdown before it ends.
        let mut local = UiModel::create(settings(), Backend::Gpio, false).0;
        local.apply_event(MachineEvent::ShutdownRequested);
        assert!(!local.should_quit());
        local.apply_event(MachineEvent::LinkDown);
        assert!(local.should_quit());
        assert!(local.shutdown_requested());
        assert!(local.messages().any(|m| m == "Steuerung wird beendet"));
    }

    #[test]
    fn diagnostics_are_kept_and_listed() {
        let mut m = model();
        for i in 0..(MAX_MESSAGES + 3) {
            m.apply_event(MachineEvent::Diagnostic(format!("Meldung {i}")));
        }
        assert_eq!(m.messages().count(), MAX_MESSAGES);
        assert_eq!(m.messages().next(), Some("Meldung 3"));
        assert_eq!(
            m.view().banner_text,
            format!("Meldung {}", MAX_MESSAGES + 2)
        );
        m.apply_snapshot(&Snapshot {
            backend: Some(Backend::Mcu),
            link_ok: true,
            firmware: Some((0, 1, 2)),
            lost_edges_angle: 3,
            lost_edges_length: 7,
            max_latency_us: 250,
            remote_stop: true,
            start_inhibited: true,
            relays: Relays::Down,
            phase: PhaseKind::MovingDown,
            ..Snapshot::default()
        });
        let d = m.view().diag_text;
        for part in [
            "Backend: mcu (STM32-Steuerung)",
            "Verbindung: OK",
            "Firmware: 0.1.2",
            "Verlorene Flanken: Winkel 3, Länge 7",
            "Max. Latenz: 250 µs",
            "Fern-START: aus  Fern-STOP: aktiv",
            "Start-Sperre: aktiv",
            "Relais: AB",
            "Phase: fährt zurück",
            "Meldung 10",
        ] {
            assert!(d.contains(part), "{part:?} missing in {d:?}");
        }
        assert!(!d.ends_with('\n'));
    }

    #[test]
    fn warnings_and_persist_errors_are_shown() {
        let mut m = model();
        m.add_warnings(["erste".to_owned(), "zweite".to_owned()]);
        assert_eq!(m.view().banner_text, "erste");
        assert_eq!(m.messages().count(), 2);
        m.set_persist_error(Some("Speichern fehlgeschlagen".to_owned()));
        let v = m.view();
        assert!(v.status_text.contains("Speichern fehlgeschlagen"));
        assert!(!v.status_ok);
        assert!(
            v.diag_text
                .contains("Einstellungen: Speichern fehlgeschlagen")
        );
    }

    #[test]
    fn status_line() {
        let mut m = model();
        let v = m.view();
        assert_eq!(
            v.status_text,
            "Steuerung nicht verbunden  |  Winkel nicht genullt  |  Anschlag nicht genullt"
        );
        assert!(!v.status_ok);
        m.apply_snapshot(&Snapshot {
            link_ok: true,
            angle_zeroed: true,
            ..Snapshot::default()
        });
        assert_eq!(
            m.view().status_text,
            "Steuerung verbunden  |  Winkel genullt  |  Anschlag nicht genullt"
        );
    }

    #[test]
    fn zero_length_shows_zero_at_once() {
        let (mut m, _) = UiModel::create(settings(), Backend::Sim, true);
        snap_length(&mut m, 0.0375);
        assert!((m.length_mm() - 0.0375).abs() < 1e-9);
        m.init_confirm();
        m.init_confirm();
        snap_length(&mut m, 0.0);
        assert_eq!(m.length_mm(), 0.0);
        assert_eq!(m.anschlag_text(), "68.0");
    }

    #[test]
    fn start_inhibit_follows_the_page() {
        let inhibit = |on| Some(Effect::Cmd(Cmd::InhibitStart(on)));
        // Start-up with the zeroing dialogs: inhibited from the start.
        let (mut m, effects) = UiModel::create(settings(), Backend::Sim, true);
        assert_eq!(effects.last(), inhibit(true).as_ref());
        assert!(m.start_inhibited());
        assert_eq!(m.sync_start_inhibit(), None, "sent only on change");
        m.init_confirm();
        assert_eq!(m.sync_start_inhibit(), None, "stop dialog still open");
        m.init_confirm();
        assert_eq!(m.sync_start_inhibit(), inhibit(false));
        assert_eq!(m.sync_start_inhibit(), None);

        m.apply_snapshot(&zeroed_idle());
        assert!(m.view().start_enabled);
        // Settings page: inhibited, Start disabled; Stop still works.
        keys(&mut m, &["C"; 5]);
        assert_eq!(m.sync_start_inhibit(), inhibit(true));
        assert!(!m.view().start_enabled);
        assert!(m.start().is_empty());
        assert_eq!(m.stop(), vec![Effect::Cmd(Cmd::Stop)]);
        // Zeroing dialog on the settings page: stays inhibited.
        m.open_zero_angle();
        assert_eq!(m.sync_start_inhibit(), None);
        m.init_confirm();
        assert_eq!(m.sync_start_inhibit(), None, "still on the settings page");
        m.settings_done();
        assert_eq!(m.sync_start_inhibit(), inhibit(false));
        assert!(m.view().start_enabled);

        // A zeroing dialog that opens by itself (lost zero) inhibits, too.
        m.apply_snapshot(&Snapshot {
            angle_zeroed: false,
            ..zeroed_idle()
        });
        assert!(m.init_step().is_some());
        assert_eq!(m.sync_start_inhibit(), inhibit(true));
        m.init_confirm();
        assert_eq!(m.sync_start_inhibit(), inhibit(false));
        // ... as does a rejected start that reopens it.
        m.apply_event(MachineEvent::StartRejected(StartError::NotZeroed));
        assert_eq!(m.sync_start_inhibit(), inhibit(true));
        m.init_confirm();
        assert_eq!(m.sync_start_inhibit(), inhibit(false));

        // A rejected inhibit command is sent again.
        m.apply_event(MachineEvent::CommandRejected(Cmd::InhibitStart(false)));
        assert_eq!(m.sync_start_inhibit(), inhibit(false));
        assert_eq!(m.sync_start_inhibit(), None);

        // The machine's rejection is shown with its reason.
        m.apply_event(MachineEvent::StartRejected(StartError::Inhibited));
        assert_eq!(
            m.view().banner_text,
            "Start abgelehnt: Einstellungen oder Dialog geöffnet"
        );
        assert_eq!(m.init_step(), None);
    }

    #[test]
    fn key_names() {
        assert_eq!(key_from_name("Enter"), Some(Key::Enter));
        assert_eq!(key_from_name("7"), Some(Key::Digit(7)));
        assert_eq!(key_from_name("."), Some(Key::Point));
        assert_eq!(key_from_name("C"), Some(Key::Clear));
        assert_eq!(key_from_name("77"), None);
        assert_eq!(key_from_name(""), None);
        assert_eq!(key_from_name("x"), None);
    }

    #[test]
    fn names() {
        assert_eq!(cmd_name(&Cmd::Start), "Start");
        assert_eq!(cmd_name(&Cmd::InhibitStart(true)), "Start sperren");
        assert_eq!(cmd_name(&Cmd::InhibitStart(false)), "Start freigeben");
        assert_eq!(backend_name(Backend::Sim), "sim (Simulator)");
        assert_eq!(Page::Settings.code(), 1);
        assert_eq!(BannerKind::Error.code(), 3);
    }
}
