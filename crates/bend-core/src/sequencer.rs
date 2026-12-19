//! The bend sequence: move up to the target angle, dwell, move back home.
//!
//! Port of `BendController` from the Python version, rewritten as an
//! event-driven state machine without sleeping or polling: the runtime
//! calls [`BendSequencer::update`] whenever the angle changed and when
//! [`BendSequencer::next_deadline`] is reached, and drives the relays from
//! [`BendSequencer::relays`] after every call. All quantities are integers:
//! angles in x4 encoder counts, time in microseconds of a monotonic clock.
//!
//! Safety properties (all covered by tests):
//!
//! * [`Relays`] cannot express "up and down at the same time".
//! * Every way out of a movement (target reached, stop, fault, timeout)
//!   switches the relays off first, like the `finally` blocks in Python.
//! * Between up and down the relays are off for at least
//!   `max(dwell, reverse_deadtime)`, and `reverse_deadtime` is never below
//!   [`MIN_REVERSE_DEADTIME_US`] (50 ms): [`BendSequencer::set_params`]
//!   refuses smaller values, [`BendSequencer::new`] raises them.
//! * Every change of direction – also across bends, e.g. a new start
//!   right after a stop, fault or `Done` during the down movement – has
//!   the relays off for at least `reverse_deadtime`. A start that comes
//!   too early enters [`Phase::MovingUp`] with the relays still off and
//!   switches UP on once the dead time has passed (see
//!   [`BendSequencer::next_deadline`]). If the time of a switch-off is not
//!   known ([`BendSequencer::stop`] / [`BendSequencer::abort`] take no
//!   time), the dead time counts from the next time passed in, which is
//!   never earlier than the real switch-off.
//! * A start is refused unless the angle axis is zeroed, no fault is
//!   latched, the target is within `0..=max_angle` and the current angle is
//!   plausible.

use core::fmt;

/// State of the two relays. "Both on" does not exist.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Relays {
    /// Both relays off.
    #[default]
    Off,
    /// Bending beam moves up (relay `PIN_UP`).
    Up,
    /// Bending beam moves down (relay `PIN_DOWN`).
    Down,
}

impl Relays {
    /// `(up, down)` output levels.
    pub fn levels(self) -> (bool, bool) {
        match self {
            Relays::Off => (false, false),
            Relays::Up => (true, false),
            Relays::Down => (false, true),
        }
    }
}

/// How a bend ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum BendResult {
    /// Reached the target and returned home.
    Done,
    /// The operator pressed stop.
    Stopped,
    /// The angle did not pass `stall_min` within `stall_timeout` after start.
    Stall,
    /// A movement took longer than `max_move`.
    Timeout,
    /// Encoder steps were lost or the angle is implausible; the angle axis
    /// must be zeroed again.
    EncoderFault,
    /// The angle exceeded `max_angle + overtravel_margin`. Latched.
    Overtravel,
    /// The beam moved against the commanded direction. Latched.
    WrongDirection,
    /// Variant B: heartbeat from the Raspberry Pi missing. Latched.
    LinkLost,
    /// The control loop or a watchdog stalled. Latched.
    Watchdog,
}

impl BendResult {
    /// Results that block further starts until acknowledged.
    pub fn is_latched(self) -> bool {
        matches!(
            self,
            BendResult::Overtravel
                | BendResult::WrongDirection
                | BendResult::LinkLost
                | BendResult::Watchdog
        )
    }

    /// Short German text for the display.
    pub fn text_de(self) -> &'static str {
        match self {
            BendResult::Done => "Fertig",
            BendResult::Stopped => "Gestoppt",
            BendResult::Stall => "Biegewange bewegt sich nicht",
            BendResult::Timeout => "Zeitüberschreitung",
            BendResult::EncoderFault => "Encoderfehler – Winkel neu nullen",
            BendResult::Overtravel => "Maximalwinkel überschritten",
            BendResult::WrongDirection => "Falsche Bewegungsrichtung",
            BendResult::LinkLost => "Verbindung zur Steuerung verloren",
            BendResult::Watchdog => "Watchdog ausgelöst",
        }
    }
}

impl fmt::Display for BendResult {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.text_de())
    }
}

/// Why a start was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum StartError {
    /// A bend is already running (Python ignored the second start, too).
    Busy,
    /// The angle axis has not been zeroed since start-up / the last fault.
    NotZeroed,
    /// A latched fault must be acknowledged first.
    Faulted(BendResult),
    /// Target below 0 or above `max_angle`.
    TargetOutOfRange,
    /// The current angle is outside the plausible range.
    AngleImplausible,
    /// The remote STOP input is held. Reported by the runtimes (control
    /// loop, MCU firmware), not by [`BendSequencer::start`] itself.
    /// Appended last so the wire encoding of the other variants is
    /// unchanged.
    StopActive,
    /// Starts are inhibited because the operator has the settings page or
    /// a zeroing dialog open on the HMI (see `bend_api::Cmd::InhibitStart`;
    /// the start-up fault screen runs without a machine, so there is
    /// nothing to inhibit). Reported by the runtimes, not by
    /// [`BendSequencer::start`]. Never affects STOP or a running bend.
    /// Appended last (wire encoding).
    Inhibited,
}

impl fmt::Display for StartError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            StartError::Busy => f.write_str("Biegung läuft bereits"),
            StartError::NotZeroed => f.write_str("Winkel nicht genullt"),
            StartError::Faulted(r) => write!(f, "Fehler quittieren: {r}"),
            StartError::TargetOutOfRange => f.write_str("Sollwinkel außerhalb des Bereichs"),
            StartError::AngleImplausible => f.write_str("Istwinkel unplausibel"),
            StartError::StopActive => f.write_str("STOPP ist gedrückt"),
            StartError::Inhibited => f.write_str("Einstellungen oder Dialog geöffnet"),
        }
    }
}

/// Hard lower limit for [`SeqParams::reverse_deadtime_us`]: the relays are
/// off for at least this long before every change of direction, whatever
/// the configuration says. [`BendSequencer::set_params`] refuses smaller
/// values and [`BendSequencer::new`] raises them to this limit.
pub const MIN_REVERSE_DEADTIME_US: u64 = 50_000;

/// Parameters of the sequence in counts and µs (see
/// [`crate::Settings::machine_params`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct SeqParams {
    /// Switch off this many counts before the target.
    pub tolerance: i64,
    /// Home is at or below this angle.
    pub home: i64,
    /// Pause at the target.
    pub dwell_us: u64,
    /// Stall check: after this time the angle must be at least `stall_min`.
    pub stall_timeout_us: u64,
    /// See `stall_timeout_us`.
    pub stall_min: i64,
    /// Maximum duration of one movement.
    pub max_move_us: u64,
    /// Minimum time with both relays off before reversing; never less
    /// than [`MIN_REVERSE_DEADTIME_US`].
    pub reverse_deadtime_us: u64,
    /// Largest allowed target.
    pub max_angle: i64,
    /// Overtravel limit above `max_angle`.
    pub overtravel_margin: i64,
    /// Allowed movement against the commanded direction.
    pub wrong_direction_margin: i64,
    /// Angles below this are implausible.
    pub min_plausible: i64,
}

impl SeqParams {
    /// Whether an angle reading is plausible at all.
    pub fn angle_plausible(&self, angle: i64) -> bool {
        angle >= self.min_plausible && angle <= self.max_angle + self.overtravel_margin
    }

    /// Whether the parameters respect the hard safety limits
    /// (currently: `reverse_deadtime_us >= MIN_REVERSE_DEADTIME_US`).
    pub fn is_safe(&self) -> bool {
        self.reverse_deadtime_us >= MIN_REVERSE_DEADTIME_US
    }
}

/// Current phase of the sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum Phase {
    /// No bend running, relays off.
    Idle,
    /// Moving up to `target - tolerance`.
    ///
    /// If `start_us` lies in the future, the relays are still off: the
    /// reverse dead time after a previous down movement has not passed yet.
    MovingUp {
        /// Start time of the movement (relay UP on from this time).
        start_us: u64,
        /// Target angle (without tolerance).
        target: i64,
        /// Largest angle seen in this movement.
        peak: i64,
    },
    /// Relays off at the target.
    Dwell {
        /// End of the pause.
        until_us: u64,
    },
    /// Moving back home.
    MovingDown {
        /// Start time of the movement.
        start_us: u64,
        /// Smallest angle seen in this movement.
        low: i64,
    },
}

impl Phase {
    /// True in every phase except [`Phase::Idle`].
    pub fn is_active(&self) -> bool {
        !matches!(self, Phase::Idle)
    }

    /// Small number for status messages / display.
    pub fn code(&self) -> u8 {
        match self {
            Phase::Idle => 0,
            Phase::MovingUp { .. } => 1,
            Phase::Dwell { .. } => 2,
            Phase::MovingDown { .. } => 3,
        }
    }
}

/// The bend sequence state machine.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BendSequencer {
    params: SeqParams,
    phase: Phase,
    relays: Relays,
    zeroed: bool,
    fault: Option<BendResult>,
    last_result: Option<BendResult>,
    /// Latest time passed to `start`/`update`.
    now_us: u64,
    /// Direction that was switched on last (`Off` = never).
    last_dir: Relays,
    /// When the relays went from `last_dir` to off; `None` while they are
    /// on, or if the switch-off happened without a time (then the next
    /// time passed in is used, which is conservative).
    off_since_us: Option<u64>,
}

impl BendSequencer {
    /// New sequencer: idle, relays off, **not zeroed**.
    ///
    /// A `reverse_deadtime_us` below [`MIN_REVERSE_DEADTIME_US`] is raised
    /// to that limit.
    pub fn new(mut params: SeqParams) -> Self {
        params.reverse_deadtime_us = params.reverse_deadtime_us.max(MIN_REVERSE_DEADTIME_US);
        Self {
            params,
            phase: Phase::Idle,
            relays: Relays::Off,
            zeroed: false,
            fault: None,
            last_result: None,
            now_us: 0,
            last_dir: Relays::Off,
            off_since_us: None,
        }
    }

    /// Parameters in use.
    pub fn params(&self) -> &SeqParams {
        &self.params
    }

    /// Replaces the parameters; refused (returns `false`) while a bend runs
    /// and when the parameters violate a hard safety limit (see
    /// [`SeqParams::is_safe`]).
    pub fn set_params(&mut self, params: SeqParams) -> bool {
        if self.phase.is_active() || !params.is_safe() {
            return false;
        }
        self.params = params;
        true
    }

    /// Relay state to apply to the outputs now.
    pub fn relays(&self) -> Relays {
        self.relays
    }

    /// Current phase.
    pub fn phase(&self) -> Phase {
        self.phase
    }

    /// Whether the angle axis is zeroed.
    pub fn zeroed(&self) -> bool {
        self.zeroed
    }

    /// Latched fault, if any.
    pub fn fault(&self) -> Option<BendResult> {
        self.fault
    }

    /// Result of the last finished bend.
    pub fn last_result(&self) -> Option<BendResult> {
        self.last_result
    }

    /// Marks the angle axis as zeroed (or not). Refused while a bend runs.
    pub fn set_zeroed(&mut self, zeroed: bool) -> bool {
        if self.phase.is_active() {
            return false;
        }
        self.zeroed = zeroed;
        true
    }

    /// Clears a latched fault. Refused while a bend runs.
    pub fn acknowledge(&mut self) -> bool {
        if self.phase.is_active() {
            return false;
        }
        self.fault = None;
        true
    }

    /// Starts a bend to `target` (counts) from the current `angle`.
    ///
    /// On success the relays are already set (up, or still off if the
    /// target is already reached or the reverse dead time after a previous
    /// down movement has not passed yet); the caller applies
    /// [`Self::relays`].
    pub fn start(&mut self, target: i64, angle: i64, now_us: u64) -> Result<(), StartError> {
        if self.phase.is_active() {
            return Err(StartError::Busy);
        }
        if let Some(f) = self.fault {
            return Err(StartError::Faulted(f));
        }
        if !self.zeroed {
            return Err(StartError::NotZeroed);
        }
        if target < 0 || target > self.params.max_angle {
            return Err(StartError::TargetOutOfRange);
        }
        if !self.params.angle_plausible(angle) {
            return Err(StartError::AngleImplausible);
        }
        self.now_us = self.now_us.max(now_us);
        self.note_time(self.now_us);
        // Reverse dead time: UP only once the relays have been off long
        // enough after a down movement.
        let begin = self.earliest(Relays::Up).max(now_us);
        self.phase = Phase::MovingUp {
            start_us: begin,
            target,
            peak: angle,
        };
        if begin <= now_us {
            self.set_relays(Relays::Up);
        }
        self.last_result = None;
        // Handles "target already reached" at once.
        let _ = self.update(angle, now_us);
        Ok(())
    }

    /// Operator stop: relays off at once. Returns `Some(Stopped)` if a bend
    /// was running.
    pub fn stop(&mut self) -> Option<BendResult> {
        if self.phase.is_active() {
            Some(self.finish(BendResult::Stopped, None))
        } else {
            self.switch_off(None);
            None
        }
    }

    /// Aborts for an external reason (encoder fault, link lost, watchdog).
    /// Relays go off; latched reasons block further starts, an encoder
    /// fault requires zeroing again. Works in every phase.
    pub fn abort(&mut self, reason: BendResult) -> BendResult {
        if self.phase.is_active() {
            self.finish(reason, None)
        } else {
            self.switch_off(None);
            self.apply_result_side_effects(reason);
            reason
        }
    }

    /// Feeds the current angle at time `now_us`. Returns the result if the
    /// bend finished in this call.
    pub fn update(&mut self, angle: i64, now_us: u64) -> Option<BendResult> {
        self.now_us = self.now_us.max(now_us);
        self.note_time(self.now_us);
        // A few transitions can happen in one call (e.g. target already
        // reached and zero dwell); bounded to keep the call O(1).
        for _ in 0..4 {
            let p = self.params;
            match self.phase {
                Phase::Idle => {
                    self.switch_off(Some(now_us));
                    return None;
                }
                Phase::MovingUp {
                    start_us,
                    target,
                    peak,
                } => {
                    if angle < p.min_plausible {
                        return Some(self.finish(BendResult::EncoderFault, Some(now_us)));
                    }
                    if angle > p.max_angle + p.overtravel_margin {
                        return Some(self.finish(BendResult::Overtravel, Some(now_us)));
                    }
                    if angle >= target - p.tolerance {
                        self.switch_off(Some(now_us));
                        let pause = p.dwell_us.max(p.reverse_deadtime_us);
                        self.phase = Phase::Dwell {
                            until_us: now_us.saturating_add(pause),
                        };
                        continue;
                    }
                    if now_us < start_us {
                        // Reverse dead time still running: relays stay
                        // off; the movement (and its stall / timeout /
                        // direction checks) begins at `start_us`. The
                        // beam may still coast down, so the reference for
                        // the direction check follows the angle.
                        self.phase = Phase::MovingUp {
                            start_us,
                            target,
                            peak: angle,
                        };
                        self.switch_off(Some(now_us));
                        return None;
                    }
                    let elapsed = now_us.saturating_sub(start_us);
                    if elapsed > p.stall_timeout_us && angle < p.stall_min {
                        return Some(self.finish(BendResult::Stall, Some(now_us)));
                    }
                    if elapsed > p.max_move_us {
                        return Some(self.finish(BendResult::Timeout, Some(now_us)));
                    }
                    let peak = peak.max(angle);
                    if peak - angle > p.wrong_direction_margin {
                        return Some(self.finish(BendResult::WrongDirection, Some(now_us)));
                    }
                    self.phase = Phase::MovingUp {
                        start_us,
                        target,
                        peak,
                    };
                    self.set_relays(Relays::Up);
                    return None;
                }
                Phase::Dwell { until_us } => {
                    if angle < p.min_plausible {
                        return Some(self.finish(BendResult::EncoderFault, Some(now_us)));
                    }
                    if angle > p.max_angle + p.overtravel_margin {
                        return Some(self.finish(BendResult::Overtravel, Some(now_us)));
                    }
                    self.switch_off(Some(now_us));
                    // `until_us` already includes the reverse dead time;
                    // the generic check is kept as a second line of defence.
                    if now_us < until_us.max(self.earliest(Relays::Down)) {
                        return None;
                    }
                    self.phase = Phase::MovingDown {
                        start_us: now_us,
                        low: angle,
                    };
                    self.set_relays(Relays::Down);
                    continue;
                }
                Phase::MovingDown { start_us, low } => {
                    if angle < p.min_plausible {
                        return Some(self.finish(BendResult::EncoderFault, Some(now_us)));
                    }
                    if angle > p.max_angle + p.overtravel_margin {
                        return Some(self.finish(BendResult::Overtravel, Some(now_us)));
                    }
                    if angle <= p.home {
                        return Some(self.finish(BendResult::Done, Some(now_us)));
                    }
                    if now_us.saturating_sub(start_us) > p.max_move_us {
                        return Some(self.finish(BendResult::Timeout, Some(now_us)));
                    }
                    let low = low.min(angle);
                    if angle - low > p.wrong_direction_margin {
                        return Some(self.finish(BendResult::WrongDirection, Some(now_us)));
                    }
                    self.phase = Phase::MovingDown { start_us, low };
                    self.set_relays(Relays::Down);
                    return None;
                }
            }
        }
        None
    }

    /// Time at which [`Self::update`] must be called even if the angle does
    /// not change (stall check, timeouts, end of dwell).
    pub fn next_deadline(&self) -> Option<u64> {
        let p = &self.params;
        match self.phase {
            Phase::Idle => None,
            // Conditions are "elapsed > limit", so the deadline is 1 µs later.
            // Reverse dead time before UP switches on.
            Phase::MovingUp { start_us, .. } if start_us > self.now_us => Some(start_us),
            Phase::MovingUp { start_us, .. } => {
                let stall = start_us
                    .saturating_add(p.stall_timeout_us)
                    .saturating_add(1);
                let timeout = start_us.saturating_add(p.max_move_us).saturating_add(1);
                // Once the stall deadline has been evaluated, the stall
                // condition is re-checked on every angle change only.
                Some(if stall <= self.now_us {
                    timeout
                } else {
                    stall.min(timeout)
                })
            }
            Phase::Dwell { until_us } => Some(until_us.max(self.earliest(Relays::Down))),
            Phase::MovingDown { start_us, .. } => {
                Some(start_us.saturating_add(p.max_move_us).saturating_add(1))
            }
        }
    }

    /// Earliest time at which the relays may switch to `dir` without
    /// violating the reverse dead time (`0` = at once).
    fn earliest(&self, dir: Relays) -> u64 {
        if self.relays == dir {
            return 0;
        }
        if self.relays != Relays::Off {
            // The other direction is on: it has to go off first.
            return u64::MAX;
        }
        if self.last_dir == Relays::Off || self.last_dir == dir {
            return 0;
        }
        match self.off_since_us {
            Some(t) => t.saturating_add(self.params.reverse_deadtime_us),
            // Unknown switch-off time and no time seen since: not yet.
            None => u64::MAX,
        }
    }

    /// Fills in an unknown switch-off time with the first time seen after
    /// it (never earlier than the real switch-off).
    fn note_time(&mut self, now_us: u64) {
        if self.relays == Relays::Off && self.off_since_us.is_none() {
            self.off_since_us = Some(now_us);
        }
    }

    /// Switches a direction on (or keeps it on).
    fn set_relays(&mut self, dir: Relays) {
        debug_assert!(dir != Relays::Off);
        self.relays = dir;
        self.last_dir = dir;
        self.off_since_us = None;
    }

    /// Switches the relays off, remembering when (if known). The latest
    /// time seen is used if it is later (callers passing a time that runs
    /// backwards must not shorten the dead time).
    fn switch_off(&mut self, now_us: Option<u64>) {
        if self.relays != Relays::Off {
            self.relays = Relays::Off;
            self.off_since_us = now_us.map(|t| t.max(self.now_us));
        }
    }

    fn finish(&mut self, result: BendResult, now_us: Option<u64>) -> BendResult {
        self.switch_off(now_us);
        self.phase = Phase::Idle;
        self.last_result = Some(result);
        self.apply_result_side_effects(result);
        result
    }

    fn apply_result_side_effects(&mut self, result: BendResult) {
        if result.is_latched() && self.fault.is_none() {
            self.fault = Some(result);
        }
        if result == BendResult::EncoderFault {
            self.zeroed = false;
        }
    }
}

#[cfg(test)]
mod tests;
