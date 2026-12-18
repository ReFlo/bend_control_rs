//! Simulator side panel (`--simulate`): operates the simulated machine
//! through [`bend_ctl::sim::SimControl`].

use bend_ctl::Axis;
use bend_ctl::sim::SimControl;

/// Selectable beam speeds in °/s.
pub const BEAM_SPEEDS: [f64; 5] = [5.0, 10.0, 30.0, 60.0, 90.0];
/// Default entry of [`BEAM_SPEEDS`] (30 °/s, the simulator default).
pub const DEFAULT_SPEED_INDEX: usize = 2;
/// Hold time of a simulated remote button press in µs.
pub const REMOTE_PRESS_US: u64 = 50_000;
/// Encoder edges dropped per "lose edges" press (one lost edge is always
/// detected by the quadrature decoder).
pub const LOST_EDGES: u32 = 1;

/// A button of the simulator panel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimAction {
    /// Slower beam.
    SpeedDown,
    /// Faster beam.
    SpeedUp,
    /// Move the length stop by this many mm.
    MoveStop(i32),
    /// Press remote START.
    RemoteStart,
    /// Press remote STOP.
    RemoteStop,
    /// Drop angle encoder edges (undetected by sequence numbers).
    LoseAngleEdges,
    /// Toggle a stuck angle encoder.
    ToggleEncoderStuck,
    /// Toggle a jammed beam.
    ToggleBeamJammed,
    /// Toggle swapped relay wiring.
    ToggleRelaysReversed,
    /// Drop length encoder edges.
    LoseLengthEdges,
}

impl SimAction {
    /// Action for the number used by the `.slint` file.
    pub fn from_code(code: i32) -> Option<SimAction> {
        Some(match code {
            0 => SimAction::SpeedDown,
            1 => SimAction::SpeedUp,
            2 => SimAction::MoveStop(-100),
            3 => SimAction::MoveStop(-10),
            4 => SimAction::MoveStop(10),
            5 => SimAction::MoveStop(100),
            6 => SimAction::RemoteStart,
            7 => SimAction::RemoteStop,
            8 => SimAction::LoseAngleEdges,
            9 => SimAction::ToggleEncoderStuck,
            10 => SimAction::ToggleBeamJammed,
            11 => SimAction::ToggleRelaysReversed,
            12 => SimAction::LoseLengthEdges,
            _ => return None,
        })
    }
}

/// What the panel shows.
#[derive(Debug, Clone, PartialEq)]
pub struct SimView {
    /// Physical beam angle and stop position.
    pub status: String,
    /// Selected beam speed.
    pub speed: String,
    /// Angle encoder stuck.
    pub stuck: bool,
    /// Beam jammed.
    pub jammed: bool,
    /// Relays swapped.
    pub reversed: bool,
}

/// State of the simulator panel.
#[derive(Debug, Clone, PartialEq)]
pub struct SimPanel {
    speed_index: usize,
    stop_target_mm: f64,
    stuck: bool,
    jammed: bool,
    reversed: bool,
}

impl Default for SimPanel {
    fn default() -> Self {
        Self {
            speed_index: DEFAULT_SPEED_INDEX,
            stop_target_mm: 0.0,
            stuck: false,
            jammed: false,
            reversed: false,
        }
    }
}

impl SimPanel {
    /// Beam speed in °/s.
    pub fn speed(&self) -> f64 {
        BEAM_SPEEDS[self.speed_index.min(BEAM_SPEEDS.len() - 1)]
    }

    /// Position the length stop moves to, in mm.
    pub fn stop_target_mm(&self) -> f64 {
        self.stop_target_mm
    }

    /// Carries out `action` on the simulated machine.
    pub fn apply(&mut self, action: SimAction, sim: &SimControl) {
        match action {
            SimAction::SpeedDown => {
                self.speed_index = self.speed_index.saturating_sub(1);
                sim.set_beam_speed(self.speed(), self.speed());
            }
            SimAction::SpeedUp => {
                self.speed_index = (self.speed_index + 1).min(BEAM_SPEEDS.len() - 1);
                sim.set_beam_speed(self.speed(), self.speed());
            }
            SimAction::MoveStop(delta) => {
                self.stop_target_mm += f64::from(delta);
                sim.move_stop_to(self.stop_target_mm);
            }
            SimAction::RemoteStart => sim.press_remote_start(Some(REMOTE_PRESS_US)),
            SimAction::RemoteStop => sim.press_remote_stop(Some(REMOTE_PRESS_US)),
            SimAction::LoseAngleEdges => sim.inject_lost_edges(Axis::Angle, LOST_EDGES, false),
            SimAction::LoseLengthEdges => sim.inject_lost_edges(Axis::Length, LOST_EDGES, false),
            SimAction::ToggleEncoderStuck => {
                self.stuck = !self.stuck;
                sim.set_encoder_stuck(Axis::Angle, self.stuck);
            }
            SimAction::ToggleBeamJammed => {
                self.jammed = !self.jammed;
                sim.set_beam_jammed(self.jammed);
            }
            SimAction::ToggleRelaysReversed => {
                self.reversed = !self.reversed;
                sim.set_relays_reversed(self.reversed);
            }
        }
    }

    /// Panel texts for the current simulator state.
    pub fn view(&self, sim: &SimControl) -> SimView {
        SimView {
            status: format!(
                "Biegewange: {:.1}°\nAnschlag: {:.1} mm (Ziel {:.0} mm)",
                sim.beam_angle_deg(),
                sim.stop_position_mm(),
                self.stop_target_mm
            ),
            speed: format!("Geschwindigkeit Biegewange: {:.0} °/s", self.speed()),
            stuck: self.stuck,
            jammed: self.jammed,
            reversed: self.reversed,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bend_ctl::sim::{SimClock, SimConfig, SimIo};

    fn control() -> (SimIo, SimControl) {
        SimIo::new(SimConfig {
            clock: SimClock::Virtual,
            ..SimConfig::default()
        })
    }

    #[test]
    fn codes_map_to_actions() {
        assert_eq!(SimAction::from_code(0), Some(SimAction::SpeedDown));
        assert_eq!(SimAction::from_code(2), Some(SimAction::MoveStop(-100)));
        assert_eq!(SimAction::from_code(5), Some(SimAction::MoveStop(100)));
        assert_eq!(SimAction::from_code(12), Some(SimAction::LoseLengthEdges));
        assert_eq!(SimAction::from_code(13), None);
        assert_eq!(SimAction::from_code(-1), None);
    }

    #[test]
    fn speed_steps_are_bounded() {
        let (_io, sim) = control();
        let mut p = SimPanel::default();
        assert_eq!(p.speed(), 30.0);
        for _ in 0..10 {
            p.apply(SimAction::SpeedUp, &sim);
        }
        assert_eq!(p.speed(), 90.0);
        for _ in 0..10 {
            p.apply(SimAction::SpeedDown, &sim);
        }
        assert_eq!(p.speed(), 5.0);
        assert_eq!(p.view(&sim).speed, "Geschwindigkeit Biegewange: 5 °/s");
    }

    #[test]
    fn stop_moves_relative_to_target() {
        let (_io, sim) = control();
        let mut p = SimPanel::default();
        p.apply(SimAction::MoveStop(100), &sim);
        p.apply(SimAction::MoveStop(10), &sim);
        p.apply(SimAction::MoveStop(-10), &sim);
        assert_eq!(p.stop_target_mm(), 100.0);
        assert!(p.view(&sim).status.contains("Ziel 100 mm"));
    }

    #[test]
    fn toggles_and_faults() {
        let (_io, sim) = control();
        let mut p = SimPanel::default();
        p.apply(SimAction::ToggleEncoderStuck, &sim);
        p.apply(SimAction::ToggleBeamJammed, &sim);
        p.apply(SimAction::ToggleRelaysReversed, &sim);
        let v = p.view(&sim);
        assert!(v.stuck && v.jammed && v.reversed);
        p.apply(SimAction::ToggleBeamJammed, &sim);
        assert!(!p.view(&sim).jammed);
        // no panics for the momentary actions
        p.apply(SimAction::RemoteStart, &sim);
        p.apply(SimAction::RemoteStop, &sim);
        p.apply(SimAction::LoseAngleEdges, &sim);
        p.apply(SimAction::LoseLengthEdges, &sim);
        assert!(v.status.starts_with("Biegewange: 0.0°"));
    }
}
