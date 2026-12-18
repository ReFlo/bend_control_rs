//! Test rig: a control loop on a virtual-clock simulator, stepped on the
//! test thread (deterministic).

#![allow(dead_code)]

use bend_api::{Backend, Cmd, MachineParams, PhaseKind, Snapshot};
use bend_core::{BendResult, Settings};
use bend_ctl::sim::{SimClock, SimConfig, SimControl, SimIo};
use bend_ctl::{ControlLoop, CtlConfig, CtlEvent, CtlHandle, Flow};

/// x4 counts per degree with the default divisor.
pub const CPD: i64 = 40;

/// Machine parameters from a minimal `Settings.INI` (all defaults).
pub fn params() -> MachineParams {
    let kv = [
        ("offset_0", "68.0"),
        ("offset_1", "700.0"),
        ("offset_2", "438.0"),
        ("offset_3", "1138.0"),
        ("max_angle", "120"),
    ];
    Settings::load(
        |k| kv.iter().find(|(kk, _)| *kk == k).map(|(_, v)| *v),
        |_| {},
    )
    .expect("valid settings")
    .machine_params()
}

/// Virtual-clock simulator configuration.
pub fn virtual_sim() -> SimConfig {
    SimConfig {
        clock: SimClock::Virtual,
        ..SimConfig::default()
    }
}

/// Control configuration for tests (no supervisor thread).
pub fn ctl_config() -> CtlConfig {
    CtlConfig {
        backend: Backend::Sim,
        supervisor_timeout_us: None,
        ..CtlConfig::default()
    }
}

pub struct Rig {
    pub lp: ControlLoop<SimIo>,
    pub h: CtlHandle,
    pub sim: SimControl,
    pub events: Vec<CtlEvent>,
}

impl Rig {
    pub fn virt() -> Rig {
        Rig::with(params(), virtual_sim())
    }

    pub fn with(params: MachineParams, sim: SimConfig) -> Rig {
        let (io, sim) = SimIo::new(sim);
        let (lp, h) = ControlLoop::new(io, params, ctl_config()).expect("control loop");
        Rig {
            lp,
            h,
            sim,
            events: Vec::new(),
        }
    }

    pub fn step(&mut self) -> Flow {
        let f = self.lp.iterate().expect("iterate");
        self.collect();
        f
    }

    pub fn collect(&mut self) {
        while let Some(e) = self.h.try_event() {
            self.events.push(e);
        }
    }

    pub fn send(&mut self, cmd: Cmd) {
        self.h.send(cmd).expect("command ring full");
    }

    pub fn snap(&self) -> Snapshot {
        self.h.snapshot()
    }

    /// Steps until `pred` holds or `max_us` of simulated time passed.
    pub fn run_until(&mut self, max_us: u64, mut pred: impl FnMut(&Snapshot) -> bool) -> bool {
        let end = self.sim.now_us() + max_us;
        loop {
            if pred(&self.snap()) {
                return true;
            }
            if self.sim.now_us() > end {
                return false;
            }
            self.step();
        }
    }

    /// Zero the angle, set the target in degrees and start.
    pub fn start_bend(&mut self, target_deg: i64) {
        self.send(Cmd::ZeroAngle);
        self.send(Cmd::SetTarget(target_deg * CPD));
        self.send(Cmd::Start);
        self.step();
    }

    /// Last `Finished` result in the events.
    pub fn finished(&self) -> Option<BendResult> {
        self.events.iter().rev().find_map(|e| match e {
            CtlEvent::Finished(r) => Some(*r),
            _ => None,
        })
    }

    /// Runs until a `Finished` event; returns it and the last active
    /// phase seen before.
    pub fn run_to_finish(&mut self, max_us: u64) -> (Option<BendResult>, PhaseKind) {
        let before = self.events.len();
        let end = self.sim.now_us() + max_us;
        let mut last_active = self.snap().phase;
        while self.sim.now_us() <= end {
            let s = self.snap();
            if s.phase.is_active() {
                last_active = s.phase;
            }
            if let Some(r) = self.events[before..].iter().find_map(|e| match e {
                CtlEvent::Finished(r) => Some(*r),
                _ => None,
            }) {
                return (Some(r), last_active);
            }
            self.step();
        }
        (None, last_active)
    }

    pub fn has_event(&self, e: &CtlEvent) -> bool {
        self.events.contains(e)
    }
}
