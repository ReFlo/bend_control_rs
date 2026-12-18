//! Simulated machine: [`SimIo`] implements [`Io`] with a physical model of
//! the bending beam and the length stop, and produces real quadrature A/B
//! edges that go through the same decoder path as on the Pi.
//!
//! * **Beam:** moves up/down with configurable speeds while a relay is on,
//!   optionally with first-order inertia (time constant), between a lower
//!   and an upper mechanical limit. It can also be moved "by hand"
//!   ([`SimControl::move_beam_to`]) while both relays are off.
//! * **Length stop:** moves to a position set with
//!   [`SimControl::move_stop_to`] at a configurable speed (the GUI's
//!   simulator panel).
//! * **Remote inputs:** [`SimControl::press_remote_start`] /
//!   [`SimControl::press_remote_stop`], optionally released after a given
//!   time (glitch tests).
//! * **Faults:** dropped encoder edges (with or without a reported
//!   sequence gap), stuck encoder, jammed beam, reversed relay wiring, a
//!   frozen control thread (supervisor tests).
//!
//! Two clocks ([`SimClock`]):
//!
//! * **Real time:** `wait` sleeps; for the HMI's `--simulate` mode.
//! * **Virtual:** `wait` advances the simulated time instantly to the next
//!   encoder edge or deadline, so a 30 s bend takes milliseconds in a test.
//!   When nothing moves and no control deadline is pending, it blocks in
//!   real time until it is woken (command, [`SimControl`] call) or the
//!   tick elapses, so an idle simulator does not burn CPU.
//!
//! Positions are kept in micro-counts (10⁻⁶ encoder counts) and velocities
//! in counts per second (= micro-counts per µs), so every encoder edge is
//! generated at an exact time without floating-point drift.

use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::thread;
use std::time::{Duration, Instant};

use bend_api::{Backend, MachineParams};
use bend_core::Relays;
use bend_core::quad::{Line, levels_for_position};
use bend_core::units::{DEFAULT_ANGLE_DIVISOR, DEFAULT_LENGTH_DIVISOR, EDGES_PER_CYCLE};

use crate::ctl::CtlConfig;
use crate::io::{
    Axis, EventKind, InputEvent, InputLevels, Io, IoError, RelayKill, WaitUntil, Waker,
};
use crate::machine::{ControlMachine, SpawnError};

/// Micro-counts per encoder count.
const MICRO: i64 = 1_000_000;
/// Both clocks start here (`0` means "unknown timestamp").
const EPOCH_US: u64 = 1_000_000;
/// Capacity of the queue for injected events (remote inputs, shutdown).
const PENDING: usize = 16;
/// Integration step while the beam velocity changes (inertia).
const INERTIA_STEP_US: u64 = 1_000;
/// Real-time mode: longest sleep while something moves.
const REAL_POLL_US: u64 = 1_000;
/// Positions far outside any real travel (length stop has no limits).
const FAR: i64 = i64::MAX / 4;

/// Clock of the simulator.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SimClock {
    /// Simulated time advances instantly to the next event (tests).
    Virtual,
    /// Simulated time is real time (HMI `--simulate`).
    RealTime,
}

/// Physical parameters of the simulated machine.
#[derive(Debug, Clone, PartialEq)]
pub struct SimConfig {
    /// Clock.
    pub clock: SimClock,
    /// x1 angle encoder counts per degree (as in `Settings.INI`).
    pub angle_divisor: f64,
    /// x1 length encoder counts per mm (as in `Settings.INI`).
    pub length_divisor: f64,
    /// Beam speed upwards in °/s.
    pub up_speed_deg_s: f64,
    /// Beam speed downwards in °/s.
    pub down_speed_deg_s: f64,
    /// Inertia time constant in s (`0` = speed follows the relays at once).
    pub inertia_tau_s: f64,
    /// Lower mechanical limit of the beam in °.
    pub beam_min_deg: f64,
    /// Upper mechanical limit of the beam in °.
    pub beam_max_deg: f64,
    /// Initial beam angle in °.
    pub start_angle_deg: f64,
    /// Speed of the length stop in mm/s.
    pub stop_speed_mm_s: f64,
    /// Initial position of the length stop in mm.
    pub start_length_mm: f64,
    /// The angle encoder is mounted the other way round.
    pub angle_encoder_reversed: bool,
    /// The length encoder is mounted the other way round.
    pub length_encoder_reversed: bool,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            clock: SimClock::RealTime,
            angle_divisor: DEFAULT_ANGLE_DIVISOR,
            length_divisor: DEFAULT_LENGTH_DIVISOR,
            up_speed_deg_s: 30.0,
            down_speed_deg_s: 30.0,
            inertia_tau_s: 0.0,
            beam_min_deg: -5.0,
            beam_max_deg: 140.0,
            start_angle_deg: 0.0,
            stop_speed_mm_s: 100.0,
            start_length_mm: 0.0,
            angle_encoder_reversed: false,
            length_encoder_reversed: false,
        }
    }
}

impl SimConfig {
    /// Defaults with the scaling of `params` and the given clock.
    pub fn for_params(params: &MachineParams, clock: SimClock) -> Self {
        Self {
            clock,
            angle_divisor: params.angle_divisor,
            length_divisor: params.length_divisor,
            ..Self::default()
        }
    }

    /// x4 counts per degree.
    pub fn angle_counts_per_deg(&self) -> f64 {
        counts_per_unit(self.angle_divisor, DEFAULT_ANGLE_DIVISOR)
    }

    /// x4 counts per mm.
    pub fn length_counts_per_mm(&self) -> f64 {
        counts_per_unit(self.length_divisor, DEFAULT_LENGTH_DIVISOR)
    }
}

fn counts_per_unit(divisor: f64, default: f64) -> f64 {
    let d = if divisor.is_finite() && divisor != 0.0 {
        divisor.abs()
    } else {
        default
    };
    d * EDGES_PER_CYCLE
}

/// Converts to micro-counts, saturating.
fn micro(units: f64, counts_per_unit: f64) -> i64 {
    let v = (units * counts_per_unit * MICRO as f64).round();
    if v.is_nan() {
        0
    } else {
        v.clamp(-(FAR as f64), FAR as f64) as i64
    }
}

/// Time in µs (at least 1) to travel `dist` micro-counts at `speed`.
fn travel_us(dist: f64, speed: f64) -> u64 {
    let t = (dist / speed).ceil();
    if t.is_finite() && t >= 1.0 {
        t.min(1e15) as u64
    } else {
        1
    }
}

/// Time until the next encoder count change when moving at `v` within
/// `lo..=hi` (micro-counts), or `None` if the axis does not move.
fn next_change_us(x: i64, v: f64, lo: i64, hi: i64) -> Option<u64> {
    if v > 0.0 && x < hi {
        let b = (x.div_euclid(MICRO).saturating_add(1).saturating_mul(MICRO)).min(hi);
        Some(travel_us((b - x) as f64, v))
    } else if v < 0.0 && x > lo {
        let b = (x.div_euclid(MICRO).saturating_mul(MICRO) - 1).max(lo);
        Some(travel_us((x - b) as f64, -v))
    } else {
        None
    }
}

/// Position after `dt` µs at `v`, limited to `lo..=hi` in the direction of
/// motion.
fn moved(x: i64, v: f64, dt: u64, lo: i64, hi: i64) -> i64 {
    let dx = (v * dt as f64).round();
    let dx = if dx.is_finite() {
        dx.clamp(-(FAR as f64), FAR as f64) as i64
    } else {
        0
    };
    if v > 0.0 && x < hi {
        x.saturating_add(dx).min(hi)
    } else if v < 0.0 && x > lo {
        x.saturating_add(dx).max(lo)
    } else {
        x
    }
}

/// One encoder axis: physical position plus the state of its two lines.
#[derive(Debug, Clone)]
struct EncSim {
    /// Physical position in micro-counts.
    x: i64,
    /// Velocity in counts/s.
    v: f64,
    /// Encoder position currently present on the lines.
    lines: i64,
    reversed: bool,
    stuck: bool,
    drop_left: u32,
    report_gap: bool,
    gap_pending: bool,
}

impl EncSim {
    fn new(x: i64, reversed: bool) -> Self {
        let mut e = Self {
            x,
            v: 0.0,
            lines: 0,
            reversed,
            stuck: false,
            drop_left: 0,
            report_gap: false,
            gap_pending: false,
        };
        e.lines = e.encoder_position();
        e
    }

    fn encoder_position(&self) -> i64 {
        let p = self.x.div_euclid(MICRO);
        if self.reversed { -p } else { p }
    }

    fn levels(&self) -> (bool, bool) {
        levels_for_position(self.lines)
    }

    /// Brings the lines to the physical position, one edge per count.
    fn sync(&mut self, axis: Axis, t: u64, buf: &mut [InputEvent], n: &mut usize) {
        if self.stuck {
            return;
        }
        let target = self.encoder_position();
        while self.lines != target {
            let next = self.lines + (target - self.lines).signum();
            let (oa, _) = levels_for_position(self.lines);
            let (na, nb) = levels_for_position(next);
            self.lines = next;
            let (line, level) = if oa != na {
                (Line::A, na)
            } else {
                (Line::B, nb)
            };
            self.emit(axis, line, level, t, buf, n);
        }
    }

    fn emit(
        &mut self,
        axis: Axis,
        line: Line,
        level: bool,
        t: u64,
        buf: &mut [InputEvent],
        n: &mut usize,
    ) {
        if self.drop_left > 0 {
            self.drop_left -= 1;
            if self.report_gap {
                self.gap_pending = true;
            }
            return;
        }
        let Some(slot) = buf.get_mut(*n) else {
            // Like a kernel FIFO overflow: the next event reports the gap.
            self.gap_pending = true;
            return;
        };
        let gap = std::mem::take(&mut self.gap_pending);
        *slot = InputEvent {
            t_us: t,
            kind: EventKind::Encoder {
                axis,
                line,
                level,
                gap,
            },
        };
        *n += 1;
    }
}

#[derive(Debug)]
struct SimState {
    real: bool,
    epoch: Instant,
    /// Simulated time up to which the physics has been computed.
    t_phys: u64,
    cpd: f64,
    cpmm: f64,
    tau_s: f64,
    beam: EncSim,
    len: EncSim,
    len_target: i64,
    beam_lo: i64,
    beam_hi: i64,
    up_v: f64,
    down_v: f64,
    stop_v: f64,
    relays: Relays,
    relays_reversed: bool,
    jammed: bool,
    manual_target: Option<i64>,
    remote_start: bool,
    remote_stop: bool,
    start_release: Option<u64>,
    stop_release: Option<u64>,
    pending: [InputEvent; PENDING],
    pending_len: usize,
    wake: bool,
    freeze: Duration,
    kills: u32,
    relay_writes: u64,
}

impl SimState {
    fn new(cfg: &SimConfig) -> Self {
        let cpd = cfg.angle_counts_per_deg();
        let cpmm = cfg.length_counts_per_mm();
        let len_x = micro(cfg.start_length_mm, cpmm);
        Self {
            real: cfg.clock == SimClock::RealTime,
            epoch: Instant::now(),
            t_phys: EPOCH_US,
            cpd,
            cpmm,
            tau_s: cfg.inertia_tau_s.max(0.0),
            beam: EncSim::new(micro(cfg.start_angle_deg, cpd), cfg.angle_encoder_reversed),
            len: EncSim::new(len_x, cfg.length_encoder_reversed),
            len_target: len_x,
            beam_lo: micro(cfg.beam_min_deg, cpd),
            beam_hi: micro(cfg.beam_max_deg, cpd),
            up_v: (cfg.up_speed_deg_s * cpd).abs(),
            down_v: (cfg.down_speed_deg_s * cpd).abs(),
            stop_v: (cfg.stop_speed_mm_s * cpmm).abs(),
            relays: Relays::Off,
            relays_reversed: false,
            jammed: false,
            manual_target: None,
            remote_start: false,
            remote_stop: false,
            start_release: None,
            stop_release: None,
            pending: [InputEvent::default(); PENDING],
            pending_len: 0,
            wake: false,
            freeze: Duration::ZERO,
            kills: 0,
            relay_writes: 0,
        }
    }

    fn now(&self) -> u64 {
        if self.real {
            let us = u64::try_from(self.epoch.elapsed().as_micros()).unwrap_or(u64::MAX / 2);
            EPOCH_US.saturating_add(us)
        } else {
            self.t_phys
        }
    }

    /// Target velocity and travel limits of the beam.
    fn beam_drive(&self) -> (f64, i64, i64) {
        let (lo, hi) = (self.beam_lo, self.beam_hi);
        if self.jammed {
            return (0.0, lo, hi);
        }
        let r = match (self.relays, self.relays_reversed) {
            (Relays::Up, true) => Relays::Down,
            (Relays::Down, true) => Relays::Up,
            (r, _) => r,
        };
        match r {
            Relays::Up => (self.up_v, lo, hi),
            Relays::Down => (-self.down_v, lo, hi),
            Relays::Off => match self.manual_target {
                Some(m) if m > self.beam.x => (self.up_v, lo, m.min(hi)),
                Some(m) if m < self.beam.x => (-self.down_v, m.max(lo), hi),
                _ => (0.0, lo, hi),
            },
        }
    }

    fn len_drive(&self) -> (f64, i64, i64) {
        if self.len_target > self.len.x {
            (self.stop_v, -FAR, self.len_target)
        } else if self.len_target < self.len.x {
            (-self.stop_v, self.len_target, FAR)
        } else {
            (0.0, -FAR, FAR)
        }
    }

    fn at_rest(&self) -> bool {
        let (vt, lo, hi) = self.beam_drive();
        let beam_v = if self.tau_s > 0.0 { self.beam.v } else { vt };
        let beam_still = next_change_us(self.beam.x, beam_v, lo, hi).is_none()
            && (self.tau_s <= 0.0 || self.beam.v == vt);
        let (lv, llo, lhi) = self.len_drive();
        beam_still
            && next_change_us(self.len.x, lv, llo, lhi).is_none()
            && self.start_release.is_none()
            && self.stop_release.is_none()
    }

    /// Computes the physics up to `limit`, writing encoder edges to `buf`
    /// from index `*n`. Stops early after the first edge
    /// (`stop_after_first`) or when `buf` is nearly full.
    fn advance(
        &mut self,
        limit: u64,
        buf: &mut [InputEvent],
        n: &mut usize,
        stop_after_first: bool,
    ) {
        let n0 = *n;
        let headroom = buf.len().saturating_sub(4).max(1);
        while self.t_phys < limit {
            if (stop_after_first && *n > n0) || *n >= headroom {
                break;
            }
            let t = self.t_phys;
            let mut end = limit;
            for r in [self.start_release, self.stop_release]
                .into_iter()
                .flatten()
            {
                if r > t {
                    end = end.min(r);
                }
            }
            let (vt, blo, bhi) = self.beam_drive();
            let inertia = self.tau_s > 0.0 && !self.jammed;
            if !inertia {
                self.beam.v = vt;
            } else if self.beam.v != vt {
                end = end.min(t.saturating_add(INERTIA_STEP_US));
            }
            if let Some(dt) = next_change_us(self.beam.x, self.beam.v, blo, bhi) {
                end = end.min(t.saturating_add(dt));
            }
            let (lv, llo, lhi) = self.len_drive();
            self.len.v = lv;
            if let Some(dt) = next_change_us(self.len.x, lv, llo, lhi) {
                end = end.min(t.saturating_add(dt));
            }
            let dt = end.saturating_sub(t).max(1);
            self.beam.x = moved(self.beam.x, self.beam.v, dt, blo, bhi);
            if inertia {
                let at_limit = (self.beam.x >= bhi && self.beam.v > 0.0)
                    || (self.beam.x <= blo && self.beam.v < 0.0);
                if at_limit {
                    self.beam.v = 0.0;
                } else {
                    let k = (-(dt as f64) / 1e6 / self.tau_s).exp();
                    self.beam.v = vt + (self.beam.v - vt) * k;
                    if (self.beam.v - vt).abs() < 0.5 {
                        self.beam.v = vt;
                    }
                }
            }
            self.len.x = moved(self.len.x, lv, dt, llo, lhi);
            self.t_phys = t.saturating_add(dt);
            let now = self.t_phys;
            if self.start_release.is_some_and(|r| r <= now) {
                self.start_release = None;
                self.remote_start = false;
            }
            if self.stop_release.is_some_and(|r| r <= now) {
                self.stop_release = None;
                self.remote_stop = false;
            }
            self.beam.sync(Axis::Angle, now, buf, n);
            self.len.sync(Axis::Length, now, buf, n);
        }
    }

    fn push_pending(&mut self, ev: InputEvent) {
        if let Some(slot) = self.pending.get_mut(self.pending_len) {
            *slot = ev;
            self.pending_len += 1;
        }
    }

    fn drain_pending(&mut self, buf: &mut [InputEvent], n: &mut usize) {
        let k = self.pending_len.min(buf.len().saturating_sub(*n));
        buf[*n..*n + k].copy_from_slice(&self.pending[..k]);
        self.pending.copy_within(k..self.pending_len, 0);
        self.pending_len -= k;
        *n += k;
    }

    fn input_active(level: bool, release: Option<u64>, now: u64) -> bool {
        level && release.is_none_or(|r| now < r)
    }

    fn enc(&mut self, axis: Axis) -> &mut EncSim {
        match axis {
            Axis::Angle => &mut self.beam,
            Axis::Length => &mut self.len,
        }
    }
}

#[derive(Debug)]
struct SimShared {
    state: Mutex<SimState>,
    cv: Condvar,
}

impl SimShared {
    fn lock(&self) -> MutexGuard<'_, SimState> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Modifies the state and wakes a waiting `wait`.
    fn with<R>(&self, f: impl FnOnce(&mut SimState) -> R) -> R {
        let r = f(&mut self.lock());
        self.cv.notify_all();
        r
    }
}

/// The simulated machine as seen by the control loop.
#[derive(Debug)]
pub struct SimIo {
    shared: Arc<SimShared>,
}

impl SimIo {
    /// Creates the simulator and its control handle.
    pub fn new(cfg: SimConfig) -> (SimIo, SimControl) {
        let shared = Arc::new(SimShared {
            state: Mutex::new(SimState::new(&cfg)),
            cv: Condvar::new(),
        });
        (
            SimIo {
                shared: Arc::clone(&shared),
            },
            SimControl { shared },
        )
    }
}

/// [`Waker`] of the simulator.
#[derive(Debug, Clone)]
pub struct SimWaker(Arc<SimShared>);

impl Waker for SimWaker {
    fn wake(&self) {
        self.0.with(|st| st.wake = true);
    }
}

/// [`RelayKill`] of the simulator (counts its invocations).
#[derive(Debug, Clone)]
pub struct SimKill(Arc<SimShared>);

impl RelayKill for SimKill {
    fn relays_off(&self) {
        self.0.with(|st| {
            st.relays = Relays::Off;
            st.kills = st.kills.saturating_add(1);
        });
    }
}

fn duration_us(us: u64) -> Duration {
    Duration::from_micros(us)
}

impl Io for SimIo {
    type Waker = SimWaker;
    type Kill = SimKill;

    fn now_us(&self) -> u64 {
        self.shared.lock().now()
    }

    fn set_relays(&mut self, relays: Relays) -> Result<(), IoError> {
        let mut st = self.shared.lock();
        st.relays = relays;
        st.relay_writes = st.relay_writes.saturating_add(1);
        Ok(())
    }

    fn wait(&mut self, until: WaitUntil, buf: &mut [InputEvent]) -> Result<usize, IoError> {
        let freeze = std::mem::take(&mut self.shared.lock().freeze);
        if !freeze.is_zero() {
            thread::sleep(freeze);
        }
        let target = until.earliest();
        let mut st = self.shared.lock();
        loop {
            let now = st.now();
            let mut n = 0;
            if st.real {
                st.advance(now, buf, &mut n, false);
            }
            st.drain_pending(buf, &mut n);
            if st.wake
                && let Some(slot) = buf.get_mut(n)
            {
                st.wake = false;
                *slot = InputEvent {
                    t_us: 0,
                    kind: EventKind::Wake,
                };
                n += 1;
            }
            if n > 0 {
                return Ok(n);
            }
            if now >= target {
                return Ok(0);
            }
            if st.real {
                let mut dur = target - now;
                if !st.at_rest() {
                    dur = dur.min(REAL_POLL_US);
                }
                st = self
                    .shared
                    .cv
                    .wait_timeout(st, duration_us(dur))
                    .unwrap_or_else(PoisonError::into_inner)
                    .0;
            } else if until.deadline.is_none() && st.at_rest() {
                // Idle: wait in real time for a command or SimControl call.
                let (g, res) = self
                    .shared
                    .cv
                    .wait_timeout(st, duration_us(target - now))
                    .unwrap_or_else(PoisonError::into_inner);
                st = g;
                if res.timed_out() && !st.wake && st.pending_len == 0 && st.at_rest() {
                    st.advance(target, buf, &mut n, true);
                }
            } else {
                st.advance(target, buf, &mut n, true);
                if n > 0 {
                    return Ok(n);
                }
            }
        }
    }

    fn read_levels(&mut self) -> Result<InputLevels, IoError> {
        let st = self.shared.lock();
        let now = st.now();
        Ok(InputLevels {
            angle: st.beam.levels(),
            length: st.len.levels(),
            remote_start: SimState::input_active(st.remote_start, st.start_release, now),
            remote_stop: SimState::input_active(st.remote_stop, st.stop_release, now),
        })
    }

    fn waker(&self) -> Result<SimWaker, IoError> {
        Ok(SimWaker(Arc::clone(&self.shared)))
    }

    fn relay_kill(&self) -> Result<SimKill, IoError> {
        Ok(SimKill(Arc::clone(&self.shared)))
    }
}

/// Handle to operate the simulated machine (GUI simulator panel, tests).
/// Cheap to clone; usable from any thread.
#[derive(Debug, Clone)]
pub struct SimControl {
    shared: Arc<SimShared>,
}

impl SimControl {
    /// Current simulated time in µs (same clock as [`Io::now_us`]).
    pub fn now_us(&self) -> u64 {
        self.shared.lock().now()
    }

    /// Relay outputs as currently driven.
    pub fn relays(&self) -> Relays {
        self.shared.lock().relays
    }

    /// How often the independent kill path switched the relays off.
    pub fn relay_kills(&self) -> u32 {
        self.shared.lock().kills
    }

    /// Number of relay writes by the control loop.
    pub fn relay_writes(&self) -> u64 {
        self.shared.lock().relay_writes
    }

    /// Physical beam angle in degrees (independent of zeroing).
    pub fn beam_angle_deg(&self) -> f64 {
        let st = self.shared.lock();
        st.beam.x as f64 / MICRO as f64 / st.cpd
    }

    /// Physical position of the length stop in mm.
    pub fn stop_position_mm(&self) -> f64 {
        let st = self.shared.lock();
        st.len.x as f64 / MICRO as f64 / st.cpmm
    }

    /// Moves the length stop to `mm` (at the configured stop speed).
    pub fn move_stop_to(&self, mm: f64) {
        self.shared.with(|st| st.len_target = micro(mm, st.cpmm));
    }

    /// Speed of the length stop in mm/s.
    pub fn set_stop_speed(&self, mm_s: f64) {
        self.shared.with(|st| st.stop_v = (mm_s * st.cpmm).abs());
    }

    /// Beam speeds in °/s.
    pub fn set_beam_speed(&self, up_deg_s: f64, down_deg_s: f64) {
        self.shared.with(|st| {
            st.up_v = (up_deg_s * st.cpd).abs();
            st.down_v = (down_deg_s * st.cpd).abs();
        });
    }

    /// Inertia time constant in s (`0` = none).
    pub fn set_inertia(&self, tau_s: f64) {
        self.shared.with(|st| st.tau_s = tau_s.max(0.0));
    }

    /// Moves the beam by hand to `deg` while both relays are off
    /// (`None` = leave it where it is).
    pub fn move_beam_to(&self, deg: Option<f64>) {
        self.shared
            .with(|st| st.manual_target = deg.map(|d| micro(d, st.cpd)));
    }

    /// Activates remote START (one falling edge), released again after
    /// `hold_us` µs of simulated time (`None` = held until
    /// [`Self::release_remote_start`]).
    pub fn press_remote_start(&self, hold_us: Option<u64>) {
        self.shared.with(|st| {
            let now = st.now();
            if !SimState::input_active(st.remote_start, st.start_release, now) {
                st.push_pending(InputEvent {
                    t_us: now,
                    kind: EventKind::RemoteStart,
                });
            }
            st.remote_start = true;
            st.start_release = hold_us.map(|h| now.saturating_add(h));
        });
    }

    /// Releases remote START.
    pub fn release_remote_start(&self) {
        self.shared.with(|st| {
            st.remote_start = false;
            st.start_release = None;
        });
    }

    /// Activates remote STOP (one falling edge), released after `hold_us`
    /// µs (`None` = held until [`Self::release_remote_stop`]).
    pub fn press_remote_stop(&self, hold_us: Option<u64>) {
        self.shared.with(|st| {
            let now = st.now();
            if !SimState::input_active(st.remote_stop, st.stop_release, now) {
                st.push_pending(InputEvent {
                    t_us: now,
                    kind: EventKind::RemoteStop,
                });
            }
            st.remote_stop = true;
            st.stop_release = hold_us.map(|h| now.saturating_add(h));
        });
    }

    /// Releases remote STOP.
    pub fn release_remote_stop(&self) {
        self.shared.with(|st| {
            st.remote_stop = false;
            st.stop_release = None;
        });
    }

    /// The next `count` edges of `axis` are lost. With `report_gap` the
    /// next delivered edge carries the sequence-gap flag (kernel FIFO
    /// overflow); without it the loss must be detected by the decoder.
    pub fn inject_lost_edges(&self, axis: Axis, count: u32, report_gap: bool) {
        self.shared.with(|st| {
            let e = st.enc(axis);
            e.drop_left = e.drop_left.saturating_add(count);
            e.report_gap = report_gap;
        });
    }

    /// Freezes the encoder lines of `axis` (broken cable / stuck disc).
    /// When released, the lines jump to the real position.
    pub fn set_encoder_stuck(&self, axis: Axis, stuck: bool) {
        self.shared.with(|st| {
            let now = st.now();
            let e = st.enc(axis);
            let was_stuck = e.stuck;
            e.stuck = stuck;
            if was_stuck && !stuck {
                let (oa, ob) = levels_for_position(e.lines);
                e.lines = e.encoder_position();
                let (na, nb) = levels_for_position(e.lines);
                let mut edges = [None, None];
                if oa != na {
                    edges[0] = Some((Line::A, na));
                }
                if ob != nb {
                    edges[1] = Some((Line::B, nb));
                }
                for (line, level) in edges.into_iter().flatten() {
                    st.push_pending(InputEvent {
                        t_us: now,
                        kind: EventKind::Encoder {
                            axis,
                            line,
                            level,
                            gap: false,
                        },
                    });
                }
            }
        });
    }

    /// Swaps the UP and DOWN relay wiring.
    pub fn set_relays_reversed(&self, reversed: bool) {
        self.shared.with(|st| st.relays_reversed = reversed);
    }

    /// Blocks the beam mechanically.
    pub fn set_beam_jammed(&self, jammed: bool) {
        self.shared.with(|st| st.jammed = jammed);
    }

    /// The control thread hangs for `d` (real time) in its next `wait`.
    pub fn freeze(&self, d: Duration) {
        self.shared.with(|st| st.freeze = d);
    }

    /// Delivers a shutdown event (like SIGTERM on the Pi).
    pub fn signal_shutdown(&self) {
        self.shared.with(|st| {
            let now = st.now();
            st.push_pending(InputEvent {
                t_us: now,
                kind: EventKind::Shutdown,
            });
        });
    }
}

/// Starts a real-time simulated machine with default physics and the
/// default control configuration (backend `sim`).
pub fn spawn_sim(params: MachineParams) -> Result<(ControlMachine, SimControl), SpawnError> {
    spawn_sim_with(
        params,
        SimConfig::for_params(&params, SimClock::RealTime),
        CtlConfig {
            backend: Backend::Sim,
            ..CtlConfig::default()
        },
    )
}

/// Starts a simulated machine with explicit physics and control
/// configuration.
pub fn spawn_sim_with(
    params: MachineParams,
    sim: SimConfig,
    ctl: CtlConfig,
) -> Result<(ControlMachine, SimControl), SpawnError> {
    let (io, control) = SimIo::new(sim);
    let machine = ControlMachine::spawn(io, params, ctl)?;
    Ok((machine, control))
}

#[cfg(test)]
mod tests {
    use super::*;
    use bend_core::quad::{QuadDecoder, Step};

    fn virtual_io() -> (SimIo, SimControl) {
        SimIo::new(SimConfig {
            clock: SimClock::Virtual,
            ..SimConfig::default()
        })
    }

    /// Feeds all events into decoders until the simulator is at rest.
    fn drain(io: &mut SimIo, angle: &mut QuadDecoder, length: &mut QuadDecoder) -> u32 {
        let mut buf = [InputEvent::default(); 8];
        let mut illegal = 0;
        for _ in 0..1_000_000 {
            if io.shared.lock().at_rest() {
                break;
            }
            let now = io.now_us();
            let n = io
                .wait(
                    WaitUntil {
                        deadline: Some(now + 10_000),
                        tick: now + 10_000,
                    },
                    &mut buf,
                )
                .expect("sim wait");
            for ev in &buf[..n] {
                if let EventKind::Encoder {
                    axis, line, level, ..
                } = ev.kind
                {
                    let d = if axis == Axis::Angle {
                        &mut *angle
                    } else {
                        &mut *length
                    };
                    if d.edge(line, level) == Step::Illegal {
                        illegal += 1;
                    }
                }
            }
        }
        illegal
    }

    #[test]
    fn manual_moves_generate_exact_quadrature() {
        let (mut io, ctl) = virtual_io();
        let l = io.read_levels().expect("levels");
        let mut a = QuadDecoder::new(l.angle.0, l.angle.1);
        let mut b = QuadDecoder::new(l.length.0, l.length.1);
        ctl.move_beam_to(Some(10.0));
        ctl.move_stop_to(25.0);
        assert_eq!(drain(&mut io, &mut a, &mut b), 0);
        assert_eq!(a.count(), 400); // 10° * 40 counts/°
        assert_eq!(b.count(), 2000); // 25 mm * 80 counts/mm
        ctl.move_beam_to(Some(-2.5));
        ctl.move_stop_to(-1.0);
        assert_eq!(drain(&mut io, &mut a, &mut b), 0);
        assert_eq!(a.count(), -100);
        assert_eq!(b.count(), -80);
        assert!((ctl.beam_angle_deg() + 2.5).abs() < 1e-9);
        assert!((ctl.stop_position_mm() + 1.0).abs() < 1e-9);
    }

    #[test]
    fn edge_timing_matches_speed() {
        let (mut io, ctl) = virtual_io();
        let t0 = io.now_us();
        io.set_relays(Relays::Up).expect("relays");
        let mut buf = [InputEvent::default(); 4];
        let mut edges = 0;
        while edges < 1200 {
            let now = io.now_us();
            let n = io
                .wait(
                    WaitUntil {
                        deadline: Some(now + 10_000),
                        tick: now + 10_000,
                    },
                    &mut buf,
                )
                .expect("wait");
            edges += n;
        }
        // 30 °/s * 40 counts/° = 1200 edges per second.
        let dt = io.now_us() - t0;
        assert!((999_000..=1_001_000).contains(&dt), "dt = {dt}");
        assert!((ctl.beam_angle_deg() - 30.0).abs() < 0.05);
    }

    #[test]
    fn inertia_coasts_after_relay_off() {
        let (mut io, ctl) = virtual_io();
        ctl.set_inertia(0.1);
        io.set_relays(Relays::Up).expect("relays");
        let mut buf = [InputEvent::default(); 8];
        while ctl.beam_angle_deg() < 20.0 {
            let now = io.now_us();
            io.wait(
                WaitUntil {
                    deadline: Some(now + 1_000),
                    tick: now + 1_000,
                },
                &mut buf,
            )
            .expect("wait");
        }
        io.set_relays(Relays::Off).expect("relays");
        let at_off = ctl.beam_angle_deg();
        for _ in 0..100_000 {
            if io.shared.lock().at_rest() {
                break;
            }
            let now = io.now_us();
            io.wait(
                WaitUntil {
                    deadline: Some(now + 1_000),
                    tick: now + 1_000,
                },
                &mut buf,
            )
            .expect("wait");
        }
        // v·τ = 30 °/s · 0.1 s = 3° overrun.
        let overrun = ctl.beam_angle_deg() - at_off;
        assert!((2.5..3.5).contains(&overrun), "overrun = {overrun}");
    }

    #[test]
    fn reversed_relays_and_jam() {
        let (mut io, ctl) = virtual_io();
        ctl.set_relays_reversed(true);
        io.set_relays(Relays::Up).expect("relays");
        let mut buf = [InputEvent::default(); 8];
        for _ in 0..1000 {
            let now = io.now_us();
            io.wait(
                WaitUntil {
                    deadline: Some(now + 1_000),
                    tick: now + 1_000,
                },
                &mut buf,
            )
            .expect("wait");
        }
        // Moved down to the lower limit instead of up.
        assert!((ctl.beam_angle_deg() + 5.0).abs() < 1e-9);
        ctl.set_relays_reversed(false);
        ctl.set_beam_jammed(true);
        let before = ctl.beam_angle_deg();
        let now = io.now_us();
        let n = io
            .wait(
                WaitUntil {
                    deadline: Some(now + 100_000),
                    tick: now + 100_000,
                },
                &mut buf,
            )
            .expect("wait");
        assert_eq!(n, 0);
        assert_eq!(ctl.beam_angle_deg(), before);
    }

    #[test]
    fn lost_edges_and_gap_flag() {
        let (mut io, ctl) = virtual_io();
        let mut buf = [InputEvent::default(); 8];
        ctl.inject_lost_edges(Axis::Length, 2, true);
        ctl.move_stop_to(1.0);
        let mut gaps = 0;
        let mut events = 0;
        while !io.shared.lock().at_rest() {
            let now = io.now_us();
            let n = io
                .wait(
                    WaitUntil {
                        deadline: Some(now + 1_000),
                        tick: now + 1_000,
                    },
                    &mut buf,
                )
                .expect("wait");
            for ev in &buf[..n] {
                if let EventKind::Encoder { gap, .. } = ev.kind {
                    events += 1;
                    if gap {
                        gaps += 1;
                    }
                }
            }
        }
        assert_eq!(events, 80 - 2);
        assert_eq!(gaps, 1);
    }

    #[test]
    fn remote_inputs_and_wake() {
        let (mut io, ctl) = virtual_io();
        let waker = io.waker().expect("waker");
        let mut buf = [InputEvent::default(); 8];
        ctl.press_remote_start(Some(100));
        waker.wake();
        let now = io.now_us();
        let n = io
            .wait(
                WaitUntil {
                    deadline: None,
                    tick: now + 10_000,
                },
                &mut buf,
            )
            .expect("wait");
        assert_eq!(n, 2);
        assert_eq!(buf[0].kind, EventKind::RemoteStart);
        assert_eq!(buf[0].t_us, now);
        assert_eq!(buf[1].kind, EventKind::Wake);
        assert!(io.read_levels().expect("levels").remote_start);
        // Advance past the release.
        let n = io
            .wait(
                WaitUntil {
                    deadline: Some(now + 300),
                    tick: now + 10_000,
                },
                &mut buf,
            )
            .expect("wait");
        assert_eq!(n, 0);
        assert_eq!(io.now_us(), now + 300);
        assert!(!io.read_levels().expect("levels").remote_start);
        // A held stop produces one edge only.
        ctl.press_remote_stop(None);
        ctl.press_remote_stop(None);
        let n = io
            .wait(
                WaitUntil {
                    deadline: Some(now + 400),
                    tick: now + 10_000,
                },
                &mut buf,
            )
            .expect("wait");
        assert_eq!(n, 1);
        assert_eq!(buf[0].kind, EventKind::RemoteStop);
        assert!(io.read_levels().expect("levels").remote_stop);
    }

    #[test]
    fn real_time_clock_advances() {
        let (mut io, ctl) = SimIo::new(SimConfig::default());
        let t0 = io.now_us();
        let mut buf = [InputEvent::default(); 8];
        let n = io
            .wait(
                WaitUntil {
                    deadline: Some(t0 + 5_000),
                    tick: t0 + 20_000,
                },
                &mut buf,
            )
            .expect("wait");
        assert_eq!(n, 0);
        assert!(io.now_us() >= t0 + 5_000);
        assert!(ctl.now_us() >= t0 + 5_000);
    }
}
