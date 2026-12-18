//! Supervisor thread: watches the heartbeat of the control loop.
//!
//! If the heartbeat has not changed for longer than the timeout while the
//! loop is running, the supervisor
//!
//! 1. sets the *watchdog tripped* flag – when the loop runs again, it
//!    aborts with [`bend_core::BendResult::Watchdog`] (latched) before it
//!    writes any output, and
//! 2. calls the injected [`SupervisorPolicy`], normally
//!    [`RelaysOffPolicy`], which switches the relays off through the
//!    independent [`RelayKill`] path.
//!
//! The policy fires once per stall; [`SupervisorPolicy::on_recover`] is
//! called when the heartbeat moves again.
//!
//! Known race: if the loop resumes exactly between step 1 and the moment
//! it writes the relays, it may write one stale state; it latches the
//! fault and switches off in its next iteration (at most one tick later).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::ctl::{Shared, SnapshotReader};
use crate::io::RelayKill;

/// What the supervisor does when the control loop stalls.
pub trait SupervisorPolicy: Send + 'static {
    /// The heartbeat has been stale for `stale_for` (> timeout). Called
    /// once per stall, after the watchdog flag has been set.
    fn on_stall(&mut self, stale_for: Duration);

    /// The heartbeat moves again after a stall of `stalled_for`.
    fn on_recover(&mut self, stalled_for: Duration) {
        let _ = stalled_for;
    }
}

impl<F: FnMut(Duration) + Send + 'static> SupervisorPolicy for F {
    fn on_stall(&mut self, stale_for: Duration) {
        self(stale_for);
    }
}

/// Default policy: relays off via the independent kill path.
pub struct RelaysOffPolicy(pub Box<dyn RelayKill>);

impl SupervisorPolicy for RelaysOffPolicy {
    fn on_stall(&mut self, _stale_for: Duration) {
        self.0.relays_off();
    }
}

/// Handle of the supervisor thread; [`Supervisor::stop`] or dropping it
/// ends the thread.
pub struct Supervisor {
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Supervisor {
    /// Starts supervising the loop behind `reader`.
    pub fn spawn(
        reader: &SnapshotReader,
        timeout: Duration,
        mut policy: Box<dyn SupervisorPolicy>,
    ) -> std::io::Result<Supervisor> {
        let shared = Arc::clone(&reader.shared);
        let stop = Arc::new(AtomicBool::new(false));
        let stop2 = Arc::clone(&stop);
        let period = (timeout / 5).max(Duration::from_millis(1));
        let thread = thread::Builder::new()
            .name("bend-supervisor".into())
            .spawn(move || supervise(&shared, &stop2, timeout, period, policy.as_mut()))?;
        Ok(Supervisor {
            stop,
            thread: Some(thread),
        })
    }

    /// Stops the supervisor thread and waits for it.
    pub fn stop(mut self) {
        self.stop_inner();
    }

    fn stop_inner(&mut self) {
        self.stop.store(true, Ordering::Release);
        if let Some(t) = self.thread.take() {
            t.thread().unpark();
            let _ = t.join();
        }
    }
}

impl Drop for Supervisor {
    fn drop(&mut self) {
        self.stop_inner();
    }
}

fn supervise(
    shared: &Shared,
    stop: &AtomicBool,
    timeout: Duration,
    period: Duration,
    policy: &mut dyn SupervisorPolicy,
) {
    let mut last_hb = shared.heartbeat.load(Ordering::Acquire);
    let mut last_change = Instant::now();
    let mut tripped = false;
    while !stop.load(Ordering::Acquire) {
        thread::park_timeout(period);
        if !shared.running.load(Ordering::Acquire) {
            // Loop exited (relays already off) – nothing to watch.
            last_change = Instant::now();
            continue;
        }
        let hb = shared.heartbeat.load(Ordering::Acquire);
        if hb != last_hb {
            last_hb = hb;
            if tripped {
                tripped = false;
                policy.on_recover(last_change.elapsed());
            }
            last_change = Instant::now();
        } else if !tripped {
            let stale = last_change.elapsed();
            if stale > timeout {
                tripped = true;
                shared.watchdog_tripped.store(true, Ordering::Release);
                policy.on_stall(stale);
            }
        }
    }
}
