//! A scripted [`Machine`] for tests of the GUI glue (records commands,
//! returns a settable snapshot and queued events).

use std::collections::VecDeque;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use bend_api::{Cmd, Machine, MachineEvent, Snapshot};

/// Recorded state of a [`FakeMachine`].
#[derive(Debug, Default)]
pub struct FakeState {
    /// Every command sent, in order.
    pub sent: Vec<Cmd>,
    /// Snapshot returned by [`Machine::snapshot`].
    pub snapshot: Snapshot,
    /// Events returned by [`Machine::try_event`].
    pub events: VecDeque<MachineEvent>,
    /// Number of [`Machine::shutdown`] calls.
    pub shutdowns: u32,
}

/// Test double for a machine backend. Clones share their state.
#[derive(Debug, Clone, Default)]
pub struct FakeMachine {
    state: Arc<Mutex<FakeState>>,
}

impl FakeMachine {
    /// New fake with a default snapshot.
    pub fn new() -> Self {
        Self::default()
    }

    /// Access to the recorded state.
    pub fn state(&self) -> MutexGuard<'_, FakeState> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Commands sent so far.
    pub fn sent(&self) -> Vec<Cmd> {
        self.state().sent.clone()
    }

    /// Sets the snapshot returned from now on.
    pub fn set_snapshot(&self, snapshot: Snapshot) {
        self.state().snapshot = snapshot;
    }

    /// Queues an event.
    pub fn push_event(&self, event: MachineEvent) {
        self.state().events.push_back(event);
    }
}

impl Machine for FakeMachine {
    fn send(&self, cmd: Cmd) {
        self.state().sent.push(cmd);
    }

    fn snapshot(&self) -> Snapshot {
        self.state().snapshot
    }

    fn try_event(&self) -> Option<MachineEvent> {
        self.state().events.pop_front()
    }

    fn shutdown(&mut self) {
        self.state().shutdowns += 1;
    }
}
