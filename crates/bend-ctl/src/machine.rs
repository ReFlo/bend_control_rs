//! [`ControlMachine`]: a [`ControlLoop`] on its own thread plus the
//! supervisor, behind the [`Machine`] trait of `bend-api`.

use std::collections::VecDeque;
use std::fmt;
use std::sync::{Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use bend_api::{Cmd, Machine, MachineEvent, MachineParams, Snapshot};

use crate::ctl::{ControlLoop, CtlConfig, CtlHandle, SnapshotReader};
use crate::io::{Io, IoError, RelayKill};
use crate::supervisor::{RelaysOffPolicy, Supervisor, SupervisorPolicy};

/// Starting the control thread failed.
#[derive(Debug)]
pub enum SpawnError {
    /// Initialising the hardware failed.
    Io(IoError),
    /// The OS refused to create a thread.
    Thread(std::io::Error),
}

impl fmt::Display for SpawnError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            SpawnError::Io(e) => write!(f, "{e}"),
            SpawnError::Thread(e) => write!(f, "Steuerthread konnte nicht gestartet werden: {e}"),
        }
    }
}

impl std::error::Error for SpawnError {}

impl From<IoError> for SpawnError {
    fn from(e: IoError) -> Self {
        SpawnError::Io(e)
    }
}

impl From<std::io::Error> for SpawnError {
    fn from(e: std::io::Error) -> Self {
        SpawnError::Thread(e)
    }
}

/// Code run at the start of the control thread (e.g. real-time scheduling,
/// CPU affinity, `mlockall` on the Pi).
pub type ThreadInit = Box<dyn FnOnce() + Send + 'static>;

/// The control loop running on its own thread (`bend-ctl`), optionally
/// watched by a supervisor thread (`bend-supervisor`).
///
/// [`Machine::send`] pushes into the command ring and wakes the loop;
/// [`Machine::snapshot`] is lock-free. Dropping the machine shuts it down
/// (relays off).
pub struct ControlMachine {
    handle: Mutex<CtlHandle>,
    reader: SnapshotReader,
    local: Mutex<VecDeque<MachineEvent>>,
    kill: Box<dyn RelayKill>,
    thread: Option<JoinHandle<Result<(), IoError>>>,
    supervisor: Option<Supervisor>,
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

impl ControlMachine {
    /// Starts the loop with the default supervisor policy
    /// ([`RelaysOffPolicy`] on [`Io::relay_kill`]).
    pub fn spawn<I: Io + Send + 'static>(
        io: I,
        params: MachineParams,
        config: CtlConfig,
    ) -> Result<ControlMachine, SpawnError> {
        let policy = Box::new(RelaysOffPolicy(Box::new(io.relay_kill()?)));
        Self::spawn_with(io, params, config, policy, Box::new(|| {}))
    }

    /// Starts the loop with an explicit supervisor policy (used if
    /// [`CtlConfig::supervisor_timeout_us`] is set) and code to run first
    /// on the control thread.
    pub fn spawn_with<I: Io + Send + 'static>(
        io: I,
        params: MachineParams,
        config: CtlConfig,
        policy: Box<dyn SupervisorPolicy>,
        thread_init: ThreadInit,
    ) -> Result<ControlMachine, SpawnError> {
        let kill: Box<dyn RelayKill> = Box::new(io.relay_kill()?);
        let (lp, handle) = ControlLoop::new(io, params, config)?;
        let reader = handle.reader();
        // If spawning fails, the closure (and the loop) is dropped: relays off.
        let thread = thread::Builder::new()
            .name("bend-ctl".into())
            .spawn(move || {
                thread_init();
                lp.run()
            })?;
        let mut machine = ControlMachine {
            handle: Mutex::new(handle),
            reader,
            local: Mutex::new(VecDeque::new()),
            kill,
            thread: Some(thread),
            supervisor: None,
        };
        if let Some(t) = config.supervisor_timeout_us {
            // On error `machine` is dropped, which shuts the loop down.
            machine.supervisor = Some(Supervisor::spawn(
                &machine.reader,
                Duration::from_micros(t),
                policy,
            )?);
        }
        Ok(machine)
    }

    /// A cloneable read-only view (snapshot, heartbeat) for other threads.
    pub fn reader(&self) -> SnapshotReader {
        self.reader.clone()
    }

    fn push_local(&self, e: MachineEvent) {
        lock(&self.local).push_back(e);
    }
}

impl Machine for ControlMachine {
    fn send(&self, cmd: Cmd) {
        if self.thread.is_none() || !self.reader.is_running() {
            if cmd == Cmd::Stop {
                self.kill.relays_off();
            } else {
                self.push_local(MachineEvent::CommandRejected(cmd));
            }
            return;
        }
        let r = lock(&self.handle).send(cmd);
        if let Err(cmd) = r {
            self.push_local(MachineEvent::CommandRejected(cmd));
        }
    }

    fn snapshot(&self) -> Snapshot {
        self.reader.read()
    }

    fn try_event(&self) -> Option<MachineEvent> {
        if let Some(e) = lock(&self.local).pop_front() {
            return Some(e);
        }
        let mut h = lock(&self.handle);
        let dropped = h.take_dropped_events();
        if dropped > 0 {
            return Some(MachineEvent::Diagnostic(format!(
                "{dropped} Meldungen der Steuerung verworfen"
            )));
        }
        h.try_event().map(|e| e.into_machine_event())
    }

    fn shutdown(&mut self) {
        // Independent path first, then the orderly exit of the loop
        // (which writes the relays off once more).
        self.kill.relays_off();
        if let Some(t) = self.thread.take() {
            lock(&self.handle).request_shutdown();
            match t.join() {
                Ok(Ok(())) => {}
                Ok(Err(e)) => self.push_local(MachineEvent::Diagnostic(e.to_string())),
                Err(_) => self.push_local(MachineEvent::Diagnostic(
                    "Steuerthread abgestürzt – Relais abgeschaltet".to_owned(),
                )),
            }
        }
        if let Some(s) = self.supervisor.take() {
            s.stop();
        }
    }
}

impl Drop for ControlMachine {
    fn drop(&mut self) {
        self.shutdown();
    }
}
