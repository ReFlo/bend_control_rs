//! SIGTERM / SIGINT (`systemctl stop`, reboot, Ctrl+C) for every backend.
//!
//! * The signals are blocked first thing in [`crate::app::run`], before any
//!   thread exists, so no thread is killed by the default action.
//! * `gpio`: the control loop receives them through the `signalfd` of
//!   `LinuxIo` (relays off in the loop, `ShutdownRequested`, the GUI
//!   quits). No waiter thread, it would compete for the signals.
//! * `mcu`, `sim` and the start-up fault screen: [`spawn_waiter`] starts a
//!   small thread that waits for them, sends `Stop` to the machine and sets
//!   a [`ShutdownFlag`] that the GUI timer polls. The normal shutdown path
//!   then runs (machine shutdown, pending settings saved).

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

use bend_api::Cmd;

use crate::controller::{SharedMachine, lock_machine};

/// Set when a shutdown was requested by a signal (shared between the
/// waiter thread and the GUI timer).
#[derive(Debug, Clone, Default)]
pub struct ShutdownFlag(Arc<AtomicBool>);

impl ShutdownFlag {
    /// A flag that is not set.
    pub fn new() -> Self {
        Self::default()
    }

    /// Marks the shutdown as requested.
    pub fn request(&self) {
        self.0.store(true, Ordering::Release);
    }

    /// Whether a shutdown was requested.
    pub fn is_requested(&self) -> bool {
        self.0.load(Ordering::Acquire)
    }
}

/// Blocks SIGTERM and SIGINT for the calling thread and all threads it
/// starts later. Call before any thread exists. No-op on other systems.
pub fn block() -> Result<(), String> {
    #[cfg(target_os = "linux")]
    {
        bend_io_linux::block_shutdown_signals().map_err(|e| e.to_string())
    }
    #[cfg(not(target_os = "linux"))]
    {
        Ok(())
    }
}

/// What the waiter does when a signal arrives: `Stop` to the machine (if
/// any), then the flag for the GUI.
pub fn on_signal(flag: &ShutdownFlag, machine: Option<&SharedMachine>) {
    if let Some(m) = machine {
        lock_machine(m).send(Cmd::Stop);
    }
    flag.request();
}

/// Starts the thread that waits for SIGTERM/SIGINT and then calls
/// [`on_signal`]. Only for backends without their own `signalfd` (not
/// `gpio` with an open `LinuxIo`). No-op on other systems (the window is
/// closed there).
pub fn spawn_waiter(flag: ShutdownFlag, machine: Option<SharedMachine>) -> Result<(), String> {
    #[cfg(target_os = "linux")]
    {
        std::thread::Builder::new()
            .name("bend-signals".to_owned())
            .spawn(move || match bend_io_linux::wait_shutdown_signal() {
                Ok(sig) => {
                    eprintln!("{sig} empfangen – Steuerung wird beendet");
                    on_signal(&flag, machine.as_ref());
                }
                Err(e) => eprintln!("Warnung: {e}"),
            })
            .map(|_| ())
            .map_err(|e| format!("Signal-Thread konnte nicht gestartet werden: {e}"))
    }
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (flag, machine);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::share;
    use crate::testing::FakeMachine;

    #[test]
    fn signal_stops_the_machine_and_sets_the_flag() {
        let fake = FakeMachine::new();
        let machine = share(fake.clone());
        let flag = ShutdownFlag::new();
        let gui = flag.clone();
        assert!(!gui.is_requested());
        on_signal(&flag, Some(&machine));
        assert!(gui.is_requested());
        assert_eq!(fake.sent(), vec![Cmd::Stop]);
    }

    #[test]
    fn signal_without_machine_only_sets_the_flag() {
        let flag = ShutdownFlag::new();
        on_signal(&flag, None);
        assert!(flag.is_requested());
    }

    #[test]
    fn block_works_on_this_thread() {
        // Own thread, so the test harness thread keeps its mask.
        std::thread::spawn(|| assert_eq!(block(), Ok(())))
            .join()
            .unwrap();
    }
}
