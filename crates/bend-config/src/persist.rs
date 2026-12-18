//! [`Persister`]: saves setting changes in the background, debounced.

use std::io;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::file::{ConfigFile, Update};

/// Default quiet time after the last change before the file is written.
pub const DEFAULT_DEBOUNCE: Duration = Duration::from_millis(500);

/// After a failed save, try again after this time (or earlier with the
/// next change / on flush / on drop).
pub const RETRY_DELAY: Duration = Duration::from_secs(2);

/// Continuous changes postpone saving by at most this multiple of the
/// debounce time after the first unsaved change.
const MAX_DELAY_FACTOR: u32 = 10;

/// Counters and last error of a [`Persister`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PersistStatus {
    /// Successful saves.
    pub saves: u64,
    /// Failed saves (each is retried).
    pub failures: u64,
    /// Updates refused by [`ConfigFile::apply`].
    pub rejected: u64,
    /// German text of the last save failure or refused update; cleared by
    /// the next successful save.
    pub last_error: Option<String>,
}

enum Msg {
    Update(Update),
    Flush(Sender<Result<(), String>>),
}

/// Owns a [`ConfigFile`] on a background thread and saves it
/// ([`ConfigFile::save`], atomic) once no change arrived for the debounce
/// time. [`Persister::set`] only sends over a channel and never blocks.
/// Dropping the persister saves pending changes and joins the thread.
#[derive(Debug)]
pub struct Persister {
    tx: Option<Sender<Msg>>,
    thread: Option<JoinHandle<()>>,
    status: Arc<Mutex<PersistStatus>>,
}

fn lock(m: &Mutex<PersistStatus>) -> MutexGuard<'_, PersistStatus> {
    m.lock().unwrap_or_else(PoisonError::into_inner)
}

impl Persister {
    /// Starts the thread with [`DEFAULT_DEBOUNCE`].
    pub fn spawn(file: ConfigFile) -> io::Result<Persister> {
        Persister::with_debounce(file, DEFAULT_DEBOUNCE)
    }

    /// Starts the thread with the given debounce time.
    pub fn with_debounce(file: ConfigFile, debounce: Duration) -> io::Result<Persister> {
        let (tx, rx) = mpsc::channel();
        let status = Arc::new(Mutex::new(PersistStatus::default()));
        let worker = Worker {
            file,
            status: Arc::clone(&status),
            debounce,
            max_delay: debounce.saturating_mul(MAX_DELAY_FACTOR),
            dirty_since: None,
            deadline: None,
        };
        let thread = thread::Builder::new()
            .name("bend-persist".into())
            .spawn(move || worker.run(rx))?;
        Ok(Persister {
            tx: Some(tx),
            thread: Some(thread),
            status,
        })
    }

    /// Queues a change; returns immediately.
    pub fn set(&self, update: Update) {
        let sent = self
            .tx
            .as_ref()
            .is_some_and(|tx| tx.send(Msg::Update(update)).is_ok());
        if !sent {
            // Only possible if the worker thread died.
            let mut st = lock(&self.status);
            st.rejected += 1;
            st.last_error = Some("Einstellungen können nicht mehr gespeichert werden".into());
        }
    }

    /// Saves pending changes now and waits for the result (blocks for one
    /// file write; meant for shutdown or closing the settings page).
    pub fn flush(&self) -> Result<(), String> {
        let (reply_tx, reply_rx) = mpsc::channel();
        let gone = || "Speicher-Thread läuft nicht".to_owned();
        let tx = self.tx.as_ref().ok_or_else(gone)?;
        tx.send(Msg::Flush(reply_tx)).map_err(|_| gone())?;
        reply_rx.recv().map_err(|_| gone())?
    }

    /// Current counters.
    pub fn status(&self) -> PersistStatus {
        lock(&self.status).clone()
    }
}

impl Drop for Persister {
    fn drop(&mut self) {
        // Closing the channel makes the worker save and exit.
        drop(self.tx.take());
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

struct Worker {
    file: ConfigFile,
    status: Arc<Mutex<PersistStatus>>,
    debounce: Duration,
    max_delay: Duration,
    /// Time of the first change not yet on disk.
    dirty_since: Option<Instant>,
    /// When to save next.
    deadline: Option<Instant>,
}

fn later(now: Instant, d: Duration) -> Instant {
    now.checked_add(d).unwrap_or(now)
}

impl Worker {
    fn run(mut self, rx: Receiver<Msg>) {
        loop {
            let msg = match self.deadline {
                None => match rx.recv() {
                    Ok(m) => Some(m),
                    Err(_) => break,
                },
                Some(d) => match rx.recv_timeout(d.saturating_duration_since(Instant::now())) {
                    Ok(m) => Some(m),
                    Err(RecvTimeoutError::Timeout) => None,
                    Err(RecvTimeoutError::Disconnected) => break,
                },
            };
            match msg {
                Some(Msg::Update(u)) => self.update(&u),
                Some(Msg::Flush(reply)) => {
                    let r = if self.dirty_since.is_some() {
                        self.save()
                    } else {
                        Ok(())
                    };
                    let _ = reply.send(r);
                }
                None => {
                    let _ = self.save();
                }
            }
        }
        if self.dirty_since.is_some() {
            let _ = self.save();
        }
    }

    fn update(&mut self, u: &Update) {
        match self.file.apply(u) {
            Ok(true) => {
                let now = Instant::now();
                let first = *self.dirty_since.get_or_insert(now);
                self.deadline = Some(later(now, self.debounce).min(later(first, self.max_delay)));
            }
            Ok(false) => {}
            Err(e) => {
                let mut st = lock(&self.status);
                st.rejected += 1;
                st.last_error = Some(e.to_string());
            }
        }
    }

    fn save(&mut self) -> Result<(), String> {
        match self.file.save() {
            Ok(()) => {
                self.dirty_since = None;
                self.deadline = None;
                let mut st = lock(&self.status);
                st.saves += 1;
                st.last_error = None;
                Ok(())
            }
            Err(e) => {
                let msg = format!(
                    "{} konnte nicht gespeichert werden: {e}",
                    self.file.path().display()
                );
                self.deadline = Some(later(Instant::now(), RETRY_DELAY));
                let mut st = lock(&self.status);
                st.failures += 1;
                st.last_error = Some(msg.clone());
                Err(msg)
            }
        }
    }
}
