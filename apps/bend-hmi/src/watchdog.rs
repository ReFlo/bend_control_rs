//! systemd notification (`READY=1`, `WATCHDOG=1`) when running as a
//! service (`Type=notify`, `WatchdogSec=`).
//!
//! The watchdog is fed from the GUI timer, and only while the machine's
//! snapshot sequence number advances: if the GUI thread or the control
//! thread hangs, systemd kills and restarts the service (and
//! `ExecStopPost=bend-control --relays-off` switches the relays off). With
//! the `mcu` backend a lost link (`link_ok == false`) also counts as alive:
//! the MCU stops the machine on its own, and restarting the HMI would not
//! bring the link back.
//!
//! Outside systemd (no `NOTIFY_SOCKET`) and on other systems nothing is
//! sent.

use std::time::{Duration, Instant};

use bend_api::{Backend, Snapshot};

/// The watchdog is fed at this fraction of its interval.
pub const FEED_DIVISOR: u32 = 4;

/// Notifications to send now.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Notify {
    /// `READY=1` (once, at the first tick).
    pub ready: bool,
    /// `WATCHDOG=1`.
    pub watchdog: bool,
}

/// Decides when to notify systemd.
#[derive(Debug, Clone)]
pub struct Watchdog {
    interval: Option<Duration>,
    ready_sent: bool,
    last_seq: Option<u64>,
    last_feed: Option<Instant>,
}

impl Watchdog {
    /// Watchdog with the interval from `WATCHDOG_USEC` (`None` = no
    /// watchdog, only `READY=1`).
    pub fn new(interval: Option<Duration>) -> Self {
        Self {
            interval,
            ready_sent: false,
            last_seq: None,
            last_feed: None,
        }
    }

    /// Reads the watchdog interval of the service from the environment.
    pub fn from_env() -> Self {
        #[cfg(target_os = "linux")]
        let interval = sd_notify::watchdog_enabled();
        #[cfg(not(target_os = "linux"))]
        let interval = None;
        Self::new(interval)
    }

    /// Called from the GUI timer with the latest snapshot.
    pub fn poll(&mut self, snapshot: &Snapshot, now: Instant) -> Notify {
        let mut n = Notify {
            ready: !self.ready_sent,
            watchdog: false,
        };
        self.ready_sent = true;
        let advanced = self.last_seq.is_some_and(|s| s != snapshot.seq);
        let link_lost = snapshot.backend == Some(Backend::Mcu) && !snapshot.link_ok;
        self.last_seq = Some(snapshot.seq);
        if let Some(interval) = self.interval
            && (advanced || link_lost)
        {
            let period = interval / FEED_DIVISOR;
            if self
                .last_feed
                .is_none_or(|t| now.saturating_duration_since(t) >= period)
            {
                self.last_feed = Some(now);
                n.watchdog = true;
            }
        }
        n
    }

    /// Called from the GUI timer of the start-up fault screen (no machine
    /// runs): `READY=1` once, then `WATCHDOG=1` as long as the GUI thread
    /// is alive. Otherwise systemd would kill and restart the service in a
    /// loop that ends with a black screen.
    pub fn poll_alive(&mut self, now: Instant) -> Notify {
        let mut n = Notify {
            ready: !self.ready_sent,
            watchdog: false,
        };
        self.ready_sent = true;
        if let Some(interval) = self.interval {
            let period = interval / FEED_DIVISOR;
            if self
                .last_feed
                .is_none_or(|t| now.saturating_duration_since(t) >= period)
            {
                self.last_feed = Some(now);
                n.watchdog = true;
            }
        }
        n
    }
}

/// Sends `STATUS=<text>` to systemd (shown by `systemctl status`; no-op
/// outside systemd and on other systems).
pub fn send_status(text: &str) {
    #[cfg(target_os = "linux")]
    {
        let _ = sd_notify::notify(&[sd_notify::NotifyState::Status(text)]);
    }
    #[cfg(not(target_os = "linux"))]
    let _ = text;
}

/// Sends `n` to systemd (no-op outside systemd and on other systems).
pub fn send(n: Notify) {
    #[cfg(target_os = "linux")]
    {
        let mut states = Vec::with_capacity(2);
        if n.ready {
            states.push(sd_notify::NotifyState::Ready);
        }
        if n.watchdog {
            states.push(sd_notify::NotifyState::Watchdog);
        }
        if !states.is_empty() {
            let _ = sd_notify::notify(&states);
        }
    }
    #[cfg(not(target_os = "linux"))]
    let _ = n;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn snap(seq: u64) -> Snapshot {
        Snapshot {
            seq,
            link_ok: true,
            backend: Some(Backend::Gpio),
            ..Snapshot::default()
        }
    }

    #[test]
    fn ready_once_without_watchdog() {
        let mut w = Watchdog::new(None);
        let t = Instant::now();
        assert_eq!(
            w.poll(&snap(1), t),
            Notify {
                ready: true,
                watchdog: false
            }
        );
        assert_eq!(w.poll(&snap(2), t), Notify::default());
    }

    #[test]
    fn fed_only_while_seq_advances() {
        let mut w = Watchdog::new(Some(Duration::from_millis(400)));
        let t0 = Instant::now();
        let ms = |m: u64| t0 + Duration::from_millis(m);
        assert!(
            !w.poll(&snap(1), ms(0)).watchdog,
            "first value: no change yet"
        );
        assert!(w.poll(&snap(2), ms(33)).watchdog);
        // rate limited to interval / 4 = 100 ms
        assert!(!w.poll(&snap(3), ms(66)).watchdog);
        assert!(w.poll(&snap(4), ms(140)).watchdog);
        // control loop hangs: seq stays, no feeding
        assert!(!w.poll(&snap(4), ms(300)).watchdog);
        assert!(!w.poll(&snap(4), ms(600)).watchdog);
        assert!(w.poll(&snap(5), ms(633)).watchdog);
    }

    #[test]
    fn mcu_link_loss_counts_as_alive() {
        let mut w = Watchdog::new(Some(Duration::from_millis(400)));
        let t0 = Instant::now();
        let lost = Snapshot {
            seq: 9,
            backend: Some(Backend::Mcu),
            link_ok: false,
            ..Snapshot::default()
        };
        assert!(w.poll(&lost, t0).watchdog);
        assert!(w.poll(&lost, t0 + Duration::from_millis(200)).watchdog);
        // but a frozen, connected link is not
        let frozen = Snapshot {
            link_ok: true,
            ..lost
        };
        assert!(!w.poll(&frozen, t0 + Duration::from_millis(400)).watchdog);
    }

    #[test]
    fn send_without_systemd_is_a_no_op() {
        send(Notify {
            ready: true,
            watchdog: true,
        });
        send_status("Störung");
    }

    #[test]
    fn fault_screen_feeds_while_the_gui_runs() {
        let mut w = Watchdog::new(Some(Duration::from_millis(400)));
        let t0 = Instant::now();
        let ms = |m: u64| t0 + Duration::from_millis(m);
        assert_eq!(
            w.poll_alive(ms(0)),
            Notify {
                ready: true,
                watchdog: true
            }
        );
        assert_eq!(w.poll_alive(ms(33)), Notify::default());
        assert!(w.poll_alive(ms(100)).watchdog);
        assert!(!w.poll_alive(ms(150)).watchdog);
        assert!(w.poll_alive(ms(250)).watchdog);
        // without a watchdog only READY=1
        let mut w = Watchdog::new(None);
        assert!(w.poll_alive(ms(0)).ready);
        assert_eq!(w.poll_alive(ms(500)), Notify::default());
    }
}
