//! Real-time setup of the control thread: `SCHED_FIFO`, CPU affinity and
//! `mlockall`.
//!
//! Every step is best effort: if the process lacks the permission (no
//! `CAP_SYS_NICE` / `LimitRTPRIO`, no `LimitMEMLOCK`), [`apply`] returns a
//! German warning and the control thread runs anyway – a slower stop path
//! is better than no machine at all, and the supervisor still watches the
//! loop. The systemd unit grants the permissions on the Pi.

/// Real-time options of the control thread.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtConfig {
    /// `SCHED_FIFO` priority (1..=99), `None` = keep the normal scheduler.
    /// The GPIO IRQ threads should run above it (`irq-tune.sh`: 90).
    pub fifo_priority: Option<i32>,
    /// Pin the thread to this CPU (`isolcpus=3` on the Pi), `None` = any.
    pub cpu: Option<usize>,
    /// `mlockall(MCL_CURRENT | MCL_FUTURE)`: no page faults on the control
    /// path.
    pub lock_memory: bool,
}

impl Default for RtConfig {
    fn default() -> Self {
        Self {
            fifo_priority: Some(80),
            cpu: Some(3),
            lock_memory: true,
        }
    }
}

impl RtConfig {
    /// No real-time setup at all (tests, simulator).
    pub const NONE: RtConfig = RtConfig {
        fifo_priority: None,
        cpu: None,
        lock_memory: false,
    };

    /// Problems that can be detected without touching the OS.
    pub fn validate(&self) -> Vec<String> {
        let mut w = Vec::new();
        if let Some(p) = self.fifo_priority
            && !(1..=99).contains(&p)
        {
            w.push(format!(
                "Echtzeitpriorität {p} ungültig (erlaubt 1 bis 99), Normalpriorität wird verwendet"
            ));
        }
        w
    }
}

/// Applies `cfg` to the calling thread (and, for `mlockall`, the process).
/// Returns warnings for every step that did not succeed.
pub fn apply(cfg: &RtConfig) -> Vec<String> {
    let mut warnings = cfg.validate();
    imp::apply(cfg, &mut warnings);
    warnings
}

#[cfg(target_os = "linux")]
mod imp {
    use super::RtConfig;
    use nix::sched::{CpuSet, sched_setaffinity};
    use nix::sys::mman::{MlockAllFlags, mlockall};
    use nix::unistd::Pid;

    pub(super) fn apply(cfg: &RtConfig, warnings: &mut Vec<String>) {
        if cfg.lock_memory
            && let Err(e) = mlockall(MlockAllFlags::MCL_CURRENT | MlockAllFlags::MCL_FUTURE)
        {
            warnings.push(format!(
                "Speicher konnte nicht gesperrt werden (mlockall: {e}); \
                 im systemd-Dienst LimitMEMLOCK=infinity setzen"
            ));
        }
        if let Some(cpu) = cfg.cpu {
            let mut set = CpuSet::new();
            let r = set
                .set(cpu)
                .and_then(|()| sched_setaffinity(Pid::from_raw(0), &set));
            if let Err(e) = r {
                warnings.push(format!(
                    "Steuerthread konnte nicht an CPU {cpu} gebunden werden ({e})"
                ));
            }
        }
        if let Some(p) = cfg.fifo_priority
            && (1..=99).contains(&p)
            && let Err(code) = set_fifo(p)
        {
            warnings.push(format!(
                "Echtzeitpriorität SCHED_FIFO {p} nicht gesetzt ({}); im systemd-Dienst \
                 AmbientCapabilities=CAP_SYS_NICE oder LimitRTPRIO=99 setzen",
                std::io::Error::from_raw_os_error(code)
            ));
        }
    }

    /// Switches the calling thread to `SCHED_FIFO` with `priority`.
    /// Returns the error number on failure.
    #[allow(unsafe_code)]
    fn set_fifo(priority: i32) -> Result<(), i32> {
        // SAFETY: `sched_param` is a plain C struct for which all-zero bytes
        // are a valid value (glibc and musl only add reserved fields);
        // `pthread_self` has no preconditions and returns the handle of the
        // calling thread, which is alive for the duration of the call;
        // `pthread_setschedparam` only reads `param` during the call.
        let rc = unsafe {
            let mut param: libc::sched_param = std::mem::zeroed();
            param.sched_priority = priority;
            libc::pthread_setschedparam(libc::pthread_self(), libc::SCHED_FIFO, &param)
        };
        if rc == 0 { Ok(()) } else { Err(rc) }
    }
}

#[cfg(not(target_os = "linux"))]
mod imp {
    use super::RtConfig;

    pub(super) fn apply(cfg: &RtConfig, warnings: &mut Vec<String>) {
        let fifo = cfg.fifo_priority.is_some_and(|p| (1..=99).contains(&p));
        if fifo || cfg.cpu.is_some() || cfg.lock_memory {
            warnings.push("Echtzeit-Einstellungen werden nur unter Linux unterstützt".to_owned());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults() {
        let c = RtConfig::default();
        assert_eq!(c.fifo_priority, Some(80));
        assert_eq!(c.cpu, Some(3));
        assert!(c.lock_memory);
        assert!(c.validate().is_empty());
    }

    #[test]
    fn invalid_priority_is_reported() {
        let c = RtConfig {
            fifo_priority: Some(120),
            ..RtConfig::NONE
        };
        let w = c.validate();
        assert_eq!(w.len(), 1);
        assert!(w[0].contains("120"));
        // apply() does not try to set it and reports only that.
        let w = apply(&c);
        assert_eq!(w.len(), 1);
    }

    #[test]
    fn none_does_nothing() {
        assert!(apply(&RtConfig::NONE).is_empty());
    }
}
