//! Platform independent parts of `enc-probe`: command line parsing and the
//! statistics (edge counts, edge rate, lost edges, latency histogram).
//!
//! The binary (`main.rs`) feeds the events of `bend_io_linux::LinuxIo` –
//! the same edge path as the control loop – into [`ProbeStats`].

#![forbid(unsafe_code)]
#![warn(missing_docs)]

use std::fmt::Write as _;
use std::path::PathBuf;

use bend_core::quad::{QuadDecoder, Step};
use bend_ctl::{Axis, EventKind, InputEvent, InputLevels};

/// Usage text.
pub const USAGE: &str = "\
enc-probe – Inbetriebnahme der Drehgeber (Raspberry Pi)

Aufruf: enc-probe [SEKUNDEN] [--chip /dev/gpiochipN] [--rt]

  SEKUNDEN   Messdauer (Standard 10)
  --chip     GPIO-Chip (Standard /dev/gpiochip0, Pi 5: /dev/gpiochip4)
  --rt       Messthread mit SCHED_FIFO 80 auf CPU 3 und mlockall

Vorher den Dienst stoppen (systemctl stop bend-control), sonst sind die
Leitungen belegt. Die Relais werden während der Messung aus gehalten.
Strg+C beendet die Messung vorzeitig.";

/// Command line arguments.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Args {
    /// Measuring time in seconds.
    pub seconds: u64,
    /// GPIO character device.
    pub chip: PathBuf,
    /// Apply the real-time setup of the control thread to the probe.
    pub rt: bool,
}

impl Default for Args {
    fn default() -> Self {
        Self {
            seconds: 10,
            chip: PathBuf::from("/dev/gpiochip0"),
            rt: false,
        }
    }
}

/// Result of [`Args::parse`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Parsed {
    /// Run with these arguments.
    Run(Args),
    /// Print [`USAGE`] and exit.
    Help,
}

impl Args {
    /// Parses the arguments (without the program name). Errors are German
    /// messages.
    pub fn parse<I: IntoIterator<Item = String>>(args: I) -> Result<Parsed, String> {
        let mut out = Args::default();
        let mut it = args.into_iter();
        while let Some(a) = it.next() {
            match a.as_str() {
                "-h" | "--help" => return Ok(Parsed::Help),
                "--rt" => out.rt = true,
                "--chip" => {
                    let p = it
                        .next()
                        .ok_or_else(|| "--chip braucht einen Pfad".to_owned())?;
                    out.chip = PathBuf::from(p);
                }
                s => {
                    let secs: u64 = s
                        .parse()
                        .map_err(|_| format!("Unbekanntes Argument '{s}'"))?;
                    if secs == 0 {
                        return Err("Die Messdauer muss mindestens 1 s sein".to_owned());
                    }
                    out.seconds = secs;
                }
            }
        }
        Ok(Parsed::Run(out))
    }
}

/// Upper bounds (exclusive, µs) of the latency histogram buckets; the last
/// bucket collects everything above.
pub const LATENCY_BOUNDS_US: [u64; 10] = [10, 20, 50, 100, 200, 500, 1_000, 2_000, 5_000, 10_000];

/// Window for the peak edge rate.
pub const RATE_WINDOW_US: u64 = 10_000;

/// Statistics of one encoder.
#[derive(Debug, Clone)]
pub struct AxisStats {
    decoder: QuadDecoder,
    /// Edge events received.
    pub edges: u64,
    /// Illegal transitions found by the decoder (edge lost in the kernel /
    /// IRQ thread read a stale level).
    pub illegal: u64,
    /// Events that arrived with a sequence number gap.
    pub gaps: u64,
    window: u64,
    in_window: u64,
    peak_window: u64,
}

impl AxisStats {
    fn new(levels: (bool, bool)) -> Self {
        Self {
            decoder: QuadDecoder::new(levels.0, levels.1),
            edges: 0,
            illegal: 0,
            gaps: 0,
            window: u64::MAX,
            in_window: 0,
            peak_window: 0,
        }
    }

    /// x4 count since the start.
    pub fn count(&self) -> i64 {
        self.decoder.count()
    }

    /// Highest edge rate in any [`RATE_WINDOW_US`] window, in edges/s.
    pub fn peak_rate(&self) -> u64 {
        self.peak_window.max(self.in_window) * (1_000_000 / RATE_WINDOW_US)
    }

    fn record(&mut self, t_us: u64, line: bend_core::quad::Line, level: bool, gap: bool) {
        self.edges += 1;
        if gap {
            self.gaps += 1;
        }
        if self.decoder.edge(line, level) == Step::Illegal {
            self.illegal += 1;
        }
        let w = t_us / RATE_WINDOW_US;
        if w != self.window {
            self.peak_window = self.peak_window.max(self.in_window);
            self.window = w;
            self.in_window = 0;
        }
        self.in_window += 1;
    }
}

/// All statistics of a probe run.
#[derive(Debug, Clone)]
pub struct ProbeStats {
    /// Angle encoder.
    pub angle: AxisStats,
    /// Length encoder.
    pub length: AxisStats,
    /// Remote START / STOP events.
    pub remote: u64,
    /// Latency histogram, see [`LATENCY_BOUNDS_US`].
    pub latency: [u64; LATENCY_BOUNDS_US.len() + 1],
    /// Largest latency in µs.
    pub latency_max: u64,
}

impl ProbeStats {
    /// Starts with the current line levels.
    pub fn new(levels: &InputLevels) -> Self {
        Self {
            angle: AxisStats::new(levels.angle),
            length: AxisStats::new(levels.length),
            remote: 0,
            latency: [0; LATENCY_BOUNDS_US.len() + 1],
            latency_max: 0,
        }
    }

    /// Records one event that was received at `now_us`.
    pub fn record(&mut self, ev: &InputEvent, now_us: u64) {
        match ev.kind {
            EventKind::Encoder {
                axis,
                line,
                level,
                gap,
            } => {
                let a = match axis {
                    Axis::Angle => &mut self.angle,
                    Axis::Length => &mut self.length,
                };
                a.record(ev.t_us, line, level, gap);
            }
            EventKind::RemoteStart | EventKind::RemoteStop => self.remote += 1,
            EventKind::Wake | EventKind::Shutdown => return,
        }
        if ev.t_us != 0 {
            let lat = now_us.saturating_sub(ev.t_us);
            let i = LATENCY_BOUNDS_US
                .iter()
                .position(|&b| lat < b)
                .unwrap_or(LATENCY_BOUNDS_US.len());
            self.latency[i] += 1;
            self.latency_max = self.latency_max.max(lat);
        }
    }

    /// One progress line.
    pub fn progress(&self) -> String {
        format!(
            "Winkel {:+} ({} Flanken, {} verloren)   Länge {:+} ({} Flanken, {} verloren)",
            self.angle.count(),
            self.angle.edges,
            self.angle.illegal + self.angle.gaps,
            self.length.count(),
            self.length.edges,
            self.length.illegal + self.length.gaps,
        )
    }

    /// Final report (German). `seq_lost` = events the kernel dropped per
    /// axis (angle, length) according to the sequence numbers.
    pub fn report(&self, elapsed_us: u64, seq_lost: (u64, u64)) -> String {
        let secs = elapsed_us.max(1) as f64 / 1e6;
        let mut s = String::new();
        let _ = writeln!(s, "Messdauer: {secs:.1} s");
        for (name, a, lost) in [
            ("Winkelgeber", &self.angle, seq_lost.0),
            ("Längengeber", &self.length, seq_lost.1),
        ] {
            let _ = writeln!(
                s,
                "{name}: Zählerstand {:+} (x4), {} Flanken, Mittel {:.0}/s, Spitze {}/s",
                a.count(),
                a.edges,
                a.edges as f64 / secs,
                a.peak_rate(),
            );
            let _ = writeln!(
                s,
                "  verlorene Flanken: {} unzulässige Übergänge, {} Sequenzlücken ({} Ereignisse im Kernel verworfen)",
                a.illegal, a.gaps, lost
            );
        }
        let _ = writeln!(s, "Fern-START/STOP: {} Ereignisse", self.remote);
        let total: u64 = self.latency.iter().sum();
        let _ = writeln!(
            s,
            "Latenz (Empfang − Kernel-Zeitstempel), {total} Ereignisse, max {} µs:",
            self.latency_max
        );
        let mut lower = 0;
        for (i, &n) in self.latency.iter().enumerate() {
            let label = match LATENCY_BOUNDS_US.get(i) {
                Some(&b) => format!("{lower:>6} – {b:>6} µs"),
                None => format!("{lower:>6} µs und mehr"),
            };
            if let Some(&b) = LATENCY_BOUNDS_US.get(i) {
                lower = b;
            }
            let _ = writeln!(s, "  {label}: {n}");
        }
        s
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use bend_core::quad::{Line, levels_for_position};

    fn args(v: &[&str]) -> Result<Parsed, String> {
        Args::parse(v.iter().map(|s| s.to_string()))
    }

    #[test]
    fn argument_parsing() {
        assert_eq!(args(&[]), Ok(Parsed::Run(Args::default())));
        assert_eq!(
            args(&["30", "--chip", "/dev/gpiochip4", "--rt"]),
            Ok(Parsed::Run(Args {
                seconds: 30,
                chip: PathBuf::from("/dev/gpiochip4"),
                rt: true,
            }))
        );
        assert_eq!(args(&["--help"]), Ok(Parsed::Help));
        assert!(args(&["--chip"]).is_err());
        assert!(args(&["0"]).is_err());
        assert_eq!(args(&["abc"]), Err("Unbekanntes Argument 'abc'".to_owned()));
    }

    /// Edge events of a forward movement from position `from` (exclusive)
    /// to `to`, `dt` µs apart.
    fn forward(axis: Axis, from: i64, to: i64, t0: u64, dt: u64) -> Vec<InputEvent> {
        let mut v = Vec::new();
        let mut t = t0;
        for p in from + 1..=to {
            let (a0, _) = levels_for_position(p - 1);
            let (a, b) = levels_for_position(p);
            let (line, level) = if a != a0 { (Line::A, a) } else { (Line::B, b) };
            v.push(InputEvent {
                t_us: t,
                kind: EventKind::Encoder {
                    axis,
                    line,
                    level,
                    gap: false,
                },
            });
            t += dt;
        }
        v
    }

    #[test]
    fn counts_rates_and_latency() {
        let mut st = ProbeStats::new(&InputLevels::default());
        // 100 edges, 100 µs apart: 10 kHz, so 100 edges per 10 ms window.
        for ev in forward(Axis::Angle, 0, 100, 1_000_000, 100) {
            st.record(&ev, ev.t_us + 30);
        }
        assert_eq!(st.angle.count(), 100);
        assert_eq!(st.angle.edges, 100);
        assert_eq!(st.angle.illegal, 0);
        assert_eq!(st.angle.peak_rate(), 10_000);
        assert_eq!(st.latency[2], 100, "30 µs is in the 20..50 bucket");
        assert_eq!(st.latency_max, 30);
        assert_eq!(st.length.edges, 0);

        // A lost edge on the length axis: the same line twice.
        let mut st = ProbeStats::new(&InputLevels::default());
        let ev = |t: u64, level: bool, gap: bool| InputEvent {
            t_us: t,
            kind: EventKind::Encoder {
                axis: Axis::Length,
                line: Line::A,
                level,
                gap,
            },
        };
        st.record(&ev(10, true, false), 20);
        st.record(&ev(20, true, true), 50_000);
        assert_eq!(st.length.illegal, 1);
        assert_eq!(st.length.gaps, 1);
        assert_eq!(*st.latency.last().unwrap(), 1, "49980 µs is >= 10 ms");
        // Wake / shutdown are not counted.
        st.record(
            &InputEvent {
                t_us: 0,
                kind: EventKind::Wake,
            },
            1,
        );
        assert_eq!(st.latency.iter().sum::<u64>(), 2);
    }

    #[test]
    fn report_mentions_everything() {
        let mut st = ProbeStats::new(&InputLevels::default());
        for ev in forward(Axis::Length, 0, 8, 1000, 1000) {
            st.record(&ev, ev.t_us + 5);
        }
        st.record(
            &InputEvent {
                t_us: 9000,
                kind: EventKind::RemoteStop,
            },
            9100,
        );
        let r = st.report(2_000_000, (0, 3));
        assert!(r.contains("Messdauer: 2.0 s"), "{r}");
        assert!(
            r.contains("Längengeber: Zählerstand +8 (x4), 8 Flanken"),
            "{r}"
        );
        assert!(r.contains("3 Ereignisse im Kernel verworfen"), "{r}");
        assert!(r.contains("Fern-START/STOP: 1 Ereignisse"), "{r}");
        assert!(r.contains("0 –     10 µs: 8"), "{r}");
        assert!(st.progress().contains("Länge +8"));
    }
}
