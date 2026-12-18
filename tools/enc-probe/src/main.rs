//! `enc-probe`: commissioning tool for the encoders of variant A.
//!
//! Reads both encoders for N seconds through exactly the edge path of the
//! control loop (`bend_io_linux::LinuxIo`: gpio-cdev requests, epoll,
//! sequence number checks) and prints counts, edge rate (mean and peak),
//! lost edges (illegal transitions and sequence number gaps) and a latency
//! histogram (time of reception − kernel timestamp).

#![forbid(unsafe_code)]

use std::process::ExitCode;

#[cfg(target_os = "linux")]
fn run() -> ExitCode {
    use bend_ctl::{EventKind, InputEvent, Io, WaitUntil};
    use bend_io_linux::edge::Source;
    use bend_io_linux::{
        IoOptions, LinuxIo, PinConfig, RtConfig, monotonic_us, rt, startup_warnings,
    };
    use enc_probe::{Args, Parsed, ProbeStats, USAGE};

    let args = match Args::parse(std::env::args().skip(1)) {
        Ok(Parsed::Run(a)) => a,
        Ok(Parsed::Help) => {
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Err(e) => {
            eprintln!("Fehler: {e}\n\n{USAGE}");
            return ExitCode::FAILURE;
        }
    };
    let pins = PinConfig {
        chip: args.chip.clone(),
        consumer: "enc-probe".to_owned(),
        ..PinConfig::default()
    };
    for w in startup_warnings(&pins) {
        eprintln!("Warnung: {w}");
    }
    let mut io = match LinuxIo::open(&pins, IoOptions::default()) {
        Ok(io) => io,
        Err(e) => {
            eprintln!("Fehler: {e}");
            return ExitCode::FAILURE;
        }
    };
    if args.rt {
        for w in rt::apply(&RtConfig::default()) {
            eprintln!("Warnung: {w}");
        }
    }
    let levels = match io.read_levels() {
        Ok(l) => l,
        Err(e) => {
            eprintln!("Fehler: {e}");
            return ExitCode::FAILURE;
        }
    };
    let mut stats = ProbeStats::new(&levels);
    println!(
        "Messe {} s auf {} (Winkel A/B = GPIO{}/{}, Länge A/B = GPIO{}/{}) …",
        args.seconds,
        pins.chip.display(),
        pins.angle_a,
        pins.angle_b,
        pins.length_a,
        pins.length_b
    );

    let start = monotonic_us();
    let end = start.saturating_add(args.seconds.saturating_mul(1_000_000));
    let mut next_print = start + 1_000_000;
    let mut buf = [InputEvent::default(); 256];
    loop {
        let now = monotonic_us();
        if now >= end {
            break;
        }
        let until = end.min(next_print);
        let n = match io.wait(
            WaitUntil {
                deadline: Some(until),
                tick: until,
            },
            &mut buf,
        ) {
            Ok(n) => n,
            Err(e) => {
                eprintln!("Fehler: {e}");
                return ExitCode::FAILURE;
            }
        };
        let now = monotonic_us();
        let mut shutdown = false;
        for ev in buf.iter().take(n) {
            shutdown |= ev.kind == EventKind::Shutdown;
            stats.record(ev, now);
        }
        if shutdown {
            println!("Abgebrochen.");
            break;
        }
        if now >= next_print {
            println!("{}", stats.progress());
            next_print += 1_000_000;
        }
    }
    let elapsed = monotonic_us().saturating_sub(start);
    let st = io.edge_stats();
    print!(
        "\n{}",
        stats.report(
            elapsed,
            (st.seq_lost(Source::Angle), st.seq_lost(Source::Length))
        )
    );
    println!(
        "A/B-Reihenfolge mehrdeutig (< {} ns Abstand, als Verlust gewertet): Winkel {}, Länge {}",
        pins.encoder_reorder_window_ns,
        st.reordered(Source::Angle),
        st.reordered(Source::Length)
    );
    ExitCode::SUCCESS
}

#[cfg(not(target_os = "linux"))]
fn run() -> ExitCode {
    eprintln!(
        "enc-probe läuft nur unter Linux auf dem Raspberry Pi.\n\n{}",
        enc_probe::USAGE
    );
    ExitCode::FAILURE
}

fn main() -> ExitCode {
    run()
}
