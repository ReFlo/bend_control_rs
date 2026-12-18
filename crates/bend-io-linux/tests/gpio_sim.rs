//! Integration tests of [`LinuxIo`] against a simulated GPIO chip
//! (`gpio-sim` kernel module, Linux >= 5.17). Ignored by default because
//! they need root and the module; run them on a Linux box (or the Pi) with
//!
//! ```sh
//! sudo modprobe gpio-sim
//! cargo test -p bend-io-linux --test gpio_sim --no-run
//! sudo -E "$(command -v cargo)" test -p bend-io-linux --test gpio_sim -- --ignored --test-threads=1
//! ```
//!
//! The `gpiosim` crate creates a 32-line chip through configfs
//! (`/sys/kernel/config/gpio-sim`), the tests drive its input lines with the
//! simulated pull and read back the relay outputs.

#![cfg(target_os = "linux")]

use std::time::{Duration, Instant};

use bend_api::{Backend, Machine, MachineParams};
use bend_core::quad::Line;
use bend_core::{Relays, Settings};
use bend_ctl::{Axis, EventKind, InputEvent, Io, RelayKill, WaitUntil, Waker};
use bend_io_linux::edge::Source;
use bend_io_linux::{
    Bias, GpioOptions, IoOptions, LinuxIo, PinConfig, RtConfig, monotonic_us,
    relays_off_standalone, spawn_gpio_with,
};
use gpiosim::{Level, Simpleton};

const OPTS: IoOptions = IoOptions {
    handle_signals: false,
    check_consumers: true,
};

fn setup() -> (Simpleton, PinConfig) {
    let sim = Simpleton::new(32);
    let pins = PinConfig {
        chip: sim.dev_path().clone(),
        consumer: "bend-test".to_owned(),
        // gpio-sim lines idle low; no bias so the test controls them.
        encoder_bias: Bias::AsIs,
        ..PinConfig::default()
    };
    (sim, pins)
}

/// Waits up to `ms` for events and returns everything that arrived until
/// the first non-empty batch (plus a short grace period).
fn events(io: &mut LinuxIo, ms: u64) -> Vec<InputEvent> {
    let mut buf = [InputEvent::default(); 64];
    let mut all = Vec::new();
    let end = monotonic_us() + ms * 1000;
    loop {
        let now = monotonic_us();
        if now >= end {
            break;
        }
        let n = io
            .wait(
                WaitUntil {
                    deadline: Some(end),
                    tick: end,
                },
                &mut buf,
            )
            .expect("wait");
        all.extend_from_slice(&buf[..n]);
        if !all.is_empty() {
            std::thread::sleep(Duration::from_millis(5));
            let n = io
                .wait(
                    WaitUntil {
                        deadline: Some(0),
                        tick: 0,
                    },
                    &mut buf,
                )
                .expect("wait");
            all.extend_from_slice(&buf[..n]);
            break;
        }
    }
    all
}

fn kinds(ev: &[InputEvent]) -> Vec<EventKind> {
    ev.iter().map(|e| e.kind).collect()
}

#[test]
#[ignore = "needs root and the gpio-sim kernel module"]
fn relays_are_written_atomically_and_killed() {
    let (sim, pins) = setup();
    let mut io = LinuxIo::open(&pins, OPTS).expect("open");
    assert_eq!(sim.get_level(20).unwrap(), Level::Low);
    assert_eq!(sim.get_level(21).unwrap(), Level::Low);
    io.set_relays(Relays::Up).unwrap();
    assert_eq!(sim.get_level(20).unwrap(), Level::High);
    assert_eq!(sim.get_level(21).unwrap(), Level::Low);
    io.set_relays(Relays::Down).unwrap();
    assert_eq!(sim.get_level(20).unwrap(), Level::Low);
    assert_eq!(sim.get_level(21).unwrap(), Level::High);
    let kill = io.relay_kill().unwrap();
    std::thread::spawn(move || kill.relays_off())
        .join()
        .unwrap();
    assert_eq!(sim.get_level(21).unwrap(), Level::Low);
}

#[test]
#[ignore = "needs root and the gpio-sim kernel module"]
fn encoder_and_remote_edges() {
    let (sim, pins) = setup();
    let mut io = LinuxIo::open(&pins, OPTS).expect("open");
    let _ = events(&mut io, 20);

    sim.pullup(15).unwrap();
    let ev = events(&mut io, 500);
    assert_eq!(
        kinds(&ev),
        [EventKind::Encoder {
            axis: Axis::Angle,
            line: Line::A,
            level: true,
            gap: false
        }]
    );
    let t0 = monotonic_us();
    assert!(ev[0].t_us <= t0 && t0 - ev[0].t_us < 500_000);

    sim.pullup(19).unwrap();
    let ev = events(&mut io, 500);
    assert_eq!(
        kinds(&ev),
        [EventKind::Encoder {
            axis: Axis::Length,
            line: Line::B,
            level: true,
            gap: false
        }]
    );
    let lv = io.read_levels().unwrap();
    assert_eq!(lv.angle, (true, false));
    assert_eq!(lv.length, (false, true));
    // Pull-up of the remote inputs: not pressed.
    assert!(!lv.remote_start);
    assert!(!lv.remote_stop);

    sim.pulldown(24).unwrap();
    assert_eq!(kinds(&events(&mut io, 500)), [EventKind::RemoteStop]);
    assert!(io.read_levels().unwrap().remote_stop);
    sim.pullup(24).unwrap();
    // Releasing produces no event.
    assert!(events(&mut io, 50).is_empty());
    sim.pulldown(23).unwrap();
    assert_eq!(kinds(&events(&mut io, 500)), [EventKind::RemoteStart]);
    let st = io.edge_stats();
    assert_eq!(st.seq_lost, [0, 0, 0]);
}

#[test]
#[ignore = "needs root and the gpio-sim kernel module"]
fn timer_and_waker() {
    let (_sim, pins) = setup();
    let mut io = LinuxIo::open(&pins, OPTS).expect("open");
    let _ = events(&mut io, 20);
    let mut buf = [InputEvent::default(); 8];
    let start = Instant::now();
    let t = monotonic_us() + 3000;
    let n = io
        .wait(
            WaitUntil {
                deadline: Some(t),
                tick: t + 1_000_000,
            },
            &mut buf,
        )
        .unwrap();
    assert_eq!(n, 0);
    assert!(monotonic_us() >= t);
    assert!(start.elapsed() < Duration::from_millis(500));

    let waker = io.waker().unwrap();
    let h = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(20));
        waker.wake();
    });
    let far = monotonic_us() + 5_000_000;
    let n = io
        .wait(
            WaitUntil {
                deadline: None,
                tick: far,
            },
            &mut buf,
        )
        .unwrap();
    h.join().unwrap();
    assert_eq!(kinds(&buf[..n]), [EventKind::Wake]);
}

#[test]
#[ignore = "needs root and the gpio-sim kernel module"]
fn busy_lines_and_standalone_switch_off() {
    let (sim, pins) = setup();
    let mut io = LinuxIo::open(&pins, OPTS).expect("open");
    io.set_relays(Relays::Up).unwrap();
    let err = LinuxIo::open(&pins, OPTS).expect_err("lines are busy");
    assert!(err.to_string().contains("bereits"), "{err}");
    // The running instance holds the lines.
    assert!(relays_off_standalone(&pins).is_err());
    drop(io);
    relays_off_standalone(&pins).expect("lines free again");
    assert_eq!(sim.get_level(20).unwrap(), Level::Low);
}

/// Reads until nothing arrives for 100 ms.
fn drain_all(io: &mut LinuxIo) -> Vec<InputEvent> {
    let mut all = Vec::new();
    loop {
        let e = events(io, 100);
        if e.is_empty() {
            return all;
        }
        all.extend(e);
    }
}

#[test]
#[ignore = "needs root and the gpio-sim kernel module"]
fn kernel_fifo_overflow_is_reported_as_gap() {
    let (sim, pins) = setup();
    let pins = PinConfig {
        event_buffer: 16,
        ..pins
    };
    let mut io = LinuxIo::open(&pins, OPTS).expect("open");
    let _ = drain_all(&mut io);
    // 40 edges on angle A while nobody reads: the 16-event FIFO overflows.
    for _ in 0..20 {
        sim.pullup(15).unwrap();
        sim.pulldown(15).unwrap();
    }
    std::thread::sleep(Duration::from_millis(50));
    let ev = drain_all(&mut io);
    let st = io.edge_stats();
    assert!(st.events(Source::Angle) <= 16, "{st:?}");
    assert!(
        st.events(Source::Angle) + st.seq_lost(Source::Angle) > 16,
        "no overflow happened: {st:?}"
    );
    assert!(st.gaps(Source::Angle) >= 1, "{st:?}");
    assert!(
        ev.iter()
            .any(|e| matches!(e.kind, EventKind::Encoder { gap: true, .. })),
        "{ev:?}"
    );
}

fn params() -> MachineParams {
    let kv = [
        ("offset_0", "68.0"),
        ("offset_1", "700.0"),
        ("offset_2", "438.0"),
        ("offset_3", "1138.0"),
        ("max_angle", "120"),
    ];
    Settings::load(
        |k| kv.iter().find(|(kk, _)| *kk == k).map(|(_, v)| *v),
        |_| {},
    )
    .expect("valid settings")
    .machine_params()
}

fn wait_for(m: &impl Machine, what: &str, f: impl Fn(&bend_api::Snapshot) -> bool) {
    let start = Instant::now();
    loop {
        let s = m.snapshot();
        if f(&s) {
            return;
        }
        assert!(start.elapsed() < Duration::from_secs(2), "{what}: {s:?}");
        std::thread::sleep(Duration::from_millis(5));
    }
}

#[test]
#[ignore = "needs root and the gpio-sim kernel module"]
fn control_machine_runs_on_gpio_sim() {
    let (sim, pins) = setup();
    let opts = GpioOptions {
        io: OPTS,
        rt: RtConfig::NONE,
        ..GpioOptions::default()
    };
    let mut m = spawn_gpio_with(params(), &pins, &opts).expect("spawn");
    wait_for(&m, "running", |s| s.link_ok);
    assert_eq!(m.snapshot().backend, Some(Backend::Gpio));

    // One full quadrature cycle forward (A leads B): +4 counts.
    for (line, up) in [(15, true), (18, true), (15, false), (18, false)] {
        if up {
            sim.pullup(line).unwrap();
        } else {
            sim.pulldown(line).unwrap();
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    wait_for(&m, "angle +4", |s| s.angle == 4);
    assert_eq!(m.snapshot().lost_edges_angle, 0);

    sim.pulldown(24).unwrap();
    wait_for(&m, "remote STOP seen", |s| s.remote_stop);

    m.shutdown();
    assert!(!m.snapshot().link_ok);
    assert_eq!(sim.get_level(20).unwrap(), Level::Low);
    assert_eq!(sim.get_level(21).unwrap(), Level::Low);
}
