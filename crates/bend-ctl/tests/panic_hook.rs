//! The panic hook switches the relays off (own test binary: the hook is
//! process-global).

use bend_core::Relays;
use bend_ctl::sim::{SimClock, SimConfig, SimIo};
use bend_ctl::{Io, install_relays_off_panic_hook};

#[test]
fn panic_hook_switches_relays_off() {
    let (mut io, sim) = SimIo::new(SimConfig {
        clock: SimClock::Virtual,
        ..SimConfig::default()
    });
    io.set_relays(Relays::Down).expect("relays");
    assert_eq!(sim.relays(), Relays::Down);
    install_relays_off_panic_hook(Box::new(io.relay_kill().expect("kill")));
    let r = std::thread::spawn(|| -> u8 { panic!("injected panic") }).join();
    assert!(r.is_err());
    assert_eq!(sim.relays(), Relays::Off);
    assert_eq!(sim.relay_kills(), 1);
}
