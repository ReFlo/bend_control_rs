//! The panic hook switches the relays off through the independent path and
//! sends `Stop` to the machine.

use std::sync::Arc;
use std::sync::atomic::{AtomicU32, Ordering};

use bend_api::Cmd;
use bend_ctl::RelayKill;
use bend_hmi::backend::{emergency_stop, install_panic_hook};
use bend_hmi::controller::{lock_machine, share};
use bend_hmi::testing::FakeMachine;

#[derive(Clone, Default)]
struct CountingKill(Arc<AtomicU32>);

impl RelayKill for CountingKill {
    fn relays_off(&self) {
        self.0.fetch_add(1, Ordering::SeqCst);
    }
}

fn boom(v: u32) -> u32 {
    if v > 0 {
        panic!("Testpanik");
    }
    v
}

#[test]
fn panic_switches_off_and_sends_stop() {
    let fake = FakeMachine::new();
    let machine = share(fake.clone());
    let kill = CountingKill::default();
    install_panic_hook(machine.clone(), Some(Box::new(kill.clone())));

    let r = std::panic::catch_unwind(|| boom(1));
    assert!(r.is_err());
    assert_eq!(kill.0.load(Ordering::SeqCst), 1);
    assert_eq!(fake.sent(), vec![Cmd::Stop]);

    // While the machine lock is held (panic on the GUI thread inside a
    // machine call) the relays are still switched off, nothing blocks.
    {
        let _guard = lock_machine(&machine);
        emergency_stop(&machine, Some(&kill as &dyn RelayKill));
    }
    assert_eq!(kill.0.load(Ordering::SeqCst), 2);
    assert_eq!(fake.sent(), vec![Cmd::Stop]);
    let _ = std::panic::take_hook();
}
