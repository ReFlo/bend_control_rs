//! Real-time part: the shared [`Controller`], the 10 kHz tick interrupt,
//! the remote stop interrupt and direct relay register access.
//!
//! Interrupt priorities (lower number = more urgent):
//!
//! | Priority | Interrupt                         |
//! |----------|-----------------------------------|
//! | P0       | EXTI15_10 – remote STOP           |
//! | P1       | TIM2 – 10 kHz control tick        |
//! | P6       | time driver (TIM3), DMA, USART2, USB |
//! | thread   | link tasks, watchdog loop         |
//!
//! All accesses to the controller go through a `critical_section::Mutex`
//! (single core: interrupts disabled for a few µs). The relays are written
//! *inside* that critical section, so a STOP interrupt can never be
//! overwritten by a tick that computed its relay state before the stop.

use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};

use bend_core::Relays;
use bend_mcu::{Controller, Inputs, TICK_HZ};
use critical_section::{CriticalSection, Mutex};
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::pac;
use embassy_stm32::pac::exti::regs::Lines;
use embassy_stm32::pac::gpio::regs::Bsrr;
use embassy_stm32::pac::gpio::vals::{CnfOut, Mode};
use embassy_stm32::pac::timer::regs::SrGp16;
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::low_level::{RoundTo, Timer};
use embassy_stm32::{Peri, peripherals};
use embassy_time::Instant;

use crate::pins;

static CONTROLLER: Mutex<RefCell<Option<Controller>>> = Mutex::new(RefCell::new(None));

/// Number of executed control ticks (wrapping). The watchdog loop only
/// feeds the IWDG while this advances.
pub static TICKS: AtomicU32 = AtomicU32::new(0);

/// EXTI lines 10..=15 (handled by `EXTI15_10`).
const EXTI_10_15: u32 = 0xFC00;

/// Microseconds since reset (embassy time driver, callable from any
/// interrupt priority).
pub fn now_us() -> u64 {
    Instant::now().as_micros()
}

/// Installs the controller; must happen before the interrupts are enabled.
pub fn install(controller: Controller) {
    critical_section::with(|cs| {
        let _previous = CONTROLLER.borrow(cs).replace(Some(controller));
    });
}

/// Runs `f` on the controller. `None` if it is not installed (or, which
/// cannot happen on a single core, already borrowed).
pub fn with<R>(cs: CriticalSection<'_>, f: impl FnOnce(&mut Controller) -> R) -> Option<R> {
    let mut guard = CONTROLLER.borrow(cs).try_borrow_mut().ok()?;
    guard.as_mut().map(f)
}

/// Writes both relay outputs with one `BSRR` store.
pub fn drive_relays(relays: Relays) {
    let (up, down) = relays.levels();
    let mut v = Bsrr(0);
    v.set_bs(pins::RELAY_UP, up);
    v.set_br(pins::RELAY_UP, !up);
    v.set_bs(pins::RELAY_DOWN, down);
    v.set_br(pins::RELAY_DOWN, !down);
    pins::PORT_B.bsrr().write_value(v);
}

/// Switches both relays off (register access only; also used by the
/// panic handler).
pub fn relays_off() {
    drive_relays(Relays::Off);
}

/// Very first action after reset, before clocks and HAL are set up:
/// drives the relay pins low and makes them push-pull outputs. Until this
/// runs (and during any reset) the pins are floating inputs, so the
/// external pull-downs keep the relay drivers off.
pub fn preinit_relay_pins() {
    pac::RCC.apb2enr().modify(|w| w.set_gpioben(true));
    relays_off();
    pins::PORT_B.cr(1).modify(|w| {
        for pin in [pins::RELAY_UP, pins::RELAY_DOWN] {
            w.set_mode(pin - 8, Mode::OUTPUT2MHZ);
            w.set_cnf_out(pin - 8, CnfOut::PUSH_PULL);
        }
    });
}

/// Samples the remote inputs (active low).
fn read_inputs() -> Inputs {
    let idr = pins::PORT_B.idr().read().0;
    Inputs {
        remote_stop: idr & (1 << pins::REMOTE_STOP) == 0,
        remote_start: idr & (1 << pins::REMOTE_START) == 0,
    }
}

/// Configures EXTI14 (falling edge of remote STOP) and enables its
/// interrupt at the highest priority.
pub fn enable_remote_stop_interrupt() {
    critical_section::with(|_| {
        pac::AFIO
            .exticr(pins::REMOTE_STOP / 4)
            .modify(|w| w.set_exti(pins::REMOTE_STOP % 4, pins::EXTI_PORT_B));
        pac::EXTI
            .rtsr(0)
            .modify(|w| w.set_line(pins::REMOTE_STOP, false));
        pac::EXTI
            .ftsr(0)
            .modify(|w| w.set_line(pins::REMOTE_STOP, true));
        pac::EXTI.pr(0).write_value(Lines(1 << pins::REMOTE_STOP));
        pac::EXTI
            .imr(0)
            .modify(|w| w.set_line(pins::REMOTE_STOP, true));
    });
    interrupt::EXTI15_10.set_priority(Priority::P0);
    interrupt::EXTI15_10.unpend();
    // SAFETY: enabling an interrupt is unsafe because it could break
    // critical sections that rely on that interrupt being masked. All
    // shared state of the handler is accessed through
    // `critical_section::Mutex` (single-core implementation: PRIMASK), and
    // the controller is installed before this call.
    unsafe { interrupt::EXTI15_10.enable() };
}

/// Starts TIM2 as the 10 kHz control tick. The returned timer must be
/// kept alive (dropping it would stop the timer clock).
pub fn start_tick(tim: Peri<'static, peripherals::TIM2>) -> Timer<'static, peripherals::TIM2> {
    let timer = Timer::new(tim);
    timer.set_frequency(Hertz(TICK_HZ), RoundTo::Slower);
    timer.generate_update_event();
    timer.clear_update_interrupt();
    timer.enable_update_interrupt(true);
    interrupt::TIM2.set_priority(Priority::P1);
    interrupt::TIM2.unpend();
    // SAFETY: see `enable_remote_stop_interrupt`.
    unsafe { interrupt::TIM2.enable() };
    timer.start();
    timer
}

/// 10 kHz control tick.
#[interrupt]
fn TIM2() {
    // Clear the update flag (rc_w0: writing 0 clears, TIM2 uses no other
    // flag).
    pac::TIM2.sr().write_value(SrGp16(0));
    let raw_angle = pac::TIM4.cnt().read().cnt();
    let raw_length = pac::TIM1.cnt().read().cnt();
    let inputs = read_inputs();
    let now = now_us();
    let done = critical_section::with(|cs| {
        with(cs, |c| {
            drive_relays(c.tick(now, raw_angle, raw_length, inputs))
        })
    });
    if done.is_none() {
        relays_off();
    }
    TICKS.fetch_add(1, Ordering::Relaxed);
}

/// Remote STOP: first falling edge switches the relays off at once.
#[interrupt]
fn EXTI15_10() {
    let pending = pac::EXTI.pr(0).read().0 & EXTI_10_15;
    pac::EXTI.pr(0).write_value(Lines(pending));
    if pending & (1 << pins::REMOTE_STOP) != 0 {
        relays_off();
        critical_section::with(|cs| {
            let _ = with(cs, |c| drive_relays(c.remote_stop()));
        });
    }
}
