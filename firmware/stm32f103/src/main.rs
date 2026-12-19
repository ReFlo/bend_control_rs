//! Firmware of the STM32F103C8T6 ("Blue Pill") real-time co-processor of
//! the bend control (variant B).
//!
//! * Both encoders are counted by hardware timers in encoder mode x4
//!   (TIM4: angle, TIM1: length) with the input filter enabled, so no
//!   edge is lost however fast the beam or the stop is moved.
//! * A 10 kHz timer interrupt (TIM2) extends the 16-bit counters, runs the
//!   bend sequencer of `bend-core` and drives the relays.
//! * Remote STOP switches the relays off directly in its EXTI interrupt.
//! * The Raspberry Pi talks to the firmware over USART2 (feature `uart`,
//!   default) or USB CDC-ACM (feature `usb`) with the `bend-proto` frames.
//! * The independent watchdog (≈100 ms) is fed by the main loop only while
//!   the control tick runs; the panic, HardFault and default handlers
//!   switch the relays off.
//!
//! All decisions are made in `bend_mcu::Controller`, which is unit-tested
//! on the PC; this crate only connects it to the hardware.

#![no_std]
#![no_main]
#![deny(unsafe_op_in_unsafe_fn)]

#[cfg(all(feature = "uart", feature = "usb"))]
compile_error!("enable exactly one of the features `uart` and `usb`");
#[cfg(not(any(feature = "uart", feature = "usb")))]
compile_error!("enable one of the features `uart` (default) or `usb`");

mod control;
mod link;
mod pins;

use core::sync::atomic::Ordering;

use bend_core::BendResult;
use bend_mcu::Controller;
use cortex_m_rt::{ExceptionFrame, exception};
use embassy_executor::Spawner;
use embassy_stm32::gpio::{AfioRemap, AfioRemapBool, Input, Level, Output, Pull, Speed};
use embassy_stm32::interrupt::{self, InterruptExt, Priority};
use embassy_stm32::pac;
use embassy_stm32::pac::timer::vals::FilterValue;
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::qei::{self, Qei, QeiMode};
use embassy_stm32::timer::{Ch1, Ch2};
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_time::Timer;

/// Firmware version reported in `McuMsg::Hello` (from `Cargo.toml`).
const FIRMWARE: (u8, u8, u8) = bend_mcu::firmware_version(
    env!("CARGO_PKG_VERSION_MAJOR"),
    env!("CARGO_PKG_VERSION_MINOR"),
    env!("CARGO_PKG_VERSION_PATCH"),
);

/// Encoder input filter: 8 equal samples at 72 MHz / 8 (≈ 0.9 µs), i.e.
/// pulses shorter than that are ignored; edges up to several 100 kHz pass.
const ENCODER_FILTER: FilterValue = FilterValue::FDTS_DIV8_N8;
/// Independent watchdog timeout.
const IWDG_TIMEOUT_US: u32 = 100_000;
/// Period of the watchdog loop.
const WATCHDOG_PERIOD_MS: u64 = 20;
/// The tick must have run at least this often per watchdog period (200
/// expected at 10 kHz) for the watchdog to be fed.
const MIN_TICKS_PER_PERIOD: u32 = 100;

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // Relays off before anything else (clocks still at reset values).
    control::preinit_relay_pins();
    let watchdog_reset = pac::RCC.csr().read().iwdgrstf();
    pac::RCC.csr().modify(|w| w.set_rmvf(true));

    let board = pins::Board::new(embassy_stm32::init(clock_config()));
    // Now owned by the HAL; same levels as in `preinit_relay_pins`.
    let _relay_up = Output::new(board.relay_up, Level::Low, Speed::Low);
    let _relay_down = Output::new(board.relay_down, Level::Low, Speed::Low);
    let _remote_stop = Input::new(board.remote_stop, Pull::Up);
    let _remote_start = Input::new(board.remote_start, Pull::Up);
    let mut led = Output::new(board.led, Level::High, Speed::Low);

    // Encoder mode 3 = count on both edges of both tracks (x4).
    let encoder = qei::Config {
        ch1_pull: Pull::Up,
        ch2_pull: Pull::Up,
        mode: QeiMode::Mode3,
        auto_reload: u16::MAX,
    };
    let _angle = Qei::new::<Ch1, Ch2, AfioRemapBool<false>>(
        board.angle_tim,
        board.angle_a,
        board.angle_b,
        encoder,
    );
    let _length = Qei::new::<Ch1, Ch2, AfioRemap<0>>(
        board.length_tim,
        board.length_a,
        board.length_b,
        encoder,
    );
    pac::TIM4.ccmr_input(0).modify(|w| {
        w.set_icf(0, ENCODER_FILTER);
        w.set_icf(1, ENCODER_FILTER);
    });
    pac::TIM1.ccmr_input(0).modify(|w| {
        w.set_icf(0, ENCODER_FILTER);
        w.set_icf(1, ENCODER_FILTER);
    });

    let mut controller = Controller::new(
        pac::TIM4.cnt().read().cnt(),
        pac::TIM1.cnt().read().cnt(),
        FIRMWARE,
    );
    if watchdog_reset {
        // Report the reset; a latched fault blocks starts until the
        // operator acknowledges it.
        controller.abort(BendResult::Watchdog);
    }
    control::install(controller);

    // Everything owned by embassy runs below the control interrupts.
    interrupt::TIM3.set_priority(Priority::P6);
    control::enable_remote_stop_interrupt();
    let _tick = control::start_tick(board.tick_tim);

    #[cfg(feature = "uart")]
    let link_started = link::start(&spawner, board.link);
    #[cfg(feature = "usb")]
    let link_started = link::start(&spawner, board.link).await;

    let mut watchdog = IndependentWatchdog::new(board.iwdg, IWDG_TIMEOUT_US);
    watchdog.unleash();

    let mut last_ticks = control::TICKS.load(Ordering::Relaxed);
    let mut periods: u32 = 0;
    loop {
        Timer::after_millis(WATCHDOG_PERIOD_MS).await;
        let ticks = control::TICKS.load(Ordering::Relaxed);
        if ticks.wrapping_sub(last_ticks) >= MIN_TICKS_PER_PERIOD {
            watchdog.pet();
        }
        last_ticks = ticks;

        // Status LED: slow blink with host link, fast blink without.
        periods = periods.wrapping_add(1);
        let link_up = link_started
            && critical_section::with(|cs| control::with(cs, |c| c.link_up())).unwrap_or(false);
        let half_period = if link_up { 25 } else { 5 };
        if periods.is_multiple_of(half_period) {
            led.toggle();
        }
    }
}

/// 8 MHz crystal, PLL x9 = 72 MHz, APB1 36 MHz (timers 72 MHz), USB 48 MHz.
fn clock_config() -> embassy_stm32::Config {
    use embassy_stm32::rcc::{
        AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPreDiv, PllSource, Sysclk,
    };
    let mut config = embassy_stm32::Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll = Some(Pll {
        src: PllSource::HSE,
        prediv: PllPreDiv::DIV1,
        mul: PllMul::MUL9,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV1;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.apb2_pre = APBPrescaler::DIV1;
    config.bdma_interrupt_priority = Priority::P6;
    config
}

/// Hard fault (stack overflow, bus fault, escalated MemManage / UsageFault,
/// ...): relays off at once, then wait for the watchdog reset. Runs at
/// priority -1, so neither the tick nor the STOP interrupt can switch a
/// relay on again. Without this handler cortex-m-rt's default `loop {}`
/// would keep the relays in their last state until the IWDG fires.
#[exception]
unsafe fn HardFault(_frame: &ExceptionFrame) -> ! {
    control::relays_off();
    loop {
        core::hint::spin_loop();
    }
}

/// Any interrupt or exception without a handler of its own: interrupts
/// off (so the tick cannot drive the relays again), relays off, wait for
/// the watchdog reset.
#[exception]
unsafe fn DefaultHandler(_irqn: i16) -> ! {
    cortex_m::interrupt::disable();
    control::relays_off();
    loop {
        core::hint::spin_loop();
    }
}

/// Relays off, interrupts off, wait for the watchdog reset.
#[panic_handler]
fn panic(_info: &core::panic::PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    control::relays_off();
    loop {
        core::hint::spin_loop();
    }
}
