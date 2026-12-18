//! Pin assignment of the Blue Pill (STM32F103C8T6). The wiring table is in
//! `README.md`.
//!
//! The typed peripherals in [`Board`] and the raw register constants below
//! must describe the same pins: the interrupt handlers and the panic
//! handler access the GPIO registers directly (one register write, no
//! driver state), the drivers are created from [`Board`].
//!
//! | Function            | Pin  | 5 V tolerant | Peripheral        |
//! |---------------------|------|--------------|-------------------|
//! | Angle encoder A / B | PB6 / PB7 | yes     | TIM4 CH1 / CH2    |
//! | Length encoder A / B| PA8 / PA9 | yes     | TIM1 CH1 / CH2    |
//! | Relay UP            | PB12 | yes          | GPIO push-pull    |
//! | Relay DOWN          | PB13 | yes          | GPIO push-pull    |
//! | Remote STOP         | PB14 | yes          | GPIO + EXTI14     |
//! | Remote START        | PB15 | yes          | GPIO (polled)     |
//! | UART TX / RX        | PA2 / PA3 | **no**  | USART2 (DMA1 CH7 / CH6) |
//! | USB D- / D+         | PA11 / PA12 | yes   | USB FS            |
//! | Status LED          | PC13 | no           | GPIO, active low  |

use embassy_stm32::pac;
use embassy_stm32::pac::gpio::Gpio;
use embassy_stm32::{Peri, Peripherals, peripherals};

/// Port of the relay outputs and of the remote inputs.
pub const PORT_B: Gpio = pac::GPIOB;
/// Relay "beam up" (PB12), high = on.
pub const RELAY_UP: usize = 12;
/// Relay "beam down" (PB13), high = on.
pub const RELAY_DOWN: usize = 13;
/// Remote stop (PB14), active low, internal pull-up, EXTI line 14.
pub const REMOTE_STOP: usize = 14;
/// Remote start (PB15), active low, internal pull-up.
pub const REMOTE_START: usize = 15;
/// Port code of GPIOB in `AFIO_EXTICRx`.
pub const EXTI_PORT_B: u8 = 1;

/// The peripherals used by the firmware.
pub struct Board {
    /// Relay "beam up".
    pub relay_up: Peri<'static, peripherals::PB12>,
    /// Relay "beam down".
    pub relay_down: Peri<'static, peripherals::PB13>,
    /// Remote stop input.
    pub remote_stop: Peri<'static, peripherals::PB14>,
    /// Remote start input.
    pub remote_start: Peri<'static, peripherals::PB15>,
    /// Angle encoder timer.
    pub angle_tim: Peri<'static, peripherals::TIM4>,
    /// Angle encoder track A.
    pub angle_a: Peri<'static, peripherals::PB6>,
    /// Angle encoder track B.
    pub angle_b: Peri<'static, peripherals::PB7>,
    /// Length encoder timer.
    pub length_tim: Peri<'static, peripherals::TIM1>,
    /// Length encoder track A.
    pub length_a: Peri<'static, peripherals::PA8>,
    /// Length encoder track B.
    pub length_b: Peri<'static, peripherals::PA9>,
    /// 10 kHz control tick.
    pub tick_tim: Peri<'static, peripherals::TIM2>,
    /// Independent watchdog.
    pub iwdg: Peri<'static, peripherals::IWDG>,
    /// Status LED.
    pub led: Peri<'static, peripherals::PC13>,
    /// Host link.
    pub link: LinkPins,
}

/// Peripherals of the UART link.
#[cfg(feature = "uart")]
pub struct LinkPins {
    /// USART2.
    pub usart: Peri<'static, peripherals::USART2>,
    /// USART2 TX (to Pi GPIO15 / RXD).
    pub tx: Peri<'static, peripherals::PA2>,
    /// USART2 RX (from Pi GPIO14 / TXD).
    pub rx: Peri<'static, peripherals::PA3>,
    /// TX DMA channel.
    pub tx_dma: Peri<'static, peripherals::DMA1_CH7>,
    /// RX DMA channel.
    pub rx_dma: Peri<'static, peripherals::DMA1_CH6>,
}

/// Peripherals of the USB link.
#[cfg(feature = "usb")]
pub struct LinkPins {
    /// USB FS device.
    pub usb: Peri<'static, peripherals::USB>,
    /// D+.
    pub dp: Peri<'static, peripherals::PA12>,
    /// D-.
    pub dm: Peri<'static, peripherals::PA11>,
}

impl Board {
    /// Takes the used peripherals.
    pub fn new(p: Peripherals) -> Self {
        Self {
            relay_up: p.PB12,
            relay_down: p.PB13,
            remote_stop: p.PB14,
            remote_start: p.PB15,
            angle_tim: p.TIM4,
            angle_a: p.PB6,
            angle_b: p.PB7,
            length_tim: p.TIM1,
            length_a: p.PA8,
            length_b: p.PA9,
            tick_tim: p.TIM2,
            iwdg: p.IWDG,
            led: p.PC13,
            #[cfg(feature = "uart")]
            link: LinkPins {
                usart: p.USART2,
                tx: p.PA2,
                rx: p.PA3,
                tx_dma: p.DMA1_CH7,
                rx_dma: p.DMA1_CH6,
            },
            #[cfg(feature = "usb")]
            link: LinkPins {
                usb: p.USB,
                dp: p.PA12,
                dm: p.PA11,
            },
        }
    }
}
