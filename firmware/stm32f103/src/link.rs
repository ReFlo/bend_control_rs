//! Host link: receive task (bytes -> frames -> [`bend_mcu::Controller`])
//! and transmit task (events + status every `STATUS_PERIOD_MS`), over
//! USART2 with DMA (feature `uart`) or USB CDC-ACM (feature `usb`).

use bend_mcu::OutBatch;
use bend_proto::{FrameReader, HostMsg, MAX_FRAME, McuMsg, STATUS_PERIOD_MS, decode, encode};
use embassy_time::Duration;

use crate::control;

/// Period of the transmit task.
pub const TX_PERIOD: Duration = Duration::from_millis(STATUS_PERIOD_MS as u64);

/// Feeds received bytes through the frame reader into the controller.
/// Decoding happens outside the critical section.
pub fn on_rx_bytes(reader: &mut FrameReader, bytes: &[u8]) {
    for &b in bytes {
        if let Some(frame) = reader.push(b) {
            let msg = frame.and_then(decode::<HostMsg>);
            let now = control::now_us();
            critical_section::with(|cs| {
                let _ = control::with(cs, |c| control::drive_relays(c.on_frame(msg, now)));
            });
        }
    }
}

/// Counts a receive error reported by the UART (framing, noise, overrun).
#[cfg(feature = "uart")]
pub fn on_rx_error() {
    critical_section::with(|cs| {
        let _ = control::with(cs, |c| c.rx_error());
    });
}

/// Takes everything that is due for transmission.
pub fn take_outgoing() -> Option<OutBatch> {
    let now = control::now_us();
    critical_section::with(|cs| control::with(cs, |c| c.outgoing(now)))
}

/// Encodes one message; `None` if it does not fit (cannot happen, see the
/// `bend-proto` size test).
pub fn frame<'a>(msg: &McuMsg, buf: &'a mut [u8; MAX_FRAME]) -> Option<&'a [u8]> {
    encode(msg, buf).ok()
}

#[cfg(feature = "uart")]
pub use uart::start;

#[cfg(feature = "usb")]
pub use usb::start;

#[cfg(feature = "uart")]
mod uart {
    use bend_proto::{FrameReader, MAX_FRAME, UART_BAUD};
    use embassy_executor::Spawner;
    use embassy_stm32::gpio::Pull;
    use embassy_stm32::interrupt::{self, InterruptExt, Priority};
    use embassy_stm32::mode::Async;
    use embassy_stm32::usart::{self, RingBufferedUartRx, Uart, UartTx};
    use embassy_stm32::{bind_interrupts, dma, peripherals};
    use embassy_time::{Ticker, Timer};
    use static_cell::StaticCell;

    use crate::pins::LinkPins;

    bind_interrupts!(struct Irqs {
        USART2 => usart::InterruptHandler<peripherals::USART2>;
        DMA1_CHANNEL6 => dma::InterruptHandler<peripherals::DMA1_CH6>;
        DMA1_CHANNEL7 => dma::InterruptHandler<peripherals::DMA1_CH7>;
    });

    /// DMA ring buffer: about 5 ms of data at 921 600 Bd.
    const RX_DMA_LEN: usize = 512;
    static RX_DMA_BUF: StaticCell<[u8; RX_DMA_LEN]> = StaticCell::new();

    /// Sets up USART2 and spawns the link tasks. Returns `false` if the
    /// link could not be started (the machine then never gets parameters
    /// and refuses every start).
    pub fn start(spawner: &Spawner, pins: LinkPins) -> bool {
        let mut config = usart::Config::default();
        config.baudrate = UART_BAUD;
        // An unconnected or unpowered Pi must not look like a break
        // condition.
        config.rx_pull = Pull::Up;
        let Ok(uart) = Uart::new(
            pins.usart,
            pins.rx,
            pins.tx,
            pins.tx_dma,
            pins.rx_dma,
            Irqs,
            config,
        ) else {
            return false;
        };
        interrupt::USART2.set_priority(Priority::P6);
        let (tx, rx) = uart.split();
        let rx = rx.into_ring_buffered(RX_DMA_BUF.init([0; RX_DMA_LEN]));
        let (Ok(rx_task), Ok(tx_task)) = (rx_task(rx), tx_task(tx)) else {
            return false;
        };
        spawner.spawn(rx_task);
        spawner.spawn(tx_task);
        true
    }

    #[embassy_executor::task]
    async fn rx_task(mut rx: RingBufferedUartRx<'static>) {
        let mut reader = FrameReader::new();
        let mut buf = [0u8; 64];
        loop {
            match rx.read(&mut buf).await {
                Ok(n) => super::on_rx_bytes(&mut reader, buf.get(..n).unwrap_or(&[])),
                Err(_) => {
                    // Framing / noise / overrun: drop the partial frame.
                    // Reception restarts with the next read; the short
                    // pause keeps a permanently disturbed line (e.g. Pi
                    // switched off) from starving the executor.
                    reader = FrameReader::new();
                    super::on_rx_error();
                    Timer::after_millis(1).await;
                }
            }
        }
    }

    #[embassy_executor::task]
    async fn tx_task(mut tx: UartTx<'static, Async>) {
        let mut ticker = Ticker::every(super::TX_PERIOD);
        let mut buf = [0u8; MAX_FRAME];
        loop {
            ticker.next().await;
            let Some(batch) = super::take_outgoing() else {
                continue;
            };
            for msg in batch.as_slice() {
                if let Some(bytes) = super::frame(msg, &mut buf) {
                    let _ = tx.write(bytes).await;
                }
            }
        }
    }
}

#[cfg(feature = "usb")]
mod usb {
    use bend_proto::{FrameReader, MAX_FRAME};
    use embassy_executor::Spawner;
    use embassy_stm32::gpio::{Level, Output, Speed};
    use embassy_stm32::interrupt::{self, InterruptExt, Priority};
    use embassy_stm32::usb::Driver;
    use embassy_stm32::{bind_interrupts, peripherals, usb};
    use embassy_time::{Ticker, Timer};
    use embassy_usb::UsbDevice;
    use embassy_usb::class::cdc_acm::{CdcAcmClass, Receiver, Sender, State};
    use static_cell::StaticCell;

    use crate::pins::LinkPins;

    bind_interrupts!(struct Irqs {
        USB_LP_CAN1_RX0 => usb::InterruptHandler<peripherals::USB>;
    });

    type UsbDriver = Driver<'static, peripherals::USB>;

    /// Full-speed bulk packet size.
    const PACKET: u16 = 64;
    /// Frames are written in chunks shorter than a full packet, so every
    /// packet ends a transfer and no zero-length packet is needed.
    const CHUNK: usize = PACKET as usize - 1;

    static CONFIG_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS_DESC: StaticCell<[u8; 256]> = StaticCell::new();
    static CONTROL_BUF: StaticCell<[u8; 64]> = StaticCell::new();
    static CDC_STATE: StaticCell<State<'static>> = StaticCell::new();

    /// Sets up the USB CDC-ACM device and spawns the link tasks.
    pub async fn start(spawner: &Spawner, mut pins: LinkPins) -> bool {
        {
            // The Blue Pill has a fixed pull-up on D+. Pulling D+ low for
            // a moment makes the host re-enumerate after a reset.
            let _dp = Output::new(pins.dp.reborrow(), Level::Low, Speed::Low);
            Timer::after_millis(10).await;
        }
        let driver = Driver::new(pins.usb, Irqs, pins.dp, pins.dm);
        interrupt::USB_LP_CAN1_RX0.set_priority(Priority::P6);

        let mut config = embassy_usb::Config::new(0x16c0, 0x27dd);
        config.manufacturer = Some("bend_control_rs");
        config.product = Some("Schwenkbiege-Steuerung STM32");
        config.max_power = 100;
        config.max_packet_size_0 = 64;

        let mut builder = embassy_usb::Builder::new(
            driver,
            config,
            CONFIG_DESC.init([0; 256]),
            BOS_DESC.init([0; 256]),
            &mut [],
            CONTROL_BUF.init([0; 64]),
        );
        let class = CdcAcmClass::new(&mut builder, CDC_STATE.init(State::new()), PACKET);
        let device = builder.build();
        let (tx, rx) = class.split();

        let (Ok(dev_task), Ok(rx_task), Ok(tx_task)) =
            (device_task(device), rx_task(rx), tx_task(tx))
        else {
            return false;
        };
        spawner.spawn(dev_task);
        spawner.spawn(rx_task);
        spawner.spawn(tx_task);
        true
    }

    #[embassy_executor::task]
    async fn device_task(mut device: UsbDevice<'static, UsbDriver>) {
        device.run().await
    }

    #[embassy_executor::task]
    async fn rx_task(mut rx: Receiver<'static, UsbDriver>) {
        let mut buf = [0u8; PACKET as usize];
        loop {
            rx.wait_connection().await;
            let mut reader = FrameReader::new();
            while let Ok(n) = rx.read_packet(&mut buf).await {
                super::on_rx_bytes(&mut reader, buf.get(..n).unwrap_or(&[]));
            }
        }
    }

    #[embassy_executor::task]
    async fn tx_task(mut tx: Sender<'static, UsbDriver>) {
        let mut ticker = Ticker::every(super::TX_PERIOD);
        let mut buf = [0u8; MAX_FRAME];
        loop {
            tx.wait_connection().await;
            'connected: loop {
                ticker.next().await;
                let Some(batch) = super::take_outgoing() else {
                    continue;
                };
                for msg in batch.as_slice() {
                    let Some(bytes) = super::frame(msg, &mut buf) else {
                        continue;
                    };
                    for chunk in bytes.chunks(CHUNK) {
                        if tx.write_packet(chunk).await.is_err() {
                            break 'connected;
                        }
                    }
                }
            }
        }
    }
}
