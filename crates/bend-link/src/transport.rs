//! Byte transports between the host and the MCU.
//!
//! The link threads only need a [`Read`] half and a [`Write`] half. A
//! [`Connector`] produces a fresh pair on every (re)connect: the real one
//! opens a serial port ([`SerialConnector`]), the tests use an in-memory
//! pipe ([`crate::mem::MemConnector`]).

use std::io::{self, Read, Write};
use std::time::Duration;

use serialport::{ClearBuffer, DataBits, FlowControl, Parity, SerialPort, StopBits};

/// Read timeout of the serial port. Bounds how long the reader thread
/// needs to notice that its connection is being closed.
pub const SERIAL_READ_TIMEOUT: Duration = Duration::from_millis(10);

/// An open connection, split into the halves for the reader and the
/// writer thread.
///
/// Contract for `reader`:
///
/// * `read` returns after a short timeout (milliseconds) even if no data
///   arrives, with an error of kind [`io::ErrorKind::TimedOut`],
///   [`io::ErrorKind::WouldBlock`] or [`io::ErrorKind::Interrupted`];
/// * `Ok(0)` means the connection is closed for good;
/// * every other error also ends the connection.
///
/// `writer` may block for a short time (serial output buffer full); an
/// error ends the connection.
pub struct Connection {
    /// Bytes from the MCU.
    pub reader: Box<dyn Read + Send>,
    /// Bytes to the MCU.
    pub writer: Box<dyn Write + Send>,
}

/// Opens connections to the MCU (called again after every link loss).
pub trait Connector: Send + 'static {
    /// Opens a new connection. Errors are retried with back-off.
    fn open(&mut self) -> io::Result<Connection>;

    /// Human-readable name of the endpoint for diagnostics (e.g. the port
    /// path).
    fn describe(&self) -> String;
}

/// Serial port to the STM32: USB-CDC (`/dev/ttyACM0`, baud rate ignored by
/// the device) or the Pi UART (`/dev/serial0` at
/// [`bend_proto::UART_BAUD`]).
///
/// The port is opened 8N1 without flow control, with DTR asserted and RTS
/// released, and these levels are never toggled afterwards: a USB-CDC
/// device only sends once the host signals DTR, and a UART adapter whose
/// DTR/RTS lines are wired to reset/boot pins must not see edges while the
/// machine runs. Stale input from before the (re)connect is discarded.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SerialConnector {
    path: String,
    baud: u32,
    read_timeout: Duration,
}

impl SerialConnector {
    /// Port `path` at `baud` (use [`bend_proto::UART_BAUD`] for the UART).
    pub fn new(path: impl Into<String>, baud: u32) -> SerialConnector {
        SerialConnector {
            path: path.into(),
            baud,
            read_timeout: SERIAL_READ_TIMEOUT,
        }
    }

    /// The configured port path.
    pub fn path(&self) -> &str {
        &self.path
    }

    /// The configured baud rate.
    pub fn baud(&self) -> u32 {
        self.baud
    }
}

/// One half of an opened serial port (the other half is a `try_clone`).
struct SerialHalf(Box<dyn SerialPort>);

impl Read for SerialHalf {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.0.read(buf)
    }
}

impl Write for SerialHalf {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.0.write(buf)
    }

    fn flush(&mut self) -> io::Result<()> {
        self.0.flush()
    }
}

impl Connector for SerialConnector {
    fn open(&mut self) -> io::Result<Connection> {
        let mut port = serialport::new(self.path.as_str(), self.baud)
            .data_bits(DataBits::Eight)
            .parity(Parity::None)
            .stop_bits(StopBits::One)
            .flow_control(FlowControl::None)
            .timeout(self.read_timeout)
            .dtr_on_open(true)
            .open()
            .map_err(io::Error::from)?;
        port.write_request_to_send(false).map_err(io::Error::from)?;
        // Bytes from before the connect would only produce frame errors.
        port.clear(ClearBuffer::All).map_err(io::Error::from)?;
        let writer = port.try_clone().map_err(io::Error::from)?;
        Ok(Connection {
            reader: Box::new(SerialHalf(port)),
            writer: Box::new(SerialHalf(writer)),
        })
    }

    fn describe(&self) -> String {
        format!("{} @ {} Bd", self.path, self.baud)
    }
}
