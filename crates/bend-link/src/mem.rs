//! In-memory duplex pipe with fault injection, for tests and for running
//! the HMI against a simulated MCU without hardware.
//!
//! [`duplex`] returns two [`PipeEnd`]s (host and device) and a
//! [`PipeControl`] that can break the link, drop bytes in one direction
//! ("cable half cut") or hold writes back ("output buffer full").

use std::collections::VecDeque;
use std::io::{self, Read, Write};
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::{Arc, Condvar, Mutex, MutexGuard, PoisonError};
use std::time::{Duration, Instant};

use crate::transport::{Connection, Connector};

#[derive(Debug, Default)]
struct ChanState {
    buf: VecDeque<u8>,
    closed: bool,
    muted: bool,
    held: bool,
}

/// One direction of the pipe.
#[derive(Debug, Default)]
struct Chan {
    state: Mutex<ChanState>,
    cv: Condvar,
}

impl Chan {
    fn lock(&self) -> MutexGuard<'_, ChanState> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn modify(&self, f: impl FnOnce(&mut ChanState)) {
        f(&mut self.lock());
        self.cv.notify_all();
    }
}

/// Receiving half of a pipe end. `read` waits at most the read timeout
/// and then fails with [`io::ErrorKind::TimedOut`]; it returns `Ok(0)` once
/// the pipe is broken and drained. Dropping it closes the direction.
#[derive(Debug)]
pub struct PipeReader {
    chan: Arc<Chan>,
    timeout: Duration,
}

impl Read for PipeReader {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        let deadline = Instant::now().checked_add(self.timeout);
        let mut st = self.chan.lock();
        loop {
            if !st.buf.is_empty() {
                let n = buf.len().min(st.buf.len());
                for (dst, src) in buf.iter_mut().zip(st.buf.drain(..n)) {
                    *dst = src;
                }
                return Ok(n);
            }
            if st.closed {
                return Ok(0);
            }
            let now = Instant::now();
            let remaining = match deadline {
                Some(d) if d > now => d - now,
                _ => return Err(io::Error::new(io::ErrorKind::TimedOut, "pipe read timeout")),
            };
            st = self
                .chan
                .cv
                .wait_timeout(st, remaining)
                .unwrap_or_else(PoisonError::into_inner)
                .0;
        }
    }
}

impl Drop for PipeReader {
    fn drop(&mut self) {
        self.chan.modify(|s| s.closed = true);
    }
}

/// Sending half of a pipe end. Fails with [`io::ErrorKind::BrokenPipe`]
/// once the pipe is broken. Dropping it closes the direction.
#[derive(Debug)]
pub struct PipeWriter {
    chan: Arc<Chan>,
}

impl Write for PipeWriter {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let mut st = self.chan.lock();
        while st.held && !st.closed {
            st = self
                .chan
                .cv
                .wait(st)
                .unwrap_or_else(PoisonError::into_inner);
        }
        if st.closed {
            return Err(io::Error::new(io::ErrorKind::BrokenPipe, "pipe broken"));
        }
        if !st.muted {
            st.buf.extend(buf);
        }
        drop(st);
        self.chan.cv.notify_all();
        Ok(buf.len())
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Drop for PipeWriter {
    fn drop(&mut self) {
        self.chan.modify(|s| s.closed = true);
    }
}

/// One end of a duplex pipe.
#[derive(Debug)]
pub struct PipeEnd {
    /// Bytes from the other end.
    pub reader: PipeReader,
    /// Bytes to the other end.
    pub writer: PipeWriter,
}

impl From<PipeEnd> for Connection {
    fn from(end: PipeEnd) -> Connection {
        Connection {
            reader: Box::new(end.reader),
            writer: Box::new(end.writer),
        }
    }
}

/// Fault injection for a pipe created by [`duplex`].
#[derive(Debug, Clone)]
pub struct PipeControl {
    host_to_device: Arc<Chan>,
    device_to_host: Arc<Chan>,
}

impl PipeControl {
    /// Breaks the pipe in both directions (like pulling the USB cable).
    pub fn break_link(&self) {
        self.host_to_device.modify(|s| s.closed = true);
        self.device_to_host.modify(|s| s.closed = true);
    }

    /// Silently drops every byte the host writes while `on`.
    pub fn mute_host_to_device(&self, on: bool) {
        self.host_to_device.modify(|s| s.muted = on);
    }

    /// Silently drops every byte the device writes while `on`.
    pub fn mute_device_to_host(&self, on: bool) {
        self.device_to_host.modify(|s| s.muted = on);
    }

    /// Blocks every host write while `on` (released writes go through).
    pub fn hold_host_to_device(&self, on: bool) {
        self.host_to_device.modify(|s| s.held = on);
    }
}

/// Creates a duplex pipe: `(host, device, control)`. Reads on both ends
/// time out after `read_timeout`.
pub fn duplex(read_timeout: Duration) -> (PipeEnd, PipeEnd, PipeControl) {
    let h2d = Arc::new(Chan::default());
    let d2h = Arc::new(Chan::default());
    let host = PipeEnd {
        reader: PipeReader {
            chan: d2h.clone(),
            timeout: read_timeout,
        },
        writer: PipeWriter { chan: h2d.clone() },
    };
    let device = PipeEnd {
        reader: PipeReader {
            chan: h2d.clone(),
            timeout: read_timeout,
        },
        writer: PipeWriter { chan: d2h.clone() },
    };
    let ctl = PipeControl {
        host_to_device: h2d,
        device_to_host: d2h,
    };
    (host, device, ctl)
}

/// [`Connector`] handing out pipe ends fed through a channel: every
/// `open` takes the next queued end, or fails with
/// [`io::ErrorKind::NotFound`] if none is queued ("device unplugged").
#[derive(Debug)]
pub struct MemConnector {
    rx: Receiver<PipeEnd>,
}

impl MemConnector {
    /// The connector and the sender to queue host ends with.
    pub fn new() -> (MemConnector, Sender<PipeEnd>) {
        let (tx, rx) = mpsc::channel();
        (MemConnector { rx }, tx)
    }
}

impl Connector for MemConnector {
    fn open(&mut self) -> io::Result<Connection> {
        match self.rx.try_recv() {
            Ok(end) => Ok(end.into()),
            Err(TryRecvError::Empty | TryRecvError::Disconnected) => Err(io::Error::new(
                io::ErrorKind::NotFound,
                "kein Gerät angeschlossen",
            )),
        }
    }

    fn describe(&self) -> String {
        "Speicher-Pipe".to_owned()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::thread;

    const T: Duration = Duration::from_millis(5);

    #[test]
    fn bytes_flow_both_ways() {
        let (mut host, mut dev, _ctl) = duplex(T);
        host.writer.write_all(b"abc").unwrap();
        dev.writer.write_all(b"xy").unwrap();
        let mut buf = [0u8; 8];
        assert_eq!(dev.reader.read(&mut buf).unwrap(), 3);
        assert_eq!(&buf[..3], b"abc");
        assert_eq!(host.reader.read(&mut buf).unwrap(), 2);
        assert_eq!(&buf[..2], b"xy");
    }

    #[test]
    fn read_times_out_without_data() {
        let (mut host, _dev, _ctl) = duplex(T);
        let mut buf = [0u8; 8];
        let e = host.reader.read(&mut buf).unwrap_err();
        assert_eq!(e.kind(), io::ErrorKind::TimedOut);
    }

    #[test]
    fn break_closes_both_directions() {
        let (mut host, mut dev, ctl) = duplex(T);
        dev.writer.write_all(b"z").unwrap();
        ctl.break_link();
        let mut buf = [0u8; 8];
        // Pending data is still delivered, then EOF.
        assert_eq!(host.reader.read(&mut buf).unwrap(), 1);
        assert_eq!(host.reader.read(&mut buf).unwrap(), 0);
        assert_eq!(
            host.writer.write(b"a").unwrap_err().kind(),
            io::ErrorKind::BrokenPipe
        );
        assert_eq!(dev.reader.read(&mut buf).unwrap(), 0);
    }

    #[test]
    fn dropping_an_end_closes_the_other() {
        let (host, mut dev, _ctl) = duplex(T);
        drop(host);
        let mut buf = [0u8; 8];
        assert_eq!(dev.reader.read(&mut buf).unwrap(), 0);
        assert_eq!(
            dev.writer.write(b"a").unwrap_err().kind(),
            io::ErrorKind::BrokenPipe
        );
    }

    #[test]
    fn mute_drops_bytes() {
        let (mut host, mut dev, ctl) = duplex(T);
        ctl.mute_host_to_device(true);
        host.writer.write_all(b"lost").unwrap();
        ctl.mute_host_to_device(false);
        host.writer.write_all(b"ok").unwrap();
        let mut buf = [0u8; 8];
        assert_eq!(dev.reader.read(&mut buf).unwrap(), 2);
        assert_eq!(&buf[..2], b"ok");
    }

    #[test]
    fn hold_blocks_writes_until_released() {
        let (mut host, mut dev, ctl) = duplex(T);
        ctl.hold_host_to_device(true);
        let w = thread::spawn(move || {
            host.writer.write_all(b"late").unwrap();
            host
        });
        thread::sleep(Duration::from_millis(50));
        let mut buf = [0u8; 8];
        assert_eq!(
            dev.reader.read(&mut buf).unwrap_err().kind(),
            io::ErrorKind::TimedOut
        );
        ctl.hold_host_to_device(false);
        let _host = w.join().unwrap();
        assert_eq!(dev.reader.read(&mut buf).unwrap(), 4);
    }

    #[test]
    fn mem_connector_hands_out_queued_ends() {
        let (mut c, tx) = MemConnector::new();
        assert_eq!(
            c.open().err().map(|e| e.kind()),
            Some(io::ErrorKind::NotFound)
        );
        let (host, _dev, _ctl) = duplex(T);
        tx.send(host).unwrap();
        assert!(c.open().is_ok());
        assert!(c.open().is_err());
    }
}
