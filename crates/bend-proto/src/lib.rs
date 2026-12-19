//! Serial protocol between the Raspberry Pi (host, HMI) and the STM32F103
//! co-processor (variant B).
//!
//! # Framing
//!
//! ```text
//! frame = COBS( postcard(message) ++ crc16_le ) ++ 0x00
//! ```
//!
//! * [postcard] gives a compact, `no_std` binary encoding of the serde
//!   types below.
//! * CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over the postcard bytes
//!   detects corrupted frames.
//! * COBS removes all zero bytes, so `0x00` is an unambiguous frame
//!   delimiter and the receiver re-synchronises after any garbage.
//!
//! # Session
//!
//! 1. The host sends [`HostMsg::Hello`]; the MCU answers with
//!    [`McuMsg::Hello`]. Both sides compare [`PROTO_VERSION`].
//! 2. The host sends [`HostMsg::SetParams`] (machine parameters in counts;
//!    the MCU stores nothing permanently), the stored target
//!    ([`HostMsg::SetTarget`]) and its start inhibit
//!    ([`HostMsg::InhibitStart`]; the MCU starts inhibited after a reset
//!    and reports its state in [`Status::start_inhibited`], so the host
//!    repeats a lost `InhibitStart`).
//! 3. The host sends [`HostMsg::Heartbeat`] every [`HEARTBEAT_PERIOD_MS`].
//!    If the MCU sees no valid frame for [`LINK_TIMEOUT_MS`], it switches
//!    the relays off and latches [`BendResult::LinkLost`].
//! 4. The MCU sends [`McuMsg::Status`] every [`STATUS_PERIOD_MS`] and
//!    [`McuMsg::Finished`] / [`McuMsg::StartRejected`] as events.

#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub use bend_core::{BendResult, Relays, SeqParams, StartError};
use serde::{Deserialize, Serialize};

pub mod cobs;
pub mod crc;

/// Protocol version; host and MCU must agree.
///
/// History: 1 = first version; 2 = [`StartError::StopActive`] (start
/// refused while the remote STOP is held; before, such a start was
/// reported as `Finished(Stopped)`); 3 = [`HostMsg::InhibitStart`],
/// [`StartError::Inhibited`] and [`Status::start_inhibited`].
pub const PROTO_VERSION: u16 = 3;
/// Host heartbeat period.
pub const HEARTBEAT_PERIOD_MS: u32 = 50;
/// MCU stops the machine after this long without a valid host frame.
pub const LINK_TIMEOUT_MS: u32 = 200;
/// MCU status period.
pub const STATUS_PERIOD_MS: u32 = 5;
/// Largest encoded frame including the delimiter.
pub const MAX_FRAME: usize = 160;
/// Largest postcard payload (before CRC and COBS).
pub const MAX_PAYLOAD: usize = 128;
/// Default baud rate of the UART link (USART2 ↔ Pi UART).
pub const UART_BAUD: u32 = 921_600;

/// Machine parameters sent to the MCU.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct LinkParams {
    /// Sequence parameters in counts / µs.
    pub seq: SeqParams,
    /// Count the angle encoder the other way round.
    pub angle_invert: bool,
    /// Count the length encoder the other way round.
    pub length_invert: bool,
}

/// Messages from the Raspberry Pi to the MCU.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum HostMsg {
    /// Session start / version check.
    Hello {
        /// [`PROTO_VERSION`] of the host.
        proto: u16,
    },
    /// Keeps the link alive.
    Heartbeat {
        /// Wrapping sequence number.
        seq: u16,
    },
    /// Machine parameters. Refused by the MCU while a bend runs.
    SetParams(LinkParams),
    /// Sets the target used by the remote start input (and by
    /// [`HostMsg::Start`] if it carries the same value). Sent whenever the
    /// operator enters a new target angle.
    SetTarget {
        /// Target angle in x4 counts.
        target: i64,
    },
    /// Start a bend to `target` x4 counts (also becomes the stored target).
    Start {
        /// Target angle in x4 counts.
        target: i64,
    },
    /// Operator stop.
    Stop,
    /// Set the angle position to 0 and mark the axis as zeroed.
    ZeroAngle,
    /// Set the length position to 0.
    ZeroLength,
    /// Clear a latched fault.
    Acknowledge,
    /// Start inhibit (operator in the settings page or a dialog): while
    /// `on`, [`HostMsg::Start`] and the remote START are refused with
    /// [`StartError::Inhibited`]. Never affects STOP or a running bend.
    /// Sent at session start, on every change and after an MCU restart,
    /// and again whenever [`Status::start_inhibited`] shows that the MCU
    /// holds another state (a lost frame). Appended last: postcard encodes the variant index.
    InhibitStart {
        /// Inhibit starts.
        on: bool,
    },
}

/// Messages from the MCU to the Raspberry Pi.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum McuMsg {
    /// Answer to [`HostMsg::Hello`].
    Hello {
        /// [`PROTO_VERSION`] of the firmware.
        proto: u16,
        /// Firmware version `(major, minor, patch)`.
        firmware: (u8, u8, u8),
    },
    /// Periodic status.
    Status(Status),
    /// A bend finished.
    Finished(BendResult),
    /// A start command was refused.
    StartRejected(StartError),
    /// A command other than start could not be executed (e.g. zeroing or
    /// new parameters while a bend runs).
    CommandRejected,
}

/// Periodic MCU status.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Status {
    /// Wrapping sequence number (detects lost status frames).
    pub seq: u16,
    /// Time since MCU reset in µs.
    pub uptime_us: u64,
    /// Angle in x4 counts.
    pub angle: i64,
    /// Length in x4 counts.
    pub length: i64,
    /// Current relay outputs.
    pub relays: Relays,
    /// [`bend_core::Phase::code`].
    pub phase: u8,
    /// Angle axis zeroed since reset.
    pub angle_zeroed: bool,
    /// Length axis zeroed since reset.
    pub length_zeroed: bool,
    /// Parameters received since reset (no start before).
    pub params_set: bool,
    /// Latched fault.
    pub fault: Option<BendResult>,
    /// Result of the last bend.
    pub last_result: Option<BendResult>,
    /// Remote start input active.
    pub remote_start: bool,
    /// Remote stop input active.
    pub remote_stop: bool,
    /// Frames with CRC / COBS / decode errors received by the MCU.
    pub rx_errors: u16,
    /// Starts are inhibited ([`HostMsg::InhibitStart`]; `true` after a
    /// reset). Lets the host detect and repair a lost `InhibitStart`.
    pub start_inhibited: bool,
}

/// Errors when encoding or decoding a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    /// Output buffer too small / message too large.
    TooLarge,
    /// Invalid COBS encoding.
    Cobs,
    /// CRC mismatch.
    Crc,
    /// The payload is not a valid message.
    Decode,
}

/// Encodes `msg` into `out` as one complete frame (including the trailing
/// zero). Returns the used part of `out`.
pub fn encode<'a, T: Serialize>(
    msg: &T,
    out: &'a mut [u8; MAX_FRAME],
) -> Result<&'a [u8], FrameError> {
    let mut raw = [0u8; MAX_PAYLOAD + 2];
    let n = postcard::to_slice(msg, &mut raw[..MAX_PAYLOAD])
        .map_err(|_| FrameError::TooLarge)?
        .len();
    let crc = crc::crc16(&raw[..n]);
    raw[n..n + 2].copy_from_slice(&crc.to_le_bytes());
    let len = cobs::encode(&raw[..n + 2], &mut out[..MAX_FRAME - 1]).ok_or(FrameError::TooLarge)?;
    out[len] = 0;
    Ok(&out[..=len])
}

/// Decodes one frame *without* the trailing zero. `frame` is used as
/// scratch space (COBS is decoded in place).
pub fn decode<'de, T: Deserialize<'de>>(frame: &'de mut [u8]) -> Result<T, FrameError> {
    let n = cobs::decode_in_place(frame).ok_or(FrameError::Cobs)?;
    if n < 2 {
        return Err(FrameError::Cobs);
    }
    let (payload, crc_bytes) = frame[..n].split_at(n - 2);
    let crc = u16::from_le_bytes([crc_bytes[0], crc_bytes[1]]);
    if crc::crc16(payload) != crc {
        return Err(FrameError::Crc);
    }
    postcard::from_bytes(payload).map_err(|_| FrameError::Decode)
}

/// Collects bytes from a stream into frames.
///
/// ```
/// # use bend_proto::*;
/// let mut out = [0u8; MAX_FRAME];
/// let bytes = encode(&HostMsg::Stop, &mut out).unwrap().to_vec();
/// let mut rx = FrameReader::new();
/// let mut got = None;
/// for b in bytes {
///     if let Some(r) = rx.push(b) { got = Some(r.and_then(decode::<HostMsg>)); }
/// }
/// assert_eq!(got, Some(Ok(HostMsg::Stop)));
/// ```
#[derive(Debug, Clone)]
pub struct FrameReader {
    buf: [u8; MAX_FRAME],
    len: usize,
    overflow: bool,
}

impl Default for FrameReader {
    fn default() -> Self {
        Self::new()
    }
}

impl FrameReader {
    /// Empty reader.
    pub const fn new() -> Self {
        Self {
            buf: [0; MAX_FRAME],
            len: 0,
            overflow: false,
        }
    }

    /// Feeds one byte. At a frame delimiter returns `Some(Ok(frame))` (the
    /// COBS-encoded bytes without delimiter, ready for [`decode`]) or
    /// `Some(Err(TooLarge))` if the frame did not fit. Empty frames (two
    /// zeros in a row) are skipped.
    pub fn push(&mut self, byte: u8) -> Option<Result<&mut [u8], FrameError>> {
        if byte == 0 {
            let len = core::mem::take(&mut self.len);
            if core::mem::take(&mut self.overflow) {
                return Some(Err(FrameError::TooLarge));
            }
            if len == 0 {
                return None;
            }
            return Some(Ok(&mut self.buf[..len]));
        }
        if self.len < MAX_FRAME {
            self.buf[self.len] = byte;
            self.len += 1;
        } else {
            self.overflow = true;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn params() -> LinkParams {
        LinkParams {
            seq: SeqParams {
                tolerance: 36,
                home: 40,
                dwell_us: 1_000_000,
                stall_timeout_us: 1_000_000,
                stall_min: 200,
                max_move_us: 30_000_000,
                reverse_deadtime_us: 50_000,
                max_angle: 4800,
                overtravel_margin: 200,
                wrong_direction_margin: 80,
                min_plausible: -1200,
            },
            angle_invert: false,
            length_invert: true,
        }
    }

    fn status() -> Status {
        Status {
            seq: 65_535,
            uptime_us: u64::MAX,
            angle: i64::MIN,
            length: i64::MAX,
            relays: Relays::Down,
            phase: 3,
            angle_zeroed: true,
            length_zeroed: false,
            params_set: true,
            fault: Some(BendResult::WrongDirection),
            last_result: Some(BendResult::Timeout),
            remote_start: false,
            remote_stop: true,
            rx_errors: 7,
            start_inhibited: true,
        }
    }

    fn roundtrip<T: Serialize + for<'de> Deserialize<'de> + PartialEq + core::fmt::Debug>(m: T) {
        let mut out = [0u8; MAX_FRAME];
        let frame = encode(&m, &mut out).unwrap().to_vec();
        assert_eq!(*frame.last().unwrap(), 0);
        assert!(!frame[..frame.len() - 1].contains(&0));
        let mut rx = FrameReader::new();
        let mut got = Vec::new();
        for b in frame {
            if let Some(r) = rx.push(b) {
                got.push(decode::<T>(r.unwrap()).unwrap());
            }
        }
        assert_eq!(got, [m]);
    }

    #[test]
    fn all_messages_roundtrip() {
        for m in [
            HostMsg::Hello {
                proto: PROTO_VERSION,
            },
            HostMsg::Heartbeat { seq: 1 },
            HostMsg::SetParams(params()),
            HostMsg::SetTarget { target: 2236 },
            HostMsg::Start { target: 3600 },
            HostMsg::Stop,
            HostMsg::ZeroAngle,
            HostMsg::ZeroLength,
            HostMsg::Acknowledge,
            HostMsg::InhibitStart { on: true },
            HostMsg::InhibitStart { on: false },
        ] {
            roundtrip(m);
        }
        for m in [
            McuMsg::Hello {
                proto: PROTO_VERSION,
                firmware: (0, 1, 0),
            },
            McuMsg::Status(status()),
            McuMsg::Finished(BendResult::Done),
            McuMsg::StartRejected(StartError::Faulted(BendResult::LinkLost)),
            McuMsg::StartRejected(StartError::StopActive),
            McuMsg::StartRejected(StartError::Inhibited),
            McuMsg::CommandRejected,
        ] {
            roundtrip(m);
        }
    }

    #[test]
    fn start_error_variants_keep_their_wire_index() {
        // New variants are only ever appended.
        let mut buf = [0u8; 8];
        for (e, idx) in [
            (StartError::Busy, 0u8),
            (StartError::NotZeroed, 1),
            (StartError::TargetOutOfRange, 3),
            (StartError::AngleImplausible, 4),
            (StartError::StopActive, 5),
            (StartError::Inhibited, 6),
        ] {
            assert_eq!(postcard::to_slice(&e, &mut buf).unwrap(), [idx], "{e:?}");
        }
    }

    #[test]
    fn host_msg_variants_keep_their_wire_index() {
        // New variants are only ever appended.
        let mut buf = [0u8; 8];
        for (m, idx) in [
            (HostMsg::Stop, 5u8),
            (HostMsg::ZeroAngle, 6),
            (HostMsg::ZeroLength, 7),
            (HostMsg::Acknowledge, 8),
        ] {
            assert_eq!(postcard::to_slice(&m, &mut buf).unwrap(), [idx], "{m:?}");
        }
        assert_eq!(
            postcard::to_slice(&HostMsg::InhibitStart { on: true }, &mut buf).unwrap(),
            [9, 1]
        );
    }

    #[test]
    fn largest_message_fits() {
        let mut out = [0u8; MAX_FRAME];
        let n = encode(&McuMsg::Status(status()), &mut out).unwrap().len();
        let p = encode(&HostMsg::SetParams(params()), &mut out)
            .unwrap()
            .len();
        assert!(n < MAX_FRAME && p < MAX_FRAME, "status {n}, params {p}");
    }

    #[test]
    fn corrupted_frame_is_rejected() {
        let mut out = [0u8; MAX_FRAME];
        let mut frame = encode(&HostMsg::Start { target: 3600 }, &mut out)
            .unwrap()
            .to_vec();
        frame.pop();
        for i in 0..frame.len() {
            let mut f = frame.clone();
            f[i] ^= 0x10;
            if f[i] == 0 {
                continue; // would be a delimiter, not corruption
            }
            assert!(decode::<HostMsg>(&mut f).is_err(), "byte {i}");
        }
    }

    #[test]
    fn reader_resynchronises_after_garbage() {
        let mut out = [0u8; MAX_FRAME];
        let good = encode(&HostMsg::Stop, &mut out).unwrap().to_vec();
        let mut stream = vec![1u8, 2, 3, 0, 0, 0];
        stream.extend(std::iter::repeat_n(5u8, 400));
        stream.push(0);
        stream.extend(&good);
        let mut rx = FrameReader::new();
        let mut ok = Vec::new();
        let mut errors = 0;
        for b in stream {
            if let Some(r) = rx.push(b) {
                match r.and_then(decode::<HostMsg>) {
                    Ok(m) => ok.push(m),
                    Err(_) => errors += 1,
                }
            }
        }
        assert_eq!(ok, [HostMsg::Stop]);
        assert_eq!(errors, 2);
    }

    proptest! {
        #[test]
        fn random_bytes_never_panic(bytes in proptest::collection::vec(any::<u8>(), 0..400)) {
            let mut rx = FrameReader::new();
            for b in bytes {
                if let Some(Ok(f)) = rx.push(b) {
                    let _ = decode::<HostMsg>(f);
                }
            }
        }

        #[test]
        fn start_targets_roundtrip(target in any::<i64>()) {
            roundtrip(HostMsg::Start { target });
        }
    }
}
