//! Klipper MCU wire protocol, host side, without I/O.
//!
//! A port of Klipper's `klippy/msgproto.py` (data dictionary, message
//! encode/decode, text form) and of the framing in `klippy/chelper/msgblock.c`
//! and `serialqueue.c` (message blocks, CRC16, resync, ack/nak). The aim is
//! to be exact to Klipper: same bytes out, same text out, quirks included.
//! Where Python and C differ (resync after bad data), both are offered.
//!
//! Integers: Klipper's Python keeps arbitrary precision ints; here a decoded
//! VLQ is kept as `i64` ("raw", before the unsigned 32-bit mask), which is
//! exact for every VLQ of up to 9 bytes (Klipper never sends more than 5).
//! Keeping the raw value makes decode then encode give the same bytes for
//! messages encoded by Python (`PT_uint32.encode`) and by C (`encode_int`).

pub mod dict;
pub mod frame;
pub mod identify;
pub mod message;
pub mod pyfmt;
pub mod types;
pub mod vlq;

pub use dict::{MessageKind, MessageParser};
pub use frame::{
    MESSAGE_DEST, MESSAGE_HEADER_SIZE, MESSAGE_MAX, MESSAGE_MIN, MESSAGE_PAYLOAD_MAX,
    MESSAGE_POS_LEN, MESSAGE_POS_SEQ, MESSAGE_SEQ_MASK, MESSAGE_SYNC, MESSAGE_TRAILER_CRC,
    MESSAGE_TRAILER_SIZE, MESSAGE_TRAILER_SYNC,
};
pub use message::{Field, Message, Value};
pub use types::ParamType;

/// Protocol error. The text follows Klipper's messages where Klipper has one.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Error(pub String);

impl Error {
    pub fn new(msg: impl Into<String>) -> Self {
        Error(msg.into())
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}

pub type Result<T> = std::result::Result<T, Error>;
