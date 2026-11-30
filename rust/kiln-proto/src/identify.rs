//! Getting the data dictionary from an MCU (serialhdl.py
//! `_get_identify_data`): send `identify offset=N count=40` until an
//! `identify_response` with empty data comes back, then zlib-decompress.
//! Message ids 0 and 1 are reserved for these two messages (msgproto.py
//! `DefaultMessages`), so they work before any dictionary is known.

use crate::dict::MessageParser;
use crate::message::{Message, Value};
use crate::{Error, Result};

/// Chunk size klippy asks for.
pub const IDENTIFY_COUNT: i64 = 40;

#[derive(Debug, Default, Clone)]
pub struct Identify {
    pub data: Vec<u8>,
    pub done: bool,
}

impl Identify {
    pub fn new() -> Self {
        Self::default()
    }

    /// Payload of the next `identify` command (encode with any parser; the
    /// ids are fixed).
    pub fn request(&self) -> Vec<u8> {
        MessageParser::default()
            .encode("identify", &[Value::Int(self.data.len() as i64), Value::Int(IDENTIFY_COUNT)])
            .expect("identify is a default message")
    }

    /// Feed a decoded `identify_response`. Responses for another offset
    /// are ignored (as klippy does); returns true when complete.
    pub fn response(&mut self, m: &Message) -> Result<bool> {
        if m.name != "identify_response" {
            return Err(Error::new(format!("not an identify_response: {}", m.name)));
        }
        let offset = m.int("offset").ok_or_else(|| Error::new("identify_response without offset"))?;
        let data = m
            .get("data")
            .and_then(Value::as_bytes)
            .ok_or_else(|| Error::new("identify_response without data"))?;
        if offset == self.data.len() as i64 {
            if data.is_empty() {
                self.done = true;
            } else {
                self.data.extend_from_slice(data);
            }
        }
        Ok(self.done)
    }

    /// The parser for the received (compressed) dictionary.
    pub fn parser(&self, warn_prefix: &str) -> Result<MessageParser> {
        let mut mp = MessageParser::new(warn_prefix);
        mp.process_identify(&self.data, true)?;
        Ok(mp)
    }
}
