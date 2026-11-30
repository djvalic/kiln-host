//! The data dictionary and the message parser (msgproto.py `MessageParser`).

use std::collections::HashMap;
use std::io::Read;
use std::sync::Arc;

use indexmap::IndexMap;
use serde_json::Value as Json;

use crate::frame::{self, MESSAGE_HEADER_SIZE, MESSAGE_POS_SEQ, MESSAGE_TRAILER_SIZE};
use crate::message::{Kind, Message, MessageFormat, Value, format_unknown, parse_unknown};
use crate::types::Enumeration;
use crate::{Error, Result, pyfmt, vlq};

pub use crate::message::Kind as MessageKind;

/// msgproto.py `DefaultMessages`: known before the dictionary is read.
pub const DEFAULT_MESSAGES: [(&str, i64); 2] = [
    ("identify_response offset=%u data=%.*s", 0),
    ("identify offset=%u count=%c", 1),
];

/// Klipper's `MessageParser`: the dictionary of one MCU plus encode/decode.
#[derive(Debug, Clone)]
pub struct MessageParser {
    pub warn_prefix: String,
    /// Enumerations in dictionary order (ranges expanded).
    pub enumerations: Vec<Arc<Enumeration>>,
    /// (msgid, kind, format) in the order registered.
    pub messages: Vec<(i64, Kind, String)>,
    pub by_id: HashMap<i64, Arc<MessageFormat>>,
    pub by_name: HashMap<String, Arc<MessageFormat>>,
    pub msgid_by_format: HashMap<String, i64>,
    /// `config` constants, dictionary order.
    pub config: IndexMap<String, Json>,
    pub kconfig: Option<Json>,
    pub version: String,
    pub build_versions: String,
    /// The whole dictionary JSON (`app`, `license`, ...).
    pub raw: Json,
    pub raw_identify_data: Vec<u8>,
}

impl Default for MessageParser {
    fn default() -> Self {
        Self::new("")
    }
}

impl MessageParser {
    pub fn new(warn_prefix: &str) -> Self {
        let mut mp = MessageParser {
            warn_prefix: warn_prefix.to_string(),
            enumerations: vec![],
            messages: vec![],
            by_id: HashMap::new(),
            by_name: HashMap::new(),
            msgid_by_format: HashMap::new(),
            config: IndexMap::new(),
            kconfig: None,
            version: String::new(),
            build_versions: String::new(),
            raw: Json::Null,
            raw_identify_data: vec![],
        };
        let defaults: IndexMap<String, i64> =
            DEFAULT_MESSAGES.iter().map(|(f, i)| (f.to_string(), *i)).collect();
        mp.init_messages(&defaults, &[], &[]).expect("default messages");
        mp
    }

    /// Parser for an uncompressed dictionary file (what parsedump.py reads).
    pub fn from_dict(data: &[u8]) -> Result<Self> {
        let mut mp = Self::new("");
        mp.process_identify(data, false)?;
        Ok(mp)
    }

    fn error(&self, msg: impl std::fmt::Display) -> Error {
        Error::new(format!("{}{}", self.warn_prefix, msg))
    }

    /// msgproto.py `fill_enumerations`.
    fn fill_enumerations(&mut self, enumerations: &serde_json::Map<String, Json>) -> Result<()> {
        let mut work: IndexMap<String, IndexMap<String, i64>> = self
            .enumerations
            .iter()
            .map(|e| (e.name.clone(), e.enums.clone()))
            .collect();
        for (add_name, add_enums) in enumerations {
            let add = add_enums
                .as_object()
                .ok_or_else(|| self.error(format!("Error during identify: bad enumeration {add_name}")))?;
            let enums = work.entry(add_name.clone()).or_default();
            for (enum_, value) in add {
                if let Some(v) = value.as_i64() {
                    enums.insert(enum_.clone(), v);
                    continue;
                }
                // Enumeration range: "PA0": [0, 16]
                let pair = value.as_array().filter(|a| a.len() == 2);
                let (start_value, count) = match pair.map(|a| (a[0].as_i64(), a[1].as_i64())) {
                    Some((Some(s), Some(c))) => (s, c),
                    _ => return Err(self.error(format!("Error during identify: bad enumeration value {enum_}"))),
                };
                let root = enum_.trim_end_matches(|c: char| c.is_ascii_digit());
                let start_enum: i64 = if root.len() != enum_.len() {
                    enum_[root.len()..]
                        .parse()
                        .map_err(|_| self.error("Error during identify: bad enumeration range"))?
                } else {
                    0
                };
                for i in 0..count.max(0) {
                    enums.insert(format!("{}{}", root, start_enum + i), start_value + i);
                }
            }
        }
        self.enumerations =
            work.into_iter().map(|(n, e)| Arc::new(Enumeration::new(&n, e))).collect();
        Ok(())
    }

    /// msgproto.py `_init_messages`.
    fn init_messages(
        &mut self,
        messages: &IndexMap<String, i64>,
        command_ids: &[i64],
        output_ids: &[i64],
    ) -> Result<()> {
        for (msgformat, &msgid) in messages {
            let kind = if command_ids.contains(&msgid) {
                Kind::Command
            } else if output_ids.contains(&msgid) {
                Kind::Output
            } else {
                Kind::Response
            };
            self.messages.push((msgid, kind, msgformat.clone()));
            self.msgid_by_format.insert(msgformat.clone(), msgid);
            let mf = Arc::new(MessageFormat::new(msgid, msgformat, kind, &self.enumerations)?);
            if kind != Kind::Output {
                self.by_name.insert(mf.name.clone(), mf.clone());
            }
            self.by_id.insert(msgid, mf);
        }
        Ok(())
    }

    /// msgproto.py `process_identify`: read the dictionary (zlib compressed
    /// as the MCU sends it when `decompress`).
    pub fn process_identify(&mut self, data: &[u8], decompress: bool) -> Result<()> {
        self.process_identify_inner(data, decompress)
            .map_err(|e| self.error(format!("Error during identify: {e}")))
    }

    fn process_identify_inner(&mut self, data: &[u8], decompress: bool) -> Result<()> {
        let data = if decompress {
            let mut out = vec![];
            flate2::read::ZlibDecoder::new(data)
                .read_to_end(&mut out)
                .map_err(|e| Error::new(e.to_string()))?;
            out
        } else {
            data.to_vec()
        };
        let json: Json = serde_json::from_slice(&data).map_err(|e| Error::new(e.to_string()))?;
        self.raw_identify_data = data;
        let obj = json.as_object().ok_or_else(|| Error::new("dictionary is not an object"))?;
        if let Some(e) = obj.get("enumerations") {
            let e = e.as_object().ok_or_else(|| Error::new("bad enumerations"))?;
            self.fill_enumerations(e)?;
        }
        let ids = |key: &str, required: bool| -> Result<IndexMap<String, i64>> {
            match obj.get(key) {
                None if !required => Ok(IndexMap::new()),
                None => Err(Error::new(format!("no '{key}' in dictionary"))),
                Some(v) => v
                    .as_object()
                    .ok_or_else(|| Error::new(format!("bad '{key}'")))?
                    .iter()
                    .map(|(k, v)| {
                        v.as_i64()
                            .map(|i| (k.clone(), i))
                            .ok_or_else(|| Error::new(format!("bad message id for '{k}'")))
                    })
                    .collect(),
            }
        };
        let commands = ids("commands", true)?;
        let responses = ids("responses", true)?;
        let output = ids("output", false)?;
        let mut all = commands.clone();
        for (k, v) in responses.iter().chain(output.iter()) {
            all.insert(k.clone(), *v);
        }
        let command_ids: Vec<i64> = commands.values().copied().collect();
        let output_ids: Vec<i64> = output.values().copied().collect();
        self.init_messages(&all, &command_ids, &output_ids)?;
        if let Some(c) = obj.get("config").and_then(Json::as_object) {
            for (k, v) in c {
                self.config.insert(k.clone(), v.clone());
            }
        }
        self.kconfig = obj.get("kconfig").cloned();
        self.version = obj.get("version").map(json_str).unwrap_or_default();
        self.build_versions = obj.get("build_versions").map(json_str).unwrap_or_default();
        self.raw = json.clone();
        Ok(())
    }

    pub fn get_version_info(&self) -> (&str, &str) {
        (&self.version, &self.build_versions)
    }

    pub fn enumeration(&self, name: &str) -> Option<&Enumeration> {
        self.enumerations.iter().find(|e| e.name == name).map(|e| e.as_ref())
    }

    /// msgproto.py `get_constant` (Python `str()` of the JSON value).
    pub fn get_constant(&self, name: &str) -> Result<String> {
        self.config
            .get(name)
            .map(json_str)
            .ok_or_else(|| self.error(format!("Firmware constant '{name}' not found")))
    }

    pub fn get_constant_int(&self, name: &str) -> Result<i64> {
        let v = self.get_constant(name)?;
        pyfmt::parse_int(&v, 10)
            .ok()
            .and_then(|i| i64::try_from(i).ok())
            .ok_or_else(|| self.error(format!("Unable to parse firmware constant {name}: {v}")))
    }

    pub fn get_constant_float(&self, name: &str) -> Result<f64> {
        let v = self.get_constant(name)?;
        v.trim()
            .parse::<f64>()
            .map_err(|_| self.error(format!("Unable to parse firmware constant {name}: {v}")))
    }

    /// msgproto.py `lookup_command`: the format must match exactly.
    pub fn lookup_command(&self, msgformat: &str) -> Result<Arc<MessageFormat>> {
        let name = msgformat.split_whitespace().next().unwrap_or("");
        let mp = self
            .by_name
            .get(name)
            .ok_or_else(|| self.error(format!("Unknown command: {name}")))?;
        if msgformat != mp.msgformat {
            return Err(self.error(format!(
                "Command format mismatch: {} vs {}",
                msgformat, mp.msgformat
            )));
        }
        Ok(mp.clone())
    }

    pub fn lookup_msgid(&self, msgformat: &str) -> Result<i64> {
        self.msgid_by_format
            .get(msgformat)
            .copied()
            .ok_or_else(|| self.error(format!("Unknown command: {msgformat}")))
    }

    pub fn format_by_name(&self, name: &str) -> Option<&Arc<MessageFormat>> {
        self.by_name.get(name)
    }

    /// msgproto.py `create_command`: Klipper's text form
    /// (`queue_step oid=3 interval=1000 count=10 add=-2`) to bytes. Ints as
    /// Python `int(x, 0)`, buffers as hex, enumerations by name.
    pub fn create_command(&self, msg: &str) -> Result<Vec<u8>> {
        let mut parts = msg.split_whitespace();
        let Some(msgname) = parts.next() else {
            return Ok(vec![]);
        };
        let mp = self
            .by_name
            .get(msgname)
            .ok_or_else(|| self.error(format!("Unknown command: {msgname}")))?;
        let extract = || self.error(format!("Unable to extract params from: {msgname}"));
        let mut args: IndexMap<&str, Value> = IndexMap::new();
        for a in parts {
            let (name, value) = a.split_once('=').ok_or_else(extract)?;
            let p = mp.param(name).ok_or_else(extract)?;
            let v = if p.is_dynamic_string() {
                Value::Bytes(pyfmt::parse_buffer(value).map_err(|_| extract())?)
            } else if p.is_int() {
                let i = pyfmt::parse_int(value, 0).map_err(|_| extract())?;
                Value::Int(i64::try_from(i).map_err(|_| extract())?)
            } else {
                Value::Enum(value.to_string())
            };
            args.insert(name, v);
        }
        let list: Vec<(&str, Value)> = args.into_iter().collect();
        mp.encode_by_name(&list).map_err(|e| {
            if e.0.starts_with("Unknown value") {
                self.error(e)
            } else {
                self.error(format!("Unable to encode: {msgname}"))
            }
        })
    }

    /// Encode a command from its name and typed values (in format order).
    pub fn encode(&self, name: &str, values: &[Value]) -> Result<Vec<u8>> {
        let mp = self
            .by_name
            .get(name)
            .ok_or_else(|| self.error(format!("Unknown command: {name}")))?;
        mp.encode(values).map_err(|e| self.error(e))
    }

    /// Decode the message at `pos` of a block (or an unknown one).
    pub fn parse_at(&self, s: &[u8], pos: usize) -> Result<(Message, usize)> {
        let (msgid, _) = vlq::parse(s, pos)?;
        match self.by_id.get(&msgid) {
            Some(mf) => mf.parse(s, pos),
            None => parse_unknown(s, pos),
        }
    }

    /// Klipper's text form of a decoded message.
    pub fn format(&self, m: &Message) -> Result<String> {
        if m.kind == Kind::Unknown {
            return Ok(format_unknown(m));
        }
        match self.by_id.get(&m.id) {
            Some(mf) => mf.format(m),
            None => Ok(format_unknown(m)),
        }
    }

    /// All messages of a checked block, decoded (msgproto.py `dump` without
    /// the text).
    pub fn parse_block(&self, s: &[u8]) -> Result<Vec<Message>> {
        Ok(self.parse_block_end(s)?.0)
    }

    /// `parse_block` plus where parsing stopped (past the payload end when
    /// the last message runs into the trailer, which Klipper tolerates).
    pub fn parse_block_end(&self, s: &[u8]) -> Result<(Vec<Message>, usize)> {
        let mut out = vec![];
        let mut pos = MESSAGE_HEADER_SIZE;
        let end = s.len() as isize - MESSAGE_TRAILER_SIZE as isize;
        loop {
            let (m, p) = self.parse_at(s, pos)?;
            out.push(m);
            pos = p;
            if pos as isize >= end {
                break;
            }
        }
        Ok((out, pos))
    }

    /// msgproto.py `parse`: a block holding exactly one message.
    pub fn parse(&self, s: &[u8]) -> Result<Message> {
        let (m, pos) = self.parse_at(s, MESSAGE_HEADER_SIZE)?;
        if pos as isize != s.len() as isize - MESSAGE_TRAILER_SIZE as isize {
            return Err(self.error("Extra data at end of message"));
        }
        Ok(m)
    }

    /// msgproto.py `dump`: `seq: NN` then one text line per message.
    pub fn dump(&self, s: &[u8]) -> Result<Vec<String>> {
        let mut out = vec![format!("seq: {:02x}", s[MESSAGE_POS_SEQ])];
        for m in self.parse_block(s)? {
            out.push(self.format(&m)?);
        }
        Ok(out)
    }

    /// Encode a decoded message again (from its fields' wire values).
    pub fn encode_message(&self, m: &Message) -> Result<Vec<u8>> {
        match (m.kind, self.by_id.get(&m.id)) {
            (Kind::Unknown, _) | (_, None) => Err(self.error("cannot encode an unknown message")),
            (_, Some(mf)) => mf.encode_message(m),
        }
    }

    /// Decode a block and encode its messages again into a new block with
    /// the same sequence number (the round-trip check).
    pub fn reencode_block(&self, block: &[u8]) -> Result<Vec<u8>> {
        let mut payload = vec![];
        let (msgs, end) = self.parse_block_end(block)?;
        if end != block.len() - MESSAGE_TRAILER_SIZE {
            return Err(self.error("last message runs into the block trailer"));
        }
        for m in msgs {
            payload.extend(self.encode_message(&m)?);
        }
        Ok(frame::encode_msgblock(frame::seq(block) as u64, &payload))
    }

    /// msgproto.py `encode_msgblock`.
    pub fn encode_msgblock(&self, seq: u64, payload: &[u8]) -> Vec<u8> {
        frame::encode_msgblock(seq, payload)
    }
}

/// Python `str()` of a JSON value as `json.loads` gives it.
fn json_str(v: &Json) -> String {
    match v {
        Json::String(s) => s.clone(),
        Json::Null => "None".to_string(),
        Json::Bool(b) => if *b { "True" } else { "False" }.to_string(),
        other => other.to_string(),
    }
}
