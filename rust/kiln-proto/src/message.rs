//! Message formats and decoded messages (msgproto.py `MessageFormat`,
//! `OutputFormat`, `UnknownFormat`).

use std::sync::Arc;

use crate::pyfmt::{bytes_repr, percent};
use crate::types::{
    Enumeration, ParamDef, ParamType, convert_msg_format, encode_bytes, lookup_output_params,
    lookup_params, parse_bytes, parse_int_param,
};
use crate::{Error, Result, vlq};

/// A parameter value, as Klipper's Python sees it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Value {
    /// Integer types (`%u %i %hu %hi %c`).
    Int(i64),
    /// Enumerated param: the name (or `?N` when unknown).
    Enum(String),
    /// `%s %.*s %*s`.
    Bytes(Vec<u8>),
}

impl Value {
    pub fn as_int(&self) -> Option<i64> {
        match self {
            Value::Int(v) => Some(*v),
            _ => None,
        }
    }
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Enum(s) => Some(s),
            _ => None,
        }
    }
    pub fn as_bytes(&self) -> Option<&[u8]> {
        match self {
            Value::Bytes(b) => Some(b),
            _ => None,
        }
    }

    /// Python `'%s' % v` as msgproto formats it (bytes as `repr`).
    pub fn text(&self) -> String {
        match self {
            Value::Int(v) => v.to_string(),
            Value::Enum(s) => s.clone(),
            Value::Bytes(b) => bytes_repr(b),
        }
    }
}

impl From<i64> for Value {
    fn from(v: i64) -> Self {
        Value::Int(v)
    }
}
impl From<u32> for Value {
    fn from(v: u32) -> Self {
        Value::Int(v as i64)
    }
}
impl From<i32> for Value {
    fn from(v: i32) -> Self {
        Value::Int(v as i64)
    }
}
impl From<&str> for Value {
    fn from(v: &str) -> Self {
        Value::Enum(v.to_string())
    }
}
impl From<&[u8]> for Value {
    fn from(v: &[u8]) -> Self {
        Value::Bytes(v.to_vec())
    }
}
impl From<Vec<u8>> for Value {
    fn from(v: Vec<u8>) -> Self {
        Value::Bytes(v)
    }
}

/// One decoded parameter. `raw` is the VLQ value as on the wire (before the
/// unsigned mask) for int and enum params; re-encoding uses it, so decode
/// then encode gives back the same bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Field {
    /// Param name; empty for `output()` messages (positional).
    pub name: String,
    pub value: Value,
    pub raw: Option<i64>,
}

/// What kind of format a message id maps to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Command,
    Response,
    Output,
    Unknown,
}

/// A decoded message.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Message {
    pub id: i64,
    /// Message name; `#output` / `#unknown` as in Klipper.
    pub name: String,
    pub kind: Kind,
    pub fields: Vec<Field>,
    /// `#output`: the formatted text (Klipper's `#msg`). `#unknown`: unused.
    pub text: Option<String>,
    /// `#unknown`: the whole block (Klipper's `#msg`).
    pub block: Option<Vec<u8>>,
}

impl Message {
    pub fn get(&self, name: &str) -> Option<&Value> {
        self.fields.iter().find(|f| f.name == name).map(|f| &f.value)
    }
    pub fn int(&self, name: &str) -> Option<i64> {
        self.get(name).and_then(Value::as_int)
    }
}

/// A command or response format (`queue_step oid=%c interval=%u ...`), or an
/// `output()` format.
#[derive(Debug, Clone)]
pub struct MessageFormat {
    pub msgid: i64,
    pub msgid_bytes: Vec<u8>,
    pub msgformat: String,
    pub debugformat: String,
    pub name: String,
    pub kind: Kind,
    /// Command/response params (empty for output formats).
    pub params: Vec<ParamDef>,
    /// Output format param types (empty for commands/responses).
    pub output_types: Vec<ParamType>,
}

impl MessageFormat {
    pub fn new(
        msgid: i64,
        msgformat: &str,
        kind: Kind,
        enumerations: &[Arc<Enumeration>],
    ) -> Result<Self> {
        let mut msgid_bytes = vec![];
        vlq::encode(&mut msgid_bytes, msgid);
        let debugformat = convert_msg_format(msgformat);
        if kind == Kind::Output {
            return Ok(MessageFormat {
                msgid,
                msgid_bytes,
                msgformat: msgformat.to_string(),
                debugformat,
                name: "#output".to_string(),
                kind,
                params: vec![],
                output_types: lookup_output_params(msgformat)?,
            });
        }
        let name = msgformat
            .split_whitespace()
            .next()
            .ok_or_else(|| Error::new("empty message format"))?
            .to_string();
        Ok(MessageFormat {
            msgid,
            msgid_bytes,
            msgformat: msgformat.to_string(),
            debugformat,
            name,
            kind,
            params: lookup_params(msgformat, enumerations)?,
            output_types: vec![],
        })
    }

    pub fn param(&self, name: &str) -> Option<&ParamDef> {
        self.params.iter().find(|p| p.name == name)
    }

    fn encode_param(out: &mut Vec<u8>, p: &ParamDef, v: &Value, raw: Option<i64>) -> Result<()> {
        if let Some(e) = &p.enumeration {
            let tv = match (raw, v) {
                (Some(r), _) => r,
                (None, Value::Enum(n)) => e.value(n)?,
                (None, other) => {
                    return Err(Error::new(format!(
                        "Unknown value '{}' in enumeration '{}'",
                        other.text(),
                        e.name
                    )));
                }
            };
            if p.ty.is_dynamic_string() {
                return Err(Error::new(format!("Unable to encode enumeration on {}", p.name)));
            }
            vlq::encode(out, tv);
            return Ok(());
        }
        Self::encode_typed(out, p.ty, v, raw, &p.name)
    }

    fn encode_typed(out: &mut Vec<u8>, ty: ParamType, v: &Value, raw: Option<i64>, name: &str) -> Result<()> {
        match (ty.is_dynamic_string(), v) {
            (true, Value::Bytes(b)) => encode_bytes(out, b),
            (false, Value::Int(i)) => {
                vlq::encode(out, raw.unwrap_or(*i));
                Ok(())
            }
            _ => Err(Error::new(format!("Wrong value type for {name} ({})", ty.format()))),
        }
    }

    /// msgproto.py `MessageFormat.encode`: values in param order.
    pub fn encode(&self, values: &[Value]) -> Result<Vec<u8>> {
        if self.kind == Kind::Output {
            let mut out = self.msgid_bytes.clone();
            if values.len() != self.output_types.len() {
                return Err(Error::new("wrong number of values"));
            }
            for (t, v) in self.output_types.iter().zip(values) {
                Self::encode_typed(&mut out, *t, v, None, "#output")?;
            }
            return Ok(out);
        }
        if values.len() != self.params.len() {
            return Err(Error::new(format!("Unable to encode: {}", self.name)));
        }
        let mut out = self.msgid_bytes.clone();
        for (p, v) in self.params.iter().zip(values) {
            Self::encode_param(&mut out, p, v, None)?;
        }
        Ok(out)
    }

    /// msgproto.py `MessageFormat.encode_by_name`.
    pub fn encode_by_name(&self, values: &[(&str, Value)]) -> Result<Vec<u8>> {
        let mut out = self.msgid_bytes.clone();
        for p in &self.params {
            let v = values
                .iter()
                .find(|(n, _)| *n == p.name)
                .map(|(_, v)| v)
                .ok_or_else(|| Error::new(format!("Unable to encode: {}", self.name)))?;
            Self::encode_param(&mut out, p, v, None)?;
        }
        Ok(out)
    }

    /// Encode a decoded message again (uses the wire values).
    pub fn encode_message(&self, m: &Message) -> Result<Vec<u8>> {
        let mut out = self.msgid_bytes.clone();
        if self.kind == Kind::Output {
            if m.fields.len() != self.output_types.len() {
                return Err(Error::new("wrong number of values"));
            }
            for (t, f) in self.output_types.iter().zip(&m.fields) {
                Self::encode_typed(&mut out, *t, &f.value, f.raw, "#output")?;
            }
            return Ok(out);
        }
        for p in &self.params {
            let f = m
                .fields
                .iter()
                .find(|f| f.name == p.name)
                .ok_or_else(|| Error::new(format!("Unable to encode: {}", self.name)))?;
            Self::encode_param(&mut out, p, &f.value, f.raw)?;
        }
        Ok(out)
    }

    /// msgproto.py `MessageFormat.parse` / `OutputFormat.parse`.
    pub fn parse(&self, s: &[u8], pos: usize) -> Result<(Message, usize)> {
        let mut pos = pos + self.msgid_bytes.len();
        let mut fields = vec![];
        if self.kind == Kind::Output {
            for &t in &self.output_types {
                let f = if t.is_dynamic_string() {
                    let (b, p) = parse_bytes(s, pos)?;
                    pos = p;
                    Field { name: String::new(), value: Value::Bytes(b), raw: None }
                } else {
                    let (raw, v, p) = parse_int_param(t, s, pos)?;
                    pos = p;
                    Field { name: String::new(), value: Value::Int(v), raw: Some(raw) }
                };
                fields.push(f);
            }
            let args: Vec<String> = fields.iter().map(|f| f.value.text()).collect();
            let text = percent(&self.debugformat, &args)?;
            let m = Message {
                id: self.msgid,
                name: self.name.clone(),
                kind: self.kind,
                fields,
                text: Some(text),
                block: None,
            };
            return Ok((m, pos));
        }
        for p in &self.params {
            let f = if let Some(e) = &p.enumeration {
                if p.ty.is_dynamic_string() {
                    // Python: "?%d" % bytes raises TypeError
                    return Err(Error::new(format!(
                        "enumeration '{}' on a string param {}",
                        e.name, p.name
                    )));
                }
                let (raw, v, np) = parse_int_param(p.ty, s, pos)?;
                pos = np;
                Field { name: p.name.clone(), value: Value::Enum(e.name_of(v)), raw: Some(raw) }
            } else if p.ty.is_dynamic_string() {
                let (b, np) = parse_bytes(s, pos)?;
                pos = np;
                Field { name: p.name.clone(), value: Value::Bytes(b), raw: None }
            } else {
                let (raw, v, np) = parse_int_param(p.ty, s, pos)?;
                pos = np;
                Field { name: p.name.clone(), value: Value::Int(v), raw: Some(raw) }
            };
            fields.push(f);
        }
        let m = Message {
            id: self.msgid,
            name: self.name.clone(),
            kind: self.kind,
            fields,
            text: None,
            block: None,
        };
        Ok((m, pos))
    }

    /// msgproto.py `format_params`: Klipper's text form of a message.
    pub fn format(&self, m: &Message) -> Result<String> {
        if self.kind == Kind::Output {
            return Ok(format!("#output {}", m.text.as_deref().unwrap_or("")));
        }
        let mut args = vec![];
        for p in &self.params {
            let v = m
                .get(&p.name)
                .ok_or_else(|| Error::new(format!("KeyError: '{}'", p.name)))?;
            args.push(v.text());
        }
        percent(&self.debugformat, &args)
    }
}

/// msgproto.py `UnknownFormat.parse`: the whole block, rest of the block
/// consumed.
pub fn parse_unknown(s: &[u8], pos: usize) -> Result<(Message, usize)> {
    let (msgid, _) = vlq::parse(s, pos)?;
    let m = Message {
        id: msgid,
        name: "#unknown".to_string(),
        kind: Kind::Unknown,
        fields: vec![],
        text: None,
        block: Some(s.to_vec()),
    };
    Ok((m, s.len().saturating_sub(crate::MESSAGE_TRAILER_SIZE)))
}

pub fn format_unknown(m: &Message) -> String {
    format!("#unknown {}", bytes_repr(m.block.as_deref().unwrap_or(&[])))
}
