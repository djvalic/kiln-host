//! Parameter types (msgproto.py `PT_*`, `MessageTypes`, `Enumeration`).

use std::collections::HashMap;
use std::sync::Arc;

use indexmap::IndexMap;

use crate::{Error, Result, vlq};

/// Wire type of one parameter, from its printf-like format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamType {
    /// `%u`
    U32,
    /// `%i`
    I32,
    /// `%hu`
    U16,
    /// `%hi`
    I16,
    /// `%c`
    Byte,
    /// `%s`
    String,
    /// `%.*s`
    ProgmemBuffer,
    /// `%*s`
    Buffer,
}

impl ParamType {
    /// msgproto.py `MessageTypes[fmt]`.
    pub fn from_format(fmt: &str) -> Option<ParamType> {
        Some(match fmt {
            "%u" => ParamType::U32,
            "%i" => ParamType::I32,
            "%hu" => ParamType::U16,
            "%hi" => ParamType::I16,
            "%c" => ParamType::Byte,
            "%s" => ParamType::String,
            "%.*s" => ParamType::ProgmemBuffer,
            "%*s" => ParamType::Buffer,
            _ => return None,
        })
    }

    pub fn format(self) -> &'static str {
        match self {
            ParamType::U32 => "%u",
            ParamType::I32 => "%i",
            ParamType::U16 => "%hu",
            ParamType::I16 => "%hi",
            ParamType::Byte => "%c",
            ParamType::String => "%s",
            ParamType::ProgmemBuffer => "%.*s",
            ParamType::Buffer => "%*s",
        }
    }

    pub fn is_int(self) -> bool {
        !self.is_dynamic_string()
    }

    pub fn is_dynamic_string(self) -> bool {
        matches!(self, ParamType::String | ParamType::ProgmemBuffer | ParamType::Buffer)
    }

    /// Klipper's `signed` flag: only `%i` and `%hi`. Note `%c` and `%hu` are
    /// not truncated to 8/16 bits on decode, only unsigned types get
    /// `& 0xffffffff` (as in Python).
    pub fn signed(self) -> bool {
        matches!(self, ParamType::I32 | ParamType::I16)
    }

    pub fn max_length(self) -> usize {
        match self {
            ParamType::U32 | ParamType::I32 => 5,
            ParamType::U16 | ParamType::I16 => 3,
            ParamType::Byte => 2,
            _ => 64,
        }
    }

    /// Decoded value of a raw VLQ for this (int) type.
    pub fn int_value(self, raw: i64) -> i64 {
        if self.signed() { raw } else { raw & 0xffff_ffff }
    }
}

/// One enumeration of the data dictionary (ranges already expanded).
#[derive(Debug, Clone)]
pub struct Enumeration {
    pub name: String,
    /// name -> value, in dictionary order.
    pub enums: IndexMap<String, i64>,
    /// value -> name (last name wins for a shared value, as in Python).
    pub reverse: HashMap<i64, String>,
}

impl Enumeration {
    pub fn new(name: &str, enums: IndexMap<String, i64>) -> Self {
        let mut reverse = HashMap::new();
        for (k, &v) in &enums {
            reverse.insert(v, k.clone());
        }
        Enumeration { name: name.to_string(), enums, reverse }
    }

    pub fn value(&self, name: &str) -> Result<i64> {
        self.enums.get(name).copied().ok_or_else(|| {
            Error::new(format!("Unknown value '{}' in enumeration '{}'", name, self.name))
        })
    }

    /// Name for a value, or Klipper's `?N` for an unknown one.
    pub fn name_of(&self, v: i64) -> String {
        match self.reverse.get(&v) {
            Some(n) => n.clone(),
            None => format!("?{v}"),
        }
    }
}

/// A parameter of a message format: name, wire type, optional enumeration.
#[derive(Debug, Clone)]
pub struct ParamDef {
    pub name: String,
    pub ty: ParamType,
    pub enumeration: Option<Arc<Enumeration>>,
}

impl ParamDef {
    /// Klipper's `is_dynamic_string` for the param (false for enumerations).
    pub fn is_dynamic_string(&self) -> bool {
        self.enumeration.is_none() && self.ty.is_dynamic_string()
    }

    pub fn is_int(&self) -> bool {
        self.enumeration.is_none() && self.ty.is_int()
    }
}

/// msgproto.py `lookup_params`: params of a command/response format; the
/// first enumeration (dictionary order) whose name equals the param name or
/// is its `_suffix` applies.
pub fn lookup_params(
    msgformat: &str,
    enumerations: &[Arc<Enumeration>],
) -> Result<Vec<ParamDef>> {
    let mut out = vec![];
    for arg in msgformat.split_whitespace().skip(1) {
        let parts: Vec<&str> = arg.split('=').collect();
        if parts.len() != 2 {
            return Err(Error::new(format!("Bad parameter '{arg}' in '{msgformat}'")));
        }
        let (name, fmt) = (parts[0], parts[1]);
        let ty = ParamType::from_format(fmt)
            .ok_or_else(|| Error::new(format!("Unknown parameter type '{fmt}' in '{msgformat}'")))?;
        let enumeration = enumerations
            .iter()
            .find(|e| name == e.name || name.ends_with(&format!("_{}", e.name)))
            .cloned();
        out.push(ParamDef { name: name.to_string(), ty, enumeration });
    }
    Ok(out)
}

/// msgproto.py `lookup_output_params` (literal port of its scan, quirks
/// such as `%%u` included).
pub fn lookup_output_params(msgformat: &str) -> Result<Vec<ParamType>> {
    let mut out = vec![];
    let mut args = msgformat;
    while let Some(pos) = args.find('%') {
        let next = args.as_bytes().get(pos + 1);
        if next != Some(&b'%') {
            let mut found = None;
            for i in 0..4 {
                if let Some(f) = args.get(pos..pos + 1 + i) {
                    if let Some(t) = ParamType::from_format(f) {
                        found = Some(t);
                        break;
                    }
                }
            }
            match found {
                Some(t) => out.push(t),
                None => {
                    return Err(Error::new(format!("Invalid output format for '{msgformat}'")));
                }
            }
        }
        args = &args[pos + 1..];
    }
    Ok(out)
}

/// msgproto.py `convert_msg_format`.
pub fn convert_msg_format(msgformat: &str) -> String {
    let mut s = msgformat.to_string();
    for c in ["%u", "%i", "%hu", "%hi", "%c", "%.*s", "%*s"] {
        s = s.replace(c, "%s");
    }
    s
}

/// Parse one int at `pos`: (raw, value, new pos).
pub(crate) fn parse_int_param(ty: ParamType, s: &[u8], pos: usize) -> Result<(i64, i64, usize)> {
    let (raw, pos) = vlq::parse(s, pos)?;
    Ok((raw, ty.int_value(raw), pos))
}

/// msgproto.py `PT_string.parse`: length byte, then the bytes (a slice past
/// the end is cut short, as Python's slicing does).
pub(crate) fn parse_bytes(s: &[u8], pos: usize) -> Result<(Vec<u8>, usize)> {
    let l = vlq::byte(s, pos)? as usize;
    let start = (pos + 1).min(s.len());
    let end = (pos + l + 1).min(s.len());
    Ok((s[start..end].to_vec(), pos + l + 1))
}

pub(crate) fn encode_bytes(out: &mut Vec<u8>, v: &[u8]) -> Result<()> {
    if v.len() > 255 {
        return Err(Error::new("byte must be in range(0, 256)"));
    }
    out.push(v.len() as u8);
    out.extend_from_slice(v);
    Ok(())
}
