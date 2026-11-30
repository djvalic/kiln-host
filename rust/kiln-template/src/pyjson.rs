//! The oracle's JSON form of Python values (tools/edge-oracle/jinja/
//! pyjson.py): JSON plus {"$float": "nan"|"inf"|"-inf"}, {"$tuple": [...]},
//! {"$coord": [...]}, {"$dict": [[k, v], ...]}. Objects keep their order;
//! floats are parsed correctly rounded (as Python's float()).

use crate::value::{Dict, Value};
use std::rc::Rc;

pub struct Parser<'a> {
    s: &'a [u8],
    i: usize,
}

pub type JResult<T> = Result<T, String>;

/// A plain JSON tree (the corpus' structure); values become Value with
/// `to_value`
#[derive(Clone, Debug)]
pub enum Json {
    Null,
    Bool(bool),
    Int(i64),
    BigInt(String),
    Float(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

impl Json {
    pub fn get(&self, k: &str) -> Option<&Json> {
        match self {
            Json::Obj(o) => o.iter().find(|(a, _)| a == k).map(|(_, v)| v),
            _ => None,
        }
    }
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Json::Str(s) => Some(s),
            _ => None,
        }
    }
    pub fn as_arr(&self) -> &[Json] {
        match self {
            Json::Arr(a) => a,
            _ => &[],
        }
    }
    pub fn as_obj(&self) -> &[(String, Json)] {
        match self {
            Json::Obj(o) => o,
            _ => &[],
        }
    }
}

/// pyjson.from_json
pub fn to_value(j: &Json) -> Value {
    match j {
        Json::Null => Value::None,
        Json::Bool(b) => Value::Bool(*b),
        Json::Int(i) => Value::Int(*i),
        Json::BigInt(s) => Value::BigInt(Rc::from(s.as_str())),
        Json::Float(f) => Value::Float(*f),
        Json::Str(s) => Value::str(s),
        Json::Arr(a) => Value::list(a.iter().map(to_value).collect()),
        Json::Obj(o) => {
            if o.len() == 1 {
                let (k, x) = &o[0];
                match k.as_str() {
                    "$float" => {
                        return Value::Float(match x.as_str() {
                            Some("nan") => f64::NAN,
                            Some("inf") => f64::INFINITY,
                            Some("-inf") => f64::NEG_INFINITY,
                            _ => f64::NAN,
                        });
                    }
                    "$tuple" => return Value::tuple(x.as_arr().iter().map(to_value).collect()),
                    "$coord" => return Value::Coord(Rc::new(x.as_arr().iter().map(to_value).collect())),
                    "$dict" => {
                        let mut d = Dict::new();
                        for p in x.as_arr() {
                            let p = p.as_arr();
                            if p.len() == 2 {
                                d.set(to_value(&p[0]), to_value(&p[1]));
                            }
                        }
                        return Value::dict(d);
                    }
                    _ => {}
                }
            }
            let mut d = Dict::new();
            for (k, v) in o {
                d.set(Value::str(k), to_value(v));
            }
            Value::dict(d)
        }
    }
}

impl<'a> Parser<'a> {
    pub fn new(s: &'a str) -> Parser<'a> {
        Parser { s: s.as_bytes(), i: 0 }
    }
    fn ws(&mut self) {
        while self.i < self.s.len() && matches!(self.s[self.i], b' ' | b'\t' | b'\n' | b'\r') {
            self.i += 1;
        }
    }
    fn err<T>(&self, m: &str) -> JResult<T> {
        Err(format!("json: {m} at byte {}", self.i))
    }
    pub fn parse(&mut self) -> JResult<Json> {
        self.ws();
        let v = self.value()?;
        self.ws();
        if self.i != self.s.len() {
            return self.err("trailing data");
        }
        Ok(v)
    }
    fn value(&mut self) -> JResult<Json> {
        self.ws();
        let Some(&c) = self.s.get(self.i) else { return self.err("end of input") };
        match c {
            b'{' => {
                self.i += 1;
                let mut o = Vec::new();
                self.ws();
                if self.s.get(self.i) == Some(&b'}') {
                    self.i += 1;
                    return Ok(Json::Obj(o));
                }
                loop {
                    self.ws();
                    let k = self.string()?;
                    self.ws();
                    if self.s.get(self.i) != Some(&b':') {
                        return self.err("expected ':'");
                    }
                    self.i += 1;
                    let v = self.value()?;
                    o.push((k, v));
                    self.ws();
                    match self.s.get(self.i) {
                        Some(b',') => self.i += 1,
                        Some(b'}') => {
                            self.i += 1;
                            return Ok(Json::Obj(o));
                        }
                        _ => return self.err("expected ',' or '}'"),
                    }
                }
            }
            b'[' => {
                self.i += 1;
                let mut a = Vec::new();
                self.ws();
                if self.s.get(self.i) == Some(&b']') {
                    self.i += 1;
                    return Ok(Json::Arr(a));
                }
                loop {
                    a.push(self.value()?);
                    self.ws();
                    match self.s.get(self.i) {
                        Some(b',') => self.i += 1,
                        Some(b']') => {
                            self.i += 1;
                            return Ok(Json::Arr(a));
                        }
                        _ => return self.err("expected ',' or ']'"),
                    }
                }
            }
            b'"' => Ok(Json::Str(self.string()?)),
            b't' if self.s[self.i..].starts_with(b"true") => {
                self.i += 4;
                Ok(Json::Bool(true))
            }
            b'f' if self.s[self.i..].starts_with(b"false") => {
                self.i += 5;
                Ok(Json::Bool(false))
            }
            b'n' if self.s[self.i..].starts_with(b"null") => {
                self.i += 4;
                Ok(Json::Null)
            }
            b'N' if self.s[self.i..].starts_with(b"NaN") => {
                self.i += 3;
                Ok(Json::Float(f64::NAN))
            }
            b'I' if self.s[self.i..].starts_with(b"Infinity") => {
                self.i += 8;
                Ok(Json::Float(f64::INFINITY))
            }
            b'-' if self.s[self.i..].starts_with(b"-Infinity") => {
                self.i += 9;
                Ok(Json::Float(f64::NEG_INFINITY))
            }
            _ => self.number(),
        }
    }
    fn number(&mut self) -> JResult<Json> {
        let st = self.i;
        let mut is_float = false;
        while self.i < self.s.len() {
            match self.s[self.i] {
                b'0'..=b'9' | b'-' | b'+' => {}
                b'.' | b'e' | b'E' => is_float = true,
                _ => break,
            }
            self.i += 1;
        }
        let t = std::str::from_utf8(&self.s[st..self.i]).unwrap();
        if t.is_empty() {
            return self.err("unexpected character");
        }
        if is_float {
            t.parse::<f64>().map(Json::Float).map_err(|_| format!("json: bad number {t}"))
        } else {
            match t.parse::<i64>() {
                Ok(i) => Ok(Json::Int(i)),
                Err(_) => Ok(Json::BigInt(t.to_string())),
            }
        }
    }
    fn hex4(&mut self) -> JResult<u32> {
        if self.i + 4 > self.s.len() {
            return self.err("short \\u escape");
        }
        let h = std::str::from_utf8(&self.s[self.i..self.i + 4]).map_err(|e| e.to_string())?;
        self.i += 4;
        u32::from_str_radix(h, 16).map_err(|e| e.to_string())
    }
    fn string(&mut self) -> JResult<String> {
        if self.s.get(self.i) != Some(&b'"') {
            return self.err("expected a string");
        }
        self.i += 1;
        let mut out: Vec<u8> = Vec::new();
        loop {
            let Some(&c) = self.s.get(self.i) else { return self.err("unterminated string") };
            self.i += 1;
            match c {
                b'"' => break,
                b'\\' => {
                    let Some(&e) = self.s.get(self.i) else { return self.err("bad escape") };
                    self.i += 1;
                    let ch: u32 = match e {
                        b'"' => '"' as u32,
                        b'\\' => '\\' as u32,
                        b'/' => '/' as u32,
                        b'b' => 8,
                        b'f' => 12,
                        b'n' => 10,
                        b'r' => 13,
                        b't' => 9,
                        b'u' => {
                            let mut u = self.hex4()?;
                            if (0xd800..0xdc00).contains(&u) && self.s[self.i..].starts_with(b"\\u") {
                                self.i += 2;
                                let lo = self.hex4()?;
                                u = 0x10000 + ((u - 0xd800) << 10) + (lo - 0xdc00);
                            }
                            u
                        }
                        _ => return self.err("bad escape"),
                    };
                    let ch = char::from_u32(ch).unwrap_or('\u{fffd}');
                    let mut b = [0u8; 4];
                    out.extend_from_slice(ch.encode_utf8(&mut b).as_bytes());
                }
                _ => out.push(c),
            }
        }
        String::from_utf8(out).map_err(|e| e.to_string())
    }
}

pub fn parse(s: &str) -> JResult<Json> {
    Parser::new(s).parse()
}
