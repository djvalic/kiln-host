//! Python's json.loads (CPython 3.14, the C scanner in Modules/_json.c):
//! what it accepts (NaN, Infinity, -Infinity, big numbers) and its
//! JSONDecodeError texts ("Expecting ',' delimiter: line 1 column 9 (char
//! 8)"), for plugin.json (ad5x_plugins.py read_metadata).
//!
//! Values come back as serde_json values: an int beyond i64 and a float
//! that isn't finite as the string Python's str() gives them ("nan",
//! "inf", "123..."), a lone surrogate escape as U+FFFD.

use serde_json::{Map, Number, Value as Json};

struct Decoder {
    s: Vec<char>,
}

/// A JSONDecodeError: message and position (in characters)
struct DecodeError(&'static str, usize);

/// Not a value here (the scanner's StopIteration)
enum Fail {
    Stop(usize),
    Err(DecodeError),
}

impl From<DecodeError> for Fail {
    fn from(e: DecodeError) -> Fail {
        Fail::Err(e)
    }
}

fn is_ws(c: char) -> bool {
    matches!(c, ' ' | '\t' | '\n' | '\r')
}

impl Decoder {
    fn at(&self, i: usize) -> Option<char> {
        self.s.get(i).copied()
    }

    fn skip_ws(&self, mut i: usize) -> usize {
        while self.at(i).is_some_and(is_ws) {
            i += 1;
        }
        i
    }

    fn starts(&self, i: usize, word: &str) -> bool {
        word.chars().enumerate().all(|(k, c)| self.at(i + k) == Some(c))
    }

    // scanner.c scan_once_unicode
    fn scan_once(&self, i: usize) -> Result<(Json, usize), Fail> {
        let Some(c) = self.at(i) else { return Err(Fail::Stop(i)) };
        match c {
            '"' => {
                let (s, end) = self.scanstring(i + 1)?;
                Ok((Json::String(s), end))
            }
            '{' => self.parse_object(i + 1),
            '[' => self.parse_array(i + 1),
            'n' if self.starts(i, "null") => Ok((Json::Null, i + 4)),
            't' if self.starts(i, "true") => Ok((Json::Bool(true), i + 4)),
            'f' if self.starts(i, "false") => Ok((Json::Bool(false), i + 5)),
            'N' if self.starts(i, "NaN") => Ok((Json::String("nan".into()), i + 3)),
            'I' if self.starts(i, "Infinity") => Ok((Json::String("inf".into()), i + 8)),
            '-' if self.starts(i, "-Infinity") => Ok((Json::String("-inf".into()), i + 9)),
            _ => self.match_number(i),
        }
    }

    // _match_number_unicode
    fn match_number(&self, start: usize) -> Result<(Json, usize), Fail> {
        let digit = |i: usize| self.at(i).is_some_and(|c| c.is_ascii_digit());
        let mut i = start;
        if self.at(i) == Some('-') {
            i += 1;
        }
        match self.at(i) {
            Some('1'..='9') => {
                while digit(i) {
                    i += 1;
                }
            }
            Some('0') => i += 1,
            _ => return Err(Fail::Stop(start)),
        }
        let mut is_float = false;
        if self.at(i) == Some('.') && digit(i + 1) {
            is_float = true;
            i += 1;
            while digit(i) {
                i += 1;
            }
        }
        if matches!(self.at(i), Some('e' | 'E')) {
            let e_start = i;
            i += 1;
            if matches!(self.at(i), Some('+' | '-')) {
                i += 1;
            }
            let d0 = i;
            while digit(i) {
                i += 1;
            }
            if i > d0 {
                is_float = true;
            } else {
                i = e_start;
            }
        }
        let text: String = self.s[start..i].iter().collect();
        let v = if is_float {
            let f: f64 = text.parse().unwrap_or(f64::NAN);
            match Number::from_f64(f) {
                Some(n) => Json::Number(n),
                None => Json::String(if f > 0. { "inf" } else { "-inf" }.into()),
            }
        } else {
            match text.parse::<i64>() {
                Ok(n) => Json::Number(n.into()),
                // JSON ints have no leading zeros: str(int(text)) is text
                Err(_) => Json::String(text),
            }
        };
        Ok((v, i))
    }

    // scanstring_unicode; begin: just after the opening quote
    fn scanstring(&self, begin: usize) -> Result<(String, usize), DecodeError> {
        let unterminated = DecodeError("Unterminated string starting at", begin - 1);
        let mut out = String::new();
        let mut i = begin;
        loop {
            let Some(c) = self.at(i) else { return Err(unterminated) };
            match c {
                '"' => return Ok((out, i + 1)),
                '\\' => {
                    let Some(e) = self.at(i + 1) else { return Err(unterminated) };
                    if e != 'u' {
                        let r = match e {
                            '"' => '"',
                            '\\' => '\\',
                            '/' => '/',
                            'b' => '\u{8}',
                            'f' => '\u{c}',
                            'n' => '\n',
                            'r' => '\r',
                            't' => '\t',
                            _ => return Err(DecodeError("Invalid \\escape", i)),
                        };
                        out.push(r);
                        i += 2;
                        continue;
                    }
                    let (u, next) = self.hex4(i + 2, i + 1)?;
                    i = next;
                    if (0xd800..0xdc00).contains(&u) && self.at(i) == Some('\\') && self.at(i + 1) == Some('u') {
                        if let Ok((u2, next2)) = self.hex4(i + 2, i + 1)
                            && (0xdc00..0xe000).contains(&u2)
                        {
                            let cp = 0x10000 + (((u - 0xd800) << 10) | (u2 - 0xdc00));
                            out.push(char::from_u32(cp).unwrap_or('\u{fffd}'));
                            i = next2;
                            continue;
                        }
                    }
                    out.push(char::from_u32(u).unwrap_or('\u{fffd}'));
                }
                c if (c as u32) < 0x20 => return Err(DecodeError("Invalid control character at", i)),
                c => {
                    out.push(c);
                    i += 1;
                }
            }
        }
    }

    // four hex digits at i (the 'u' at upos)
    fn hex4(&self, i: usize, upos: usize) -> Result<(u32, usize), DecodeError> {
        if i + 4 > self.s.len() {
            return Err(DecodeError("Invalid \\uXXXX escape", upos));
        }
        let mut v = 0;
        for k in 0..4 {
            let d = self.s[i + k].to_digit(16).ok_or(DecodeError("Invalid \\uXXXX escape", upos))?;
            v = v * 16 + d;
        }
        Ok((v, i + 4))
    }

    // _parse_object_unicode; i: just after '{'
    fn parse_object(&self, i: usize) -> Result<(Json, usize), Fail> {
        let mut m = Map::new();
        let mut i = self.skip_ws(i);
        if self.at(i) == Some('}') {
            return Ok((Json::Object(m), i + 1));
        }
        loop {
            if self.at(i) != Some('"') {
                return Err(DecodeError("Expecting property name enclosed in double quotes", i).into());
            }
            let (key, next) = self.scanstring(i + 1)?;
            i = self.skip_ws(next);
            if self.at(i) != Some(':') {
                return Err(DecodeError("Expecting ':' delimiter", i).into());
            }
            i = self.skip_ws(i + 1);
            let (val, next) = self.scan_once(i)?;
            m.insert(key, val);
            i = self.skip_ws(next);
            if self.at(i) == Some('}') {
                return Ok((Json::Object(m), i + 1));
            }
            if self.at(i) != Some(',') {
                return Err(DecodeError("Expecting ',' delimiter", i).into());
            }
            let comma = i;
            i = self.skip_ws(i + 1);
            if self.at(i) == Some('}') {
                return Err(DecodeError("Illegal trailing comma before end of object", comma).into());
            }
        }
    }

    // _parse_array_unicode; i: just after '['
    fn parse_array(&self, i: usize) -> Result<(Json, usize), Fail> {
        let mut v = Vec::new();
        let mut i = self.skip_ws(i);
        if self.at(i) == Some(']') {
            return Ok((Json::Array(v), i + 1));
        }
        loop {
            let (val, next) = self.scan_once(i)?;
            v.push(val);
            i = self.skip_ws(next);
            if self.at(i) == Some(']') {
                return Ok((Json::Array(v), i + 1));
            }
            if self.at(i) != Some(',') {
                return Err(DecodeError("Expecting ',' delimiter", i).into());
            }
            let comma = i;
            i = self.skip_ws(i + 1);
            if self.at(i) == Some(']') {
                return Err(DecodeError("Illegal trailing comma before end of array", comma).into());
            }
        }
    }
}

// JSONDecodeError.__init__: "msg: line L column C (char P)"
fn error_text(s: &[char], e: DecodeError) -> String {
    let pos = e.1;
    let before = &s[..pos.min(s.len())];
    let lineno = before.iter().filter(|&&c| c == '\n').count() + 1;
    let colno = match before.iter().rposition(|&c| c == '\n') {
        Some(nl) => pos - nl,
        None => pos + 1,
    };
    format!("{}: line {lineno} column {colno} (char {pos})", e.0)
}

/// json.loads(s): the value, or str() of the JSONDecodeError
pub fn loads(text: &str) -> Result<Json, String> {
    let d = Decoder { s: text.chars().collect() };
    if text.starts_with('\u{feff}') {
        return Err(error_text(&d.s, DecodeError("Unexpected UTF-8 BOM (decode using utf-8-sig)", 0)));
    }
    let start = d.skip_ws(0);
    match d.scan_once(start) {
        Ok((v, end)) => {
            let end = d.skip_ws(end);
            if end != d.s.len() {
                return Err(error_text(&d.s, DecodeError("Extra data", end)));
            }
            Ok(v)
        }
        Err(Fail::Stop(i)) => Err(error_text(&d.s, DecodeError("Expecting value", i))),
        Err(Fail::Err(e)) => Err(error_text(&d.s, e)),
    }
}

/// bytes.decode('utf-8'): the text, or str() of the UnicodeDecodeError
pub fn decode_utf8(data: &[u8]) -> Result<String, String> {
    match std::str::from_utf8(data) {
        Ok(s) => Ok(s.to_string()),
        Err(e) => {
            let p = e.valid_up_to();
            let (n, reason) = match e.error_len() {
                None => (data.len() - p, "unexpected end of data"),
                Some(n) => {
                    let b = data[p];
                    let start = (0x80..=0xc1).contains(&b) || b >= 0xf5;
                    (n, if n == 1 && start { "invalid start byte" } else { "invalid continuation byte" })
                }
            };
            Err(if n == 1 {
                format!("'utf-8' codec can't decode byte 0x{:02x} in position {p}: {reason}", data[p])
            } else {
                format!("'utf-8' codec can't decode bytes in position {p}-{}: {reason}", p + n - 1)
            })
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // texts printed by CPython 3.14's json.loads
    #[test]
    fn errors() {
        let cases = [
            ("{\"a\": 1,}", "Illegal trailing comma before end of object: line 1 column 8 (char 7)"),
            ("[1,]", "Illegal trailing comma before end of array: line 1 column 3 (char 2)"),
            ("{\"a\" 1}", "Expecting ':' delimiter: line 1 column 6 (char 5)"),
            ("{\"a\": 1 \"b\": 2}", "Expecting ',' delimiter: line 1 column 9 (char 8)"),
            ("", "Expecting value: line 1 column 1 (char 0)"),
            ("  ", "Expecting value: line 1 column 3 (char 2)"),
            ("{\"a\": }", "Expecting value: line 1 column 7 (char 6)"),
            ("{a: 1}", "Expecting property name enclosed in double quotes: line 1 column 2 (char 1)"),
            ("{\"a\": \"x\\q\"}", "Invalid \\escape: line 1 column 9 (char 8)"),
            ("{\"a\": \"\\u12G4\"}", "Invalid \\uXXXX escape: line 1 column 9 (char 8)"),
            ("{\"a\": \"abc", "Unterminated string starting at: line 1 column 7 (char 6)"),
            ("{\"a\": \"a\u{1}\"}", "Invalid control character at: line 1 column 9 (char 8)"),
            ("{\"a\": 1} x", "Extra data: line 1 column 10 (char 9)"),
            ("\u{feff}{}", "Unexpected UTF-8 BOM (decode using utf-8-sig): line 1 column 1 (char 0)"),
            ("{\"a\": 01}", "Expecting ',' delimiter: line 1 column 8 (char 7)"),
            ("{\"a\": -}", "Expecting value: line 1 column 7 (char 6)"),
            ("[1 2]", "Expecting ',' delimiter: line 1 column 4 (char 3)"),
            ("{\"a\":\n [1,\n 2,]}", "Illegal trailing comma before end of array: line 3 column 3 (char 13)"),
            ("{\"a\": \"é\u{2}\"}", "Invalid control character at: line 1 column 9 (char 8)"),
            ("{\"a\": tru}", "Expecting value: line 1 column 7 (char 6)"),
            ("{\"a\": \"\\", "Unterminated string starting at: line 1 column 7 (char 6)"),
            ("{\"a\": \"\\u12", "Invalid \\uXXXX escape: line 1 column 9 (char 8)"),
            ("{,}", "Expecting property name enclosed in double quotes: line 1 column 2 (char 1)"),
            ("[,]", "Expecting value: line 1 column 2 (char 1)"),
            ("{\"a\":1,,}", "Expecting property name enclosed in double quotes: line 1 column 8 (char 7)"),
        ];
        for (s, want) in cases {
            assert_eq!(loads(s).unwrap_err(), want, "{s:?}");
        }
    }

    #[test]
    fn values() {
        let v = loads("{\"a\": NaN, \"b\": Infinity, \"c\": -Infinity, \"d\": 1e400, \"e\": 12345678901234567890123, \"f\": -0.0, \"g\": \"\\ud83d\\ude00\"}").unwrap();
        assert_eq!(v["a"], "nan");
        assert_eq!(v["b"], "inf");
        assert_eq!(v["c"], "-inf");
        assert_eq!(v["d"], "inf");
        assert_eq!(v["e"], "12345678901234567890123");
        assert_eq!(v["f"].as_f64(), Some(-0.0));
        assert_eq!(v["g"], "\u{1f600}");
        assert_eq!(loads(" [1, 2.5, true, null] ").unwrap(), serde_json::json!([1, 2.5, true, null]));
    }

    // texts printed by CPython's bytes.decode('utf-8')
    #[test]
    fn utf8() {
        assert_eq!(decode_utf8(b"\xff{}").unwrap_err(), "'utf-8' codec can't decode byte 0xff in position 0: invalid start byte");
        assert_eq!(decode_utf8(b"ab\xe2\x28").unwrap_err(), "'utf-8' codec can't decode byte 0xe2 in position 2: invalid continuation byte");
        assert_eq!(decode_utf8(b"\xe2\x82\x28").unwrap_err(), "'utf-8' codec can't decode bytes in position 0-1: invalid continuation byte");
        assert_eq!(decode_utf8(b"x\xe2\x82").unwrap_err(), "'utf-8' codec can't decode bytes in position 1-2: unexpected end of data");
        assert_eq!(decode_utf8(b"\xed\xa0\x80").unwrap_err(), "'utf-8' codec can't decode byte 0xed in position 0: invalid continuation byte");
    }
}
