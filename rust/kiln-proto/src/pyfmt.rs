//! The bits of Python that Klipper's text form depends on: `repr(bytes)`
//! (kiln-py's), the `%` operator with `%s`, `int(x, 0)`, and msgproto's
//! `_parse_buffer`.

use crate::{Error, Result};

/// CPython `repr()` of a bytes object (kiln-py's).
pub use kiln_py::repr_bytes as bytes_repr;

/// Python `fmt % tuple(args)` for formats made by msgproto's
/// `convert_msg_format` (only `%s` and `%%`).
pub fn percent(fmt: &str, args: &[String]) -> Result<String> {
    let mut out = String::with_capacity(fmt.len() + 16);
    let mut it = args.iter();
    let mut chars = fmt.chars();
    while let Some(c) = chars.next() {
        if c != '%' {
            out.push(c);
            continue;
        }
        match chars.next() {
            Some('%') => out.push('%'),
            Some('s') => match it.next() {
                Some(a) => out.push_str(a),
                None => return Err(Error::new("not enough arguments for format string")),
            },
            Some(o) => {
                return Err(Error::new(format!("unsupported format character '{o}'")));
            }
            None => return Err(Error::new("incomplete format")),
        }
    }
    if it.next().is_some() {
        return Err(Error::new("not all arguments converted during string formatting"));
    }
    Ok(out)
}

/// Python `int(s, base)` for base 0 (prefix decides) or 16, into i128.
pub fn parse_int(s: &str, base: u32) -> Result<i128> {
    // int()'s ValueError shows the argument's repr()
    kiln_py::parse_int_base(s, base)
        .map_err(|_| Error::new(format!("invalid literal for int() with base {base}: {}", kiln_py::repr_str(s))))
}

/// msgproto.py `_parse_buffer`: `int(value, 16)` written out as
/// `len(value) // 2` bytes, big endian, low bytes kept (two's complement
/// for a negative value).
pub fn parse_buffer(value: &str) -> Result<Vec<u8>> {
    if value.is_empty() {
        return Ok(vec![]);
    }
    let n = value.len() / 2;
    let t = value.trim();
    let (neg, t) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let lower = t.to_ascii_lowercase();
    let body = lower.strip_prefix("0x").map(|r| r.strip_prefix('_').unwrap_or(r)).unwrap_or(&lower);
    let bad = || Error::new(format!("invalid literal for int() with base 16: {}", kiln_py::repr_str(value)));
    if body.is_empty() || body.starts_with('_') || body.ends_with('_') || body.contains("__") {
        return Err(bad());
    }
    // big number as little endian bytes
    let mut mag: Vec<u8> = vec![];
    for c in body.chars().filter(|&c| c != '_') {
        let d = c.to_digit(16).ok_or_else(bad)? as u16;
        let mut carry = d;
        for b in mag.iter_mut() {
            let x = (*b as u16) * 16 + carry;
            *b = x as u8;
            carry = x >> 8;
        }
        if carry != 0 {
            mag.push(carry as u8);
        }
    }
    let mut out: Vec<u8> = (0..n).map(|i| mag.get(i).copied().unwrap_or(0)).collect();
    if neg {
        // two's complement of the low n bytes
        let mut carry = 1u16;
        for b in out.iter_mut() {
            let x = (!*b) as u16 + carry;
            *b = x as u8;
            carry = x >> 8;
        }
    }
    out.reverse();
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ints() {
        assert_eq!(parse_int("10", 0).unwrap(), 10);
        assert_eq!(parse_int("-0x1F", 0).unwrap(), -31);
        assert_eq!(parse_int("0b101", 0).unwrap(), 5);
        assert_eq!(parse_int("1_000", 0).unwrap(), 1000);
        assert_eq!(parse_int("00", 0).unwrap(), 0);
        assert!(parse_int("010", 0).is_err());
        assert!(parse_int("1__0", 0).is_err());
        assert!(parse_int("abc", 0).is_err());
        // the message quotes the argument as Python's repr()
        let e = parse_int("it's", 0).unwrap_err().to_string();
        assert_eq!(e, "invalid literal for int() with base 0: \"it's\"");
        let e = parse_buffer("0x\t").unwrap_err().to_string();
        assert_eq!(e, "invalid literal for int() with base 16: '0x\\t'");
    }

    #[test]
    fn buffers() {
        assert_eq!(parse_buffer("").unwrap(), b"");
        assert_eq!(parse_buffer("0102ff").unwrap(), [1, 2, 0xff]);
        assert_eq!(parse_buffer("abc").unwrap(), [0xbc]);
        assert_eq!(parse_buffer("0x12").unwrap(), [0x00, 0x12]);
        assert_eq!(parse_buffer("-1").unwrap(), [0xff]);
        assert_eq!(parse_buffer("-0001").unwrap(), [0xff, 0xff]);
    }

    #[test]
    fn percent_fmt() {
        let a = vec!["1".to_string(), "x".to_string()];
        assert_eq!(percent("a=%s b=%s 100%%", &a).unwrap(), "a=1 b=x 100%");
        assert!(percent("a=%s", &a).is_err());
        assert!(percent("a=%s %s %s", &a).is_err());
    }
}
