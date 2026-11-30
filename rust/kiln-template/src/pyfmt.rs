//! Python's string formatting: `str % args` (Objects/unicodeobject.c
//! PyUnicode_Format), `str.format()` and format(value, spec) for str, int
//! and float (the format spec mini-language), float text for %e/%f/%g
//! (exact decimal values, ties to even, as PyOS_double_to_string).

use crate::error::{PyErr, PyResult};
use crate::value::*;

/// The decimal integer of a float's integer part (int(x)): kiln-py's
pub fn float_int_text(x: f64) -> PyResult<String> {
    kiln_py::fmt_d_float(x).map_err(|e| {
        let (ty, msg) = e.split_once(": ").unwrap();
        PyErr::new(ty, msg)
    })
}

/// int(x) of a float as an i64 (None beyond i64)
pub fn float_to_i64(x: f64) -> PyResult<Option<i64>> {
    let t = float_int_text(x)?;
    Ok(t.parse::<i64>().ok())
}

fn exp_fix(s: &str, upper: bool) -> String {
    // Rust's "1.5e3" -> "1.5e+03"
    let (m, e) = s.split_once('e').unwrap();
    let (sign, digits) = if let Some(d) = e.strip_prefix('-') { ('-', d) } else { ('+', e) };
    let mut out = String::with_capacity(m.len() + 5);
    out.push_str(m);
    out.push(if upper { 'E' } else { 'e' });
    out.push(sign);
    if digits.len() < 2 {
        out.push('0');
    }
    out.push_str(digits);
    out
}

fn special(x: f64, upper: bool) -> Option<String> {
    if x.is_nan() {
        return Some(if upper { "NAN" } else { "nan" }.into());
    }
    if x.is_infinite() {
        let s = if x > 0.0 { "inf" } else { "-inf" };
        return Some(if upper { s.to_uppercase() } else { s.into() });
    }
    None
}

/// '%.Nf' (alt: '#', the point kept): kiln-py's, with %F's capitals
pub fn fmt_f(x: f64, prec: usize, alt: bool, upper: bool) -> String {
    let mut s = kiln_py::fmt_f(x, prec);
    if !x.is_finite() {
        if upper {
            s = s.to_uppercase();
        }
        return s;
    }
    if alt && prec == 0 {
        s.push('.');
    }
    s
}

/// '%.Ne'
pub fn fmt_e(x: f64, prec: usize, alt: bool, upper: bool) -> String {
    if let Some(s) = special(x, upper) {
        return s;
    }
    let mut s = format!("{:.*e}", prec, x);
    if alt && prec == 0 {
        let i = s.find('e').unwrap();
        s.insert(i, '.');
    }
    exp_fix(&s, upper)
}

fn strip_zeros(s: &str) -> String {
    if s.contains('.') { s.trim_end_matches('0').trim_end_matches('.').to_string() } else { s.to_string() }
}

/// '%.Ng' (alt: trailing zeros kept)
pub fn fmt_g(x: f64, prec: usize, alt: bool, upper: bool) -> String {
    if let Some(s) = special(x, upper) {
        return s;
    }
    let p = prec.max(1);
    let e = format!("{:.*e}", p - 1, x);
    let exp: i32 = e.split_once('e').unwrap().1.parse().unwrap();
    if -4 <= exp && exp < p as i32 {
        let s = format!("{:.*}", (p as i32 - 1 - exp) as usize, x);
        if alt {
            if s.contains('.') { s } else { s + "." }
        } else {
            strip_zeros(&s)
        }
    } else {
        let (m, _) = e.split_once('e').unwrap();
        let m = if alt {
            if m.contains('.') { m.to_string() } else { format!("{m}.") }
        } else {
            strip_zeros(m)
        };
        exp_fix(&format!("{m}e{exp}"), upper)
    }
}

/// format(x, '.Ng')-style with no type: repr-like (at least one digit
/// after the point, scientific when exp >= p - 1... as format_float_short
/// with 'r' / precision and Py_DTSF_ADD_DOT_0)
fn fmt_none_prec(x: f64, prec: usize) -> String {
    if let Some(s) = special(x, false) {
        return s;
    }
    let p = prec.max(1);
    let e = format!("{:.*e}", p - 1, x);
    let exp: i32 = e.split_once('e').unwrap().1.parse().unwrap();
    if -4 <= exp && exp < p as i32 {
        let s = strip_zeros(&format!("{:.*}", (p as i32 - 1 - exp) as usize, x));
        if s.contains('.') || s.contains("inf") { s } else { s + ".0" }
    } else {
        let (m, _) = e.split_once('e').unwrap();
        exp_fix(&format!("{}e{exp}", strip_zeros(m)), false)
    }
}

/// ascii(): repr with non-ASCII escaped
pub fn ascii_of(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        let u = c as u32;
        if u < 0x80 {
            out.push(c);
        } else if u <= 0xff {
            out.push_str(&format!("\\x{u:02x}"));
        } else if u <= 0xffff {
            out.push_str(&format!("\\u{u:04x}"));
        } else {
            out.push_str(&format!("\\U{u:08x}"));
        }
    }
    out
}

#[derive(Default, Clone, Copy)]
struct Flags {
    ljust: bool,
    sign: bool,
    blank: bool,
    alt: bool,
    zero: bool,
}

fn is_mapping(v: &Value) -> bool {
    // PyMapping_Check (has __getitem__), not a tuple or a str
    matches!(v, Value::Dict(_) | Value::List(_) | Value::Undefined(_) | Value::Printer(_) | Value::Range(..))
}

fn pad_number(body: String, prefix: &str, f: Flags, width: usize) -> String {
    // body may start with '-'; prefix ("0x") goes after the sign
    let (neg, digits) = match body.strip_prefix('-') {
        Some(d) => (true, d.to_string()),
        None => (false, body),
    };
    let sign = if neg {
        "-"
    } else if f.sign {
        "+"
    } else if f.blank {
        " "
    } else {
        ""
    };
    let len = sign.len() + prefix.len() + digits.chars().count();
    if len >= width {
        return format!("{sign}{prefix}{digits}");
    }
    let n = width - len;
    if f.ljust {
        format!("{sign}{prefix}{digits}{}", " ".repeat(n))
    } else if f.zero {
        format!("{sign}{prefix}{}{digits}", "0".repeat(n))
    } else {
        format!("{}{sign}{prefix}{digits}", " ".repeat(n))
    }
}

fn pad_text(s: String, f: Flags, width: usize) -> String {
    let len = s.chars().count();
    if len >= width {
        return s;
    }
    if f.ljust { format!("{s}{}", " ".repeat(width - len)) } else { format!("{}{s}", " ".repeat(width - len)) }
}

/// The int of %d: ints, bools, floats truncated (PyNumber_Long)
fn int_text_of(v: &Value, c: char) -> PyResult<String> {
    match v {
        Value::Int(i) => Ok(i.to_string()),
        Value::Bool(b) => Ok((*b as i64).to_string()),
        Value::BigInt(s) => Ok(s.replace('_', "")),
        Value::Float(x) => float_int_text(*x),
        Value::Undefined(u) => Err(undefined_error(u)),
        _ => Err(PyErr::type_error(format!("%{c} format: a real number is required, not {}", v.type_name()))),
    }
}

fn int_of_index(v: &Value, c: char) -> PyResult<i64> {
    match v {
        Value::Int(i) => Ok(*i),
        Value::Bool(b) => Ok(*b as i64),
        Value::Undefined(u) => Err(undefined_error(u)),
        _ => Err(PyErr::type_error(format!("%{c} format: an integer is required, not {}", v.type_name()))),
    }
}

/// PyFloat_AsDouble of a % argument
fn float_of(v: &Value) -> PyResult<f64> {
    match v {
        Value::Float(f) => Ok(*f),
        Value::Int(i) => Ok(*i as f64),
        Value::Bool(b) => Ok(*b as i64 as f64),
        Value::Undefined(u) => Err(undefined_error(u)),
        _ => Err(PyErr::type_error(format!("must be real number, not {}", v.type_name()))),
    }
}

fn radix_text(i: i64, radix: u32, upper: bool) -> String {
    let neg = i < 0;
    let mut u = (i as i128).unsigned_abs();
    if u == 0 {
        return "0".into();
    }
    let mut d = Vec::new();
    while u > 0 {
        let r = (u % radix as u128) as u32;
        d.push(std::char::from_digit(r, radix).unwrap());
        u /= radix as u128;
    }
    let mut s: String = d.iter().rev().collect();
    if upper {
        s = s.to_uppercase();
    }
    if neg { format!("-{s}") } else { s }
}

/// fmt % args
pub fn percent_format(fmt: &str, args: &Value) -> PyResult<String> {
    let chars: Vec<char> = fmt.chars().collect();
    let tuple: Option<&[Value]> = match args {
        Value::Tuple(t) | Value::Coord(t) => Some(t),
        _ => None,
    };
    let dict = if tuple.is_none() && !matches!(args, Value::Str(_)) && is_mapping(args) { Some(args) } else { None };
    let arglen: i64 = tuple.map_or(-1, |t| t.len() as i64);
    let mut argidx: i64 = if tuple.is_some() { 0 } else { -2 };
    let mut out = String::with_capacity(fmt.len() + 8);
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        if c != '%' {
            out.push(c);
            i += 1;
            continue;
        }
        i += 1;
        let incomplete = || PyErr::value_error("incomplete format");
        let mut keyed: Option<Value> = None;
        if chars.get(i) == Some(&'(') {
            let Some(d) = dict else {
                return Err(PyErr::type_error("format requires a mapping"));
            };
            let mut depth = 1;
            let start = i + 1;
            i += 1;
            while i < chars.len() && depth > 0 {
                match chars[i] {
                    '(' => depth += 1,
                    ')' => depth -= 1,
                    _ => {}
                }
                i += 1;
            }
            if depth > 0 {
                return Err(PyErr::value_error("incomplete format key"));
            }
            let key: String = chars[start..i - 1].iter().collect();
            let v = match d {
                Value::Dict(dd) => dd
                    .borrow()
                    .get(&Value::string(key.clone()))
                    .cloned()
                    .ok_or_else(|| PyErr::new("KeyError", kiln_py::repr_str(&key)))?,
                other => crate::ops::getitem(other, &Value::string(key.clone()))?,
            };
            keyed = Some(v);
        }
        let mut f = Flags::default();
        while let Some(&ch) = chars.get(i) {
            match ch {
                '-' => f.ljust = true,
                '+' => f.sign = true,
                ' ' => f.blank = true,
                '#' => f.alt = true,
                '0' => f.zero = true,
                _ => break,
            }
            i += 1;
        }
        let mut next_arg = |keyed: &mut Option<Value>| -> PyResult<Value> {
            if let Some(k) = keyed.take() {
                // the key's value becomes the (single, used) argument
                argidx = -1;
                return Ok(k);
            }
            if let Some(t) = tuple {
                if argidx < arglen {
                    argidx += 1;
                    return Ok(t[(argidx - 1) as usize].clone());
                }
                return Err(PyErr::type_error("not enough arguments for format string"));
            }
            if argidx == -2 {
                argidx = -1;
                return Ok(args.clone());
            }
            Err(PyErr::type_error("not enough arguments for format string"))
        };
        let mut width: usize = 0;
        if chars.get(i) == Some(&'*') {
            let v = next_arg(&mut None)?;
            let Some(w) = as_int(&v).filter(|_| !matches!(v, Value::Float(_))) else {
                return Err(PyErr::type_error("* wants int"));
            };
            if w < 0 {
                f.ljust = true;
            }
            width = w.unsigned_abs() as usize;
            i += 1;
        } else {
            while let Some(d) = chars.get(i).and_then(|c| c.to_digit(10)) {
                width = width * 10 + d as usize;
                i += 1;
            }
        }
        let mut prec: Option<usize> = None;
        if chars.get(i) == Some(&'.') {
            i += 1;
            if chars.get(i) == Some(&'*') {
                let v = next_arg(&mut None)?;
                let Some(p) = as_int(&v).filter(|_| !matches!(v, Value::Float(_))) else {
                    return Err(PyErr::type_error("* wants int"));
                };
                prec = Some(p.max(0) as usize);
                i += 1;
            } else {
                let mut p = 0;
                while let Some(d) = chars.get(i).and_then(|c| c.to_digit(10)) {
                    p = p * 10 + d as usize;
                    i += 1;
                }
                prec = Some(p);
            }
        }
        // length modifiers are skipped
        while matches!(chars.get(i), Some('h') | Some('l') | Some('L')) {
            i += 1;
        }
        let Some(&conv) = chars.get(i) else {
            return Err(incomplete());
        };
        let conv_index = i;
        i += 1;
        if conv == '%' {
            out.push('%');
            continue;
        }
        let v = next_arg(&mut keyed)?;
        let piece = match conv {
            's' | 'r' | 'a' => {
                let mut s = match conv {
                    's' => to_str(&v)?,
                    'r' => repr(&v)?,
                    _ => ascii_of(&repr(&v)?),
                };
                if let Some(p) = prec {
                    s = s.chars().take(p).collect();
                }
                pad_text(s, f, width)
            }
            'd' | 'i' | 'u' => {
                let mut t = int_text_of(&v, conv)?;
                if let Some(p) = prec {
                    let (neg, d) = match t.strip_prefix('-') {
                        Some(d) => (true, d.to_string()),
                        None => (false, t.clone()),
                    };
                    if d.len() < p {
                        t = format!("{}{}{}", if neg { "-" } else { "" }, "0".repeat(p - d.len()), d);
                    }
                }
                pad_number(t, "", f, width)
            }
            'x' | 'X' | 'o' => {
                let n = int_of_index(&v, conv)?;
                let (radix, upper) = match conv {
                    'x' => (16, false),
                    'X' => (16, true),
                    _ => (8, false),
                };
                let mut t = radix_text(n, radix, upper);
                if let Some(p) = prec {
                    let (neg, d) = match t.strip_prefix('-') {
                        Some(d) => (true, d.to_string()),
                        None => (false, t.clone()),
                    };
                    if d.len() < p {
                        t = format!("{}{}{}", if neg { "-" } else { "" }, "0".repeat(p - d.len()), d);
                    }
                }
                let prefix = if f.alt {
                    match conv {
                        'x' => "0x",
                        'X' => "0X",
                        _ => "0o",
                    }
                } else {
                    ""
                };
                pad_number(t, prefix, f, width)
            }
            'e' | 'E' | 'f' | 'F' | 'g' | 'G' => {
                let x = float_of(&v)?;
                let p = prec.unwrap_or(6);
                let upper = conv.is_ascii_uppercase();
                let t = match conv.to_ascii_lowercase() {
                    'e' => fmt_e(x, p, f.alt, upper),
                    'f' => fmt_f(x, p, f.alt, upper),
                    _ => fmt_g(x, p, f.alt, upper),
                };
                pad_number(t, "", f, width)
            }
            'c' => {
                let ch = match &v {
                    Value::Str(s) if s.chars().count() == 1 => s.to_string(),
                    Value::Str(s) => {
                        return Err(PyErr::type_error(format!(
                            "%c requires an int or a unicode character, not a string of length {}",
                            s.chars().count()
                        )));
                    }
                    Value::Int(_) | Value::Bool(_) => {
                        let n = as_int(&v).unwrap();
                        match u32::try_from(n).ok().and_then(char::from_u32) {
                            Some(c) => c.to_string(),
                            None => return Err(PyErr::overflow("%c arg not in range(0x110000)")),
                        }
                    }
                    _ => {
                        return Err(PyErr::type_error(format!(
                            "%c requires an int or a unicode character, not {}",
                            v.type_name()
                        )));
                    }
                };
                pad_text(ch, f, width)
            }
            other => {
                return Err(PyErr::value_error(format!(
                    "unsupported format character '{}' (0x{:x}) at index {}",
                    other, other as u32, conv_index
                )));
            }
        };
        out.push_str(&piece);
    }
    if argidx < arglen && dict.is_none() {
        return Err(PyErr::type_error("not all arguments converted during string formatting"));
    }
    Ok(out)
}

// ---- format(value, spec) -------------------------------------------------

struct Spec {
    fill: char,
    align: Option<char>,
    sign: Option<char>,
    z: bool,
    alt: bool,
    zero: bool,
    width: usize,
    grouping: Option<char>,
    prec: Option<usize>,
    ty: Option<char>,
}

fn parse_spec(spec: &str) -> PyResult<Spec> {
    let c: Vec<char> = spec.chars().collect();
    let mut i = 0;
    let mut s = Spec {
        fill: ' ',
        align: None,
        sign: None,
        z: false,
        alt: false,
        zero: false,
        width: 0,
        grouping: None,
        prec: None,
        ty: None,
    };
    let is_align = |ch: char| matches!(ch, '<' | '>' | '^' | '=');
    if c.len() >= 2 && is_align(c[1]) {
        s.fill = c[0];
        s.align = Some(c[1]);
        i = 2;
    } else if !c.is_empty() && is_align(c[0]) {
        s.align = Some(c[0]);
        i = 1;
    }
    if let Some(&ch) = c.get(i) {
        if matches!(ch, '+' | '-' | ' ') {
            s.sign = Some(ch);
            i += 1;
        }
    }
    if c.get(i) == Some(&'z') {
        s.z = true;
        i += 1;
    }
    if c.get(i) == Some(&'#') {
        s.alt = true;
        i += 1;
    }
    if c.get(i) == Some(&'0') {
        s.zero = true;
        if s.align.is_none() {
            s.fill = '0';
            s.align = Some('=');
        }
        i += 1;
    }
    while let Some(d) = c.get(i).and_then(|ch| ch.to_digit(10)) {
        s.width = s.width * 10 + d as usize;
        i += 1;
    }
    if matches!(c.get(i), Some(',') | Some('_')) {
        s.grouping = Some(c[i]);
        i += 1;
    }
    if c.get(i) == Some(&'.') {
        i += 1;
        let mut p = 0;
        let mut any = false;
        while let Some(d) = c.get(i).and_then(|ch| ch.to_digit(10)) {
            p = p * 10 + d as usize;
            i += 1;
            any = true;
        }
        if !any {
            return Err(PyErr::value_error("Format specifier missing precision"));
        }
        s.prec = Some(p);
    }
    if i < c.len() {
        s.ty = Some(c[i]);
        i += 1;
    }
    if i < c.len() {
        return Err(PyErr::value_error("Invalid format specifier"));
    }
    Ok(s)
}

fn group(digits: &str, sep: char) -> String {
    let n = digits.len();
    let mut out = String::with_capacity(n + n / 3);
    for (k, ch) in digits.chars().enumerate() {
        if k > 0 && (n - k) % 3 == 0 {
            out.push(sep);
        }
        out.push(ch);
    }
    out
}

fn align_num(body: &str, s: &Spec) -> String {
    let (neg, rest) = match body.strip_prefix('-') {
        Some(r) => (true, r),
        None => (false, body),
    };
    let sign = if neg {
        "-"
    } else {
        match s.sign {
            Some('+') => "+",
            Some(' ') => " ",
            _ => "",
        }
    };
    align(sign, rest, s, '>')
}

fn align(sign: &str, rest: &str, s: &Spec, default: char) -> String {
    let len = sign.chars().count() + rest.chars().count();
    if len >= s.width {
        return format!("{sign}{rest}");
    }
    let n = s.width - len;
    let fill = |k: usize| s.fill.to_string().repeat(k);
    match s.align.unwrap_or(default) {
        '<' => format!("{sign}{rest}{}", fill(n)),
        '^' => format!("{}{sign}{rest}{}", fill(n / 2), fill(n - n / 2)),
        '=' => format!("{sign}{}{rest}", fill(n)),
        _ => format!("{}{sign}{rest}", fill(n)),
    }
}

fn format_float(x: f64, s: &Spec) -> PyResult<String> {
    let mut x = x;
    let ty = s.ty;
    let mut body = match ty {
        None => match s.prec {
            None => crate::value::float_repr(x),
            Some(p) => fmt_none_prec(x, p),
        },
        Some('e') | Some('E') => fmt_e(x, s.prec.unwrap_or(6), s.alt, ty == Some('E')),
        Some('f') | Some('F') => fmt_f(x, s.prec.unwrap_or(6), s.alt, ty == Some('F')),
        Some('g') | Some('G') | Some('n') => fmt_g(x, s.prec.unwrap_or(6), s.alt, ty == Some('G')),
        Some('%') => {
            x *= 100.0;
            let mut t = fmt_f(x, s.prec.unwrap_or(6), s.alt, false);
            t.push('%');
            t
        }
        Some(c) => {
            return Err(PyErr::value_error(format!("Unknown format code '{c}' for object of type 'float'")));
        }
    };
    if s.z && body.starts_with('-') && body[1..].chars().all(|c| c == '0' || c == '.' || c == '%' || c == 'e') {
        body = body[1..].to_string();
    }
    if let Some(g) = s.grouping {
        let (neg, rest) = match body.strip_prefix('-') {
            Some(r) => (true, r.to_string()),
            None => (false, body.clone()),
        };
        let end = rest.find(|c: char| !c.is_ascii_digit()).unwrap_or(rest.len());
        body = format!("{}{}{}", if neg { "-" } else { "" }, group(&rest[..end], g), &rest[end..]);
    }
    Ok(align_num(&body, s))
}

/// format(value, spec)
pub fn format_value(v: &Value, spec: &str) -> PyResult<String> {
    match v {
        Value::Str(st) => {
            if spec.is_empty() {
                return Ok(st.to_string());
            }
            let s = parse_spec(spec)?;
            if s.sign.is_some() {
                return Err(PyErr::value_error("Sign not allowed in string format specifier"));
            }
            if !matches!(s.ty, None | Some('s')) {
                return Err(PyErr::value_error(format!(
                    "Unknown format code '{}' for object of type 'str'",
                    s.ty.unwrap()
                )));
            }
            let mut t: String = st.to_string();
            if let Some(p) = s.prec {
                t = t.chars().take(p).collect();
            }
            Ok(align("", &t, &s, '<'))
        }
        Value::Int(_) | Value::Bool(_) => {
            if spec.is_empty() {
                return to_str(v);
            }
            let s = parse_spec(spec)?;
            let i = as_int(v).unwrap();
            match s.ty {
                Some('e') | Some('E') | Some('f') | Some('F') | Some('g') | Some('G') | Some('%') => {
                    return format_float(i as f64, &s);
                }
                _ => {}
            }
            if s.prec.is_some() {
                return Err(PyErr::value_error("Precision not allowed in integer format specifier"));
            }
            let mut body = match s.ty {
                None | Some('d') | Some('n') => i.to_string(),
                Some('x') => radix_text(i, 16, false),
                Some('X') => radix_text(i, 16, true),
                Some('o') => radix_text(i, 8, false),
                Some('b') => radix_text(i, 2, false),
                Some('c') => match u32::try_from(i).ok().and_then(char::from_u32) {
                    Some(c) => c.to_string(),
                    None => return Err(PyErr::overflow("%c arg not in range(0x110000)")),
                },
                Some(c) => {
                    return Err(PyErr::value_error(format!("Unknown format code '{c}' for object of type 'int'")));
                }
            };
            if let Some(g) = s.grouping {
                let (neg, rest) = match body.strip_prefix('-') {
                    Some(r) => (true, r.to_string()),
                    None => (false, body.clone()),
                };
                body = format!("{}{}", if neg { "-" } else { "" }, group(&rest, g));
            }
            if s.alt {
                let p = match s.ty {
                    Some('x') => "0x",
                    Some('X') => "0X",
                    Some('o') => "0o",
                    Some('b') => "0b",
                    _ => "",
                };
                body = match body.strip_prefix('-') {
                    Some(r) => format!("-{p}{r}"),
                    None => format!("{p}{body}"),
                };
            }
            Ok(align_num(&body, &s))
        }
        Value::Float(x) => {
            if spec.is_empty() {
                return Ok(crate::value::float_repr(*x));
            }
            format_float(*x, &parse_spec(spec)?)
        }
        _ => {
            if spec.is_empty() {
                return to_str(v);
            }
            Err(PyErr::type_error(format!("unsupported format string passed to {}.__format__", v.type_name())))
        }
    }
}

/// str.format(*args, **kwargs)
pub fn str_format(fmt: &str, args: &[Value], kwargs: &[(String, Value)]) -> PyResult<String> {
    let c: Vec<char> = fmt.chars().collect();
    let mut out = String::with_capacity(fmt.len() + 16);
    let mut i = 0;
    let mut auto: Option<usize> = None;
    let mut manual = false;
    while i < c.len() {
        let ch = c[i];
        if ch == '}' {
            if c.get(i + 1) == Some(&'}') {
                out.push('}');
                i += 2;
                continue;
            }
            return Err(PyErr::value_error("Single '}' encountered in format string"));
        }
        if ch != '{' {
            out.push(ch);
            i += 1;
            continue;
        }
        if c.get(i + 1) == Some(&'{') {
            out.push('{');
            i += 2;
            continue;
        }
        // a replacement field up to the matching '}'
        let start = i + 1;
        let mut depth = 1;
        let mut j = start;
        while j < c.len() {
            match c[j] {
                '{' => depth += 1,
                '}' => {
                    depth -= 1;
                    if depth == 0 {
                        break;
                    }
                }
                _ => {}
            }
            j += 1;
        }
        if j >= c.len() {
            if depth > 0 && c[start..].iter().all(|&x| x != '}') {
                return Err(PyErr::value_error("expected '}' before end of string"));
            }
            return Err(PyErr::value_error("expected '}' before end of string"));
        }
        let field: String = c[start..j].iter().collect();
        i = j + 1;
        // field_name[!conv][:spec]
        let (name_conv, spec) = match field.find(':') {
            Some(k) => (field[..k].to_string(), field[k + 1..].to_string()),
            None => (field.clone(), String::new()),
        };
        if spec.contains('{') {
            return Err(PyErr::unsupported("nested replacement fields in a format spec"));
        }
        let (name, conv) = match name_conv.find('!') {
            Some(k) => {
                let cv = &name_conv[k + 1..];
                if cv.chars().count() != 1 {
                    return Err(PyErr::value_error("expected ':' after conversion specifier"));
                }
                (name_conv[..k].to_string(), cv.chars().next())
            }
            None => (name_conv.clone(), None),
        };
        // the first part: an index or a keyword; then .attr / [key]
        let first_end = name.find(['.', '[']).unwrap_or(name.len());
        let first = &name[..first_end];
        let mut val = if first.is_empty() {
            if manual {
                return Err(PyErr::value_error(
                    "cannot switch from manual field specification to automatic field numbering",
                ));
            }
            let k = auto.map_or(0, |a| a + 1);
            auto = Some(k);
            args.get(k).cloned().ok_or_else(|| {
                PyErr::new("IndexError", format!("Replacement index {k} out of range for positional args tuple"))
            })?
        } else if let Ok(k) = first.parse::<usize>() {
            if auto.is_some() {
                return Err(PyErr::value_error(
                    "cannot switch from automatic field numbering to manual field specification",
                ));
            }
            manual = true;
            args.get(k).cloned().ok_or_else(|| {
                PyErr::new("IndexError", format!("Replacement index {k} out of range for positional args tuple"))
            })?
        } else {
            kwargs
                .iter()
                .find(|(k, _)| k == first)
                .map(|(_, v)| v.clone())
                .ok_or_else(|| PyErr::new("KeyError", kiln_py::repr_str(first)))?
        };
        let mut rest = &name[first_end..];
        while !rest.is_empty() {
            if let Some(r) = rest.strip_prefix('.') {
                let e = r.find(['.', '[']).unwrap_or(r.len());
                val = crate::methods::py_getattr(&val, &r[..e])?;
                rest = &r[e..];
            } else if let Some(r) = rest.strip_prefix('[') {
                let Some(e) = r.find(']') else {
                    return Err(PyErr::value_error("Missing ']' in format string"));
                };
                let key = &r[..e];
                let k = match key.parse::<i64>() {
                    Ok(n) => Value::Int(n),
                    Err(_) => Value::str(key),
                };
                val = crate::ops::getitem(&val, &k)?;
                rest = &r[e + 1..];
            } else {
                return Err(PyErr::value_error("Only '.' or '[' may follow ']' in format field specifier"));
            }
        }
        let val = match conv {
            None => val,
            Some('s') => Value::string(to_str(&val)?),
            Some('r') => Value::string(repr(&val)?),
            Some('a') => Value::string(ascii_of(&repr(&val)?)),
            Some(x) => return Err(PyErr::value_error(format!("Unknown conversion specifier {x}"))),
        };
        out.push_str(&format_value(&val, &spec)?);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pf(fmt: &str, a: Value) -> String {
        match percent_format(fmt, &a) {
            Ok(s) => s,
            Err(e) => e.text(),
        }
    }

    #[test]
    fn percent() {
        assert_eq!(pf("%.2f", Value::Float(2.675)), "2.67");
        assert_eq!(pf("%05.1f", Value::Float(-2.345)), "-02.3");
        assert_eq!(pf("%+06.1f", Value::Float(2.3)), "+002.3");
        assert_eq!(pf("%d", Value::Float(1e20)), "100000000000000000000");
        assert_eq!(pf("%x", Value::Int(-255)), "-ff");
        assert_eq!(pf("%#x", Value::Int(255)), "0xff");
        assert_eq!(pf("%5.1f|", Value::Float(f64::NAN)), "  nan|");
        assert_eq!(pf("%e", Value::Int(0)), "0.000000e+00");
        assert_eq!(pf("%g", Value::Float(1e-5)), "1e-05");
        assert_eq!(pf("%10.4g|", Value::Float(3.14159)), "     3.142|");
        assert_eq!(pf("%#g", Value::Int(1)), "1.00000");
        assert_eq!(pf("%s %s", Value::tuple(vec![Value::str("a")])), "TypeError: not enough arguments for format string");
        assert_eq!(pf("%s", Value::tuple(vec![Value::Int(1), Value::Int(2)])), "TypeError: not all arguments converted during string formatting");
        assert_eq!(pf("%q", Value::Int(1)), "ValueError: unsupported format character 'q' (0x71) at index 1");
        assert_eq!(pf("%.2f", Value::str("a")), "TypeError: must be real number, not str");
    }

    #[test]
    fn format_specs() {
        assert_eq!(format_value(&Value::Float(0.456), "^10.0%").unwrap(), "   46%    ");
        assert_eq!(format_value(&Value::Int(1), ">4.0%").unwrap(), "100%");
        assert_eq!(format_value(&Value::Float(1.0), ".3").unwrap(), "1.0");
        assert_eq!(format_value(&Value::Bool(true), "5").unwrap(), "    1");
        assert_eq!(format_value(&Value::Float(-1.5), "=+8.2f").unwrap(), "-   1.50");
        assert_eq!(format_value(&Value::Float(-1.5), "08.2f").unwrap(), "-0001.50");
        assert_eq!(format_value(&Value::Int(1234567), ",").unwrap(), "1,234,567");
        assert_eq!(str_format("{} {}", &[Value::Float(1.0), Value::Int(2)], &[]).unwrap(), "1.0 2");
    }
}
