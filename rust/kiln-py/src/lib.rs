//! The Python value text the Rust klippy port shares, one copy for every
//! crate (kiln-proto, kiln-motion, kiln-config, kiln-host), so a float or
//! a string prints and parses as CPython 3.14 does it:
//!
//! - `repr(float)` (also `str()`, `%s`, json): CPython's shortest digits
//!   (dtoa mode 0: on an exact decimal tie the even digit), from zmij;
//!   Rust's `{}`/`{:?}`/`{:e}` break those ties the other way.
//! - `"%.Nf" % x`, `float(s)`, `int(s)` (underscores, the whitespace
//!   they skip: not U+001C..U+001F, which `str.strip()` takes).
//! - `str.isspace()`/`strip()`/`rstrip()`/`split()`: Python's whitespace
//!   has U+001C..U+001F, Rust's doesn't.
//! - `str.isprintable()` (CPython's own table, `unprintable.rs`) and
//!   `repr()` of str and bytes.
//! - `text`: `bytes.decode("ascii", "replace")`, `bytes.strip()`,
//!   `str.strip(chars)`, `re`'s `$`, `\d` and `\s` (stage 7).

pub mod text;
mod unprintable;

pub use text::{bytes_strip, decode_ascii_replace};

/// Python `str.isspace()` for one char: Unicode White_Space plus
/// \x1c-\x1f (Rust's `char::is_whitespace` lacks those four).
pub fn is_space(c: char) -> bool {
    c.is_whitespace() || ('\x1c'..='\x1f').contains(&c)
}

/// The whitespace float() and int() take around a number: ASCII's six
/// (` \t\n\v\f\r`) and every non-ASCII `str.isspace()` char. Not
/// \x1c-\x1f: CPython's _PyUnicode_TransformDecimalAndSpaceToASCII
/// keeps ASCII as it is and the parsers skip Py_ISSPACE only, so
/// float("\x1c1") is a ValueError although "\x1c1".strip() is "1".
fn is_num_space(c: char) -> bool {
    if c.is_ascii() { matches!(c, ' ' | '\t' | '\n' | '\x0b' | '\x0c' | '\r') } else { is_space(c) }
}

/// The text float()/int() parse: `s` without is_num_space around it
fn num_strip(s: &str) -> &str {
    s.trim_matches(is_num_space)
}

/// Python `str.strip()`
pub fn strip(s: &str) -> &str {
    s.trim_matches(is_space)
}

/// Python `str.rstrip()`
pub fn rstrip(s: &str) -> &str {
    s.trim_end_matches(is_space)
}

/// os.strerror(n): the C library's text
pub fn strerror(n: i32) -> String {
    let t = std::io::Error::from_raw_os_error(n).to_string();
    match t.rfind(" (os error ") {
        Some(i) => t[..i].to_string(),
        None => t,
    }
}

/// str() of an OSError a call on `path` raised ("[Errno 2] No such file
/// or directory: 'x'"); an error without an errno as its own text
pub fn os_error(e: &std::io::Error, path: &str) -> String {
    match e.raw_os_error() {
        Some(n) => format!("[Errno {n}] {}: {}", strerror(n), repr_str(path)),
        None => e.to_string(),
    }
}

/// str() of an OSError with two file names (os.rename, os.replace,
/// os.symlink): "[Errno 18] Invalid cross-device link: 'a' -> 'b'"
pub fn os_error2(e: &std::io::Error, src: &str, dst: &str) -> String {
    match e.raw_os_error() {
        Some(n) => format!("[Errno {n}] {}: {} -> {}", strerror(n), repr_str(src), repr_str(dst)),
        None => e.to_string(),
    }
}

/// str() of an OSError without a file name ("[Errno 28] No space left on
/// device")
pub fn os_error0(e: &std::io::Error) -> String {
    match e.raw_os_error() {
        Some(n) => format!("[Errno {n}] {}", strerror(n)),
        None => e.to_string(),
    }
}

/// Python `str.split()` (no argument)
pub fn split(s: &str) -> Vec<&str> {
    s.split(is_space).filter(|w| !w.is_empty()).collect()
}

/// Remove underscores the way Python's float()/int() allow them: only
/// between two digits. None if an underscore is misplaced.
fn strip_underscores(s: &str) -> Option<String> {
    if !s.contains('_') {
        return Some(s.to_string());
    }
    let b: Vec<char> = s.chars().collect();
    let mut out = String::with_capacity(b.len());
    for (i, &c) in b.iter().enumerate() {
        if c == '_' {
            let prev_ok = i > 0 && b[i - 1].is_ascii_digit();
            let next_ok = i + 1 < b.len() && b[i + 1].is_ascii_digit();
            if !prev_ok || !next_ok {
                return None;
            }
        } else {
            out.push(c);
        }
    }
    Some(out)
}

/// Python `float(s)` for a str. Err(()) is Python's ValueError.
pub fn parse_float(s: &str) -> Result<f64, ()> {
    let t = num_strip(s);
    if t.is_empty() {
        return Err(());
    }
    let t = strip_underscores(t).ok_or(())?;
    // Python accepts: [sign] (digits[.digits][e[sign]digits] | inf |
    // infinity | nan), case-insensitive. Rust's parser accepts the same set
    // (and nothing more for ASCII input) apart from "+nan"/"-nan", which
    // Python also accepts.
    let lower = t.to_ascii_lowercase();
    let body = lower.trim_start_matches(['+', '-']);
    if lower.len() - body.len() > 1 {
        return Err(());
    }
    match body {
        "nan" => {
            return Ok(if lower.starts_with('-') { -f64::NAN } else { f64::NAN });
        }
        "inf" | "infinity" => {
            return Ok(if lower.starts_with('-') { f64::NEG_INFINITY } else { f64::INFINITY });
        }
        _ => {}
    }
    if !body.chars().all(|c| c.is_ascii_digit() || matches!(c, '.' | 'e' | '+' | '-')) {
        return Err(());
    }
    t.parse::<f64>().map_err(|_| ())
}

/// Python `int(s)` for a str (base 10). Values beyond i128 saturate (only
/// their truth value and sign matter to the callers here; see
/// `int_to_i64`).
pub fn parse_int(s: &str) -> Result<i128, ()> {
    let t = num_strip(s);
    let t = strip_underscores(t).ok_or(())?;
    let (neg, digits) = match t.as_bytes().first() {
        Some(b'+') => (false, &t[1..]),
        Some(b'-') => (true, &t[1..]),
        _ => (false, &t[..]),
    };
    if digits.is_empty() || !digits.bytes().all(|c| c.is_ascii_digit()) {
        return Err(());
    }
    let v = match digits.parse::<i128>() {
        Ok(v) => v,
        Err(_) => i128::MAX,
    };
    Ok(if neg { -v } else { v })
}

/// CPython's int max_str_digits default (sys.int_info.default_max_str_digits)
pub const INT_MAX_STR_DIGITS: usize = 4300;

/// `str(int(s))` for a str, base 10, exactly (no saturation): the
/// whitespace int() skips around it (is_num_space), a sign, any Unicode
/// decimal digits (category Nd, as CPython's
/// _PyUnicode_TransformDecimalAndSpaceToASCII), single
/// underscores between digits; more than 4300 digits is CPython's
/// ValueError (the max_str_digits limit). Err(()) is the ValueError.
pub fn int_str(s: &str) -> Result<String, ()> {
    let t = num_strip(s);
    let (neg, body) = match t.chars().next() {
        Some('+') => (false, &t[1..]),
        Some('-') => (true, &t[1..]),
        _ => (false, t),
    };
    let mut digits = String::new();
    let mut prev_digit = false;
    for c in body.chars() {
        if c == '_' {
            if !prev_digit {
                return Err(());
            }
            prev_digit = false;
            continue;
        }
        let v = text::re_digit_value(c).filter(|_| text::is_re_digit(c)).ok_or(())?;
        digits.push(char::from(b'0' + v as u8));
        prev_digit = true;
    }
    if !prev_digit || digits.len() > INT_MAX_STR_DIGITS {
        return Err(());
    }
    let d = digits.trim_start_matches('0');
    Ok(match (d.is_empty(), neg) {
        (true, _) => "0".to_string(),
        (false, true) => format!("-{d}"),
        (false, false) => d.to_string(),
    })
}

/// Python `int(s, base)` for a str, base 0 (the prefix decides: 0x, 0o,
/// 0b, else decimal without leading zeros) or 2..=36 (its own prefix
/// allowed). ASCII digits only (kiln-py's int() refuses other Unicode
/// digits, as `parse_int`); values beyond i128 saturate.
pub fn parse_int_base(s: &str, base: u32) -> Result<i128, ()> {
    if base == 1 || base > 36 {
        return Err(());
    }
    let t = num_strip(s);
    let (neg, t) = match t.as_bytes().first() {
        Some(b'+') => (false, &t[1..]),
        Some(b'-') => (true, &t[1..]),
        _ => (false, t),
    };
    let lower = t.to_ascii_lowercase();
    let prefix = |p: &str, b: u32| (base == 0 || base == b) && lower.starts_with(p);
    let (radix, digits, prefixed) = if prefix("0x", 16) {
        (16, &lower[2..], true)
    } else if prefix("0o", 8) {
        (8, &lower[2..], true)
    } else if prefix("0b", 2) {
        (2, &lower[2..], true)
    } else {
        (if base == 0 { 10 } else { base }, &lower[..], false)
    };
    // underscores: single, between digits (or right after a prefix)
    let d = if prefixed { digits.strip_prefix('_').unwrap_or(digits) } else { digits };
    if d.is_empty() || d.starts_with('_') || d.ends_with('_') || d.contains("__") {
        return Err(());
    }
    if !d.chars().all(|c| c == '_' || c.is_digit(radix)) {
        return Err(());
    }
    let mut digs = d.chars().filter(|&c| c != '_').map(|c| c.to_digit(radix).unwrap());
    if base == 0 && radix == 10 && d.starts_with('0') && digs.clone().any(|v| v != 0) {
        return Err(());
    }
    let v = digs.try_fold(0i128, |a, x| a.checked_mul(radix as i128).and_then(|a| a.checked_add(x as i128))).unwrap_or(i128::MAX);
    Ok(if neg { -v } else { v })
}

/// A Python int as i64: values outside i64 saturate (a value that large
/// compares the same against any limit a module passes; `as i64` would
/// wrap a saturated i128 to -1).
pub fn int_to_i64(i: i128) -> i64 {
    i.clamp(i64::MIN as i128, i64::MAX as i128) as i64
}

/// The shortest round-trip digits of |x| (CPython's dtoa mode 0: on an
/// exact decimal tie the even digit) and the decimal exponent of the first
/// digit. From zmij: Rust's own `{:e}` breaks ties differently.
fn shortest(x: f64) -> (String, i32) {
    let mut b = zmij::Buffer::new();
    let s = b.format_finite(x.abs());
    let (mant, exp) = match s.split_once(['e', 'E']) {
        Some((m, e)) => (m, e.parse::<i32>().unwrap()),
        None => (s, 0),
    };
    let (ip, fp) = mant.split_once('.').unwrap_or((mant, ""));
    let all = format!("{ip}{fp}");
    let lead = all.len() - all.trim_start_matches('0').len();
    let digits = all.trim_start_matches('0').trim_end_matches('0').to_string();
    (digits, ip.len() as i32 - 1 - lead as i32 + exp)
}

/// Python `repr(float)` (also `str(float)`, `%s`, json): shortest
/// round-trip digits, fixed notation for 1e-4 <= |x| < 1e16, else
/// `d.ddde+XX`.
pub fn repr(x: f64) -> String {
    if x.is_nan() {
        return "nan".into();
    }
    if x.is_infinite() {
        return if x > 0.0 { "inf".into() } else { "-inf".into() };
    }
    if x == 0.0 {
        return if x.is_sign_negative() { "-0.0".into() } else { "0.0".into() };
    }
    let (d, e) = shortest(x);
    let n = d.len() as i32;
    let mut out = String::from(if x < 0.0 { "-" } else { "" });
    if (-4..16).contains(&e) {
        if e < 0 {
            out.push_str("0.");
            out.extend(std::iter::repeat_n('0', (-e - 1) as usize));
            out.push_str(&d);
        } else if n <= e + 1 {
            out.push_str(&d);
            out.extend(std::iter::repeat_n('0', (e + 1 - n) as usize));
            out.push_str(".0");
        } else {
            out.push_str(&d[..(e + 1) as usize]);
            out.push('.');
            out.push_str(&d[(e + 1) as usize..]);
        }
    } else {
        out.push_str(&d[..1]);
        if n > 1 {
            out.push('.');
            out.push_str(&d[1..]);
        }
        out.push_str(&format!("e{}{:02}", if e < 0 { '-' } else { '+' }, e.abs()));
    }
    out
}

/// Python `"%.Nf" % x`: exact decimal value rounded half-even, as Rust's
/// `{:.N}`; only the inf/nan spellings differ.
pub fn fmt_f(x: f64, prec: usize) -> String {
    if x.is_nan() {
        return "nan".into();
    }
    if x.is_infinite() {
        return if x > 0.0 { "inf".into() } else { "-inf".into() };
    }
    format!("{:.*}", prec, x)
}

/// Python `round(x, ndigits)` for a float and 0 <= ndigits <= 22
/// (float.__round__'s double_round: the correctly rounded decimal of x,
/// half-even on the exact value, read back; nan and inf unchanged).
pub fn round_ndigits(x: f64, ndigits: usize) -> f64 {
    assert!(ndigits <= 22, "round_ndigits: ndigits beyond 22");
    if !x.is_finite() || x == 0.0 {
        return x;
    }
    if let Some(r) = round_ndigits_exact(x, ndigits) {
        return r;
    }
    fmt_f(x, ndigits).parse::<f64>().expect("round_ndigits: own digits")
}

/// 10**0 .. 10**15
const POW10: [u64; 16] = [
    1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000, 10000000000, 100000000000,
    1000000000000, 10000000000000, 100000000000000, 1000000000000000,
];

/// round_ndigits without the decimal string, where it gives the same
/// bits: N, the exact x * 10**nd rounded half-even (x = m * 2**e, integer
/// maths in u128), then N / 10**nd, one IEEE division of two exact
/// doubles, is the correctly rounded value of the decimal N * 10**-nd
/// as strtod reads it. None (the string path) for nd > 15 or N >= 2**53.
fn round_ndigits_exact(x: f64, nd: usize) -> Option<f64> {
    let p = *POW10.get(nd)?;
    let bits = x.to_bits();
    let neg = bits >> 63 != 0;
    let exp = ((bits >> 52) & 0x7ff) as i32;
    let frac = bits & ((1u64 << 52) - 1);
    let (m, e) = if exp == 0 { (frac, -1074) } else { (frac | (1u64 << 52), exp - 1075) };
    // m * p < 2**53 * 2**50
    let num = m as u128 * p as u128;
    let n: u128 = if e >= 0 {
        if e > 20 {
            return None;
        }
        num << e
    } else {
        let shift = (-e) as u32;
        if shift > 104 {
            // num < 2**103 < half an ulp of the shift: 0
            0
        } else {
            let q = num >> shift;
            let r = num & ((1u128 << shift) - 1);
            let half = 1u128 << (shift - 1);
            if r > half || (r == half && q & 1 == 1) { q + 1 } else { q }
        }
    };
    if n >= 1u128 << 53 {
        return None;
    }
    let v = n as f64 / p as f64;
    Some(if neg { -v } else { v })
}

/// Python `"%d" % x` for a float: int(x), truncated toward zero. Err:
/// the ValueError / OverflowError text for nan and inf.
pub fn fmt_d_float(x: f64) -> Result<String, &'static str> {
    if x.is_nan() {
        return Err("ValueError: cannot convert float NaN to integer");
    }
    if x.is_infinite() {
        return Err("OverflowError: cannot convert float infinity to integer");
    }
    let t = x.trunc();
    if t == 0.0 {
        return Ok("0".into());
    }
    // an integral f64: its exact decimal digits
    Ok(format!("{t:.0}"))
}

/// Python `"%.Ne" % x`: the exact value rounded half-even to N digits
/// after the point (Rust's `{:.Ne}`), the exponent with a sign and at
/// least two digits; inf and nan as Python spells them.
pub fn fmt_e(x: f64, prec: usize) -> String {
    if x.is_nan() {
        return "nan".into();
    }
    if x.is_infinite() {
        return if x > 0.0 { "inf".into() } else { "-inf".into() };
    }
    let s = format!("{:.*e}", prec, x);
    let (mant, exp) = s.split_once('e').expect("{:e} has an exponent");
    let (sign, digits) = match exp.strip_prefix('-') {
        Some(d) => ('-', d),
        None => ('+', exp),
    };
    format!("{mant}e{sign}{digits:0>2}")
}

/// IEEE-754 bits as 16 hex digits (the oracle's record format).
pub fn hex(x: f64) -> String {
    format!("{:016x}", x.to_bits())
}

/// Python `str.isprintable()` for one char: not one of the categories Cc,
/// Cf, Cs, Co, Cn, Zl, Zp, Zs (the space excepted), from CPython's own
/// table (unprintable.rs, Unicode 16.0 as in Python 3.14).
pub fn isprintable(c: char) -> bool {
    let u = c as u32;
    if u < 0x7f {
        return u >= 0x20;
    }
    unprintable::UNPRINTABLE
        .binary_search_by(|&(a, b)| {
            if b < u {
                std::cmp::Ordering::Less
            } else if a > u {
                std::cmp::Ordering::Greater
            } else {
                std::cmp::Ordering::Equal
            }
        })
        .is_err()
}

/// Python `repr(str)` (unicode_repr: the quote, \\ \t \n \r, \xhh for
/// controls, non-printable characters as \xhh, \uhhhh or \Uhhhhhhhh).
pub fn repr_str(s: &str) -> String {
    let quote = if s.contains('\'') && !s.contains('"') { '"' } else { '\'' };
    let mut out = String::with_capacity(s.len() + 2);
    out.push(quote);
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            '\t' => out.push_str("\\t"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            c if c == quote => {
                out.push('\\');
                out.push(c);
            }
            c if isprintable(c) => out.push(c),
            c => {
                let u = c as u32;
                if u <= 0xff {
                    out.push_str(&format!("\\x{u:02x}"));
                } else if u <= 0xffff {
                    out.push_str(&format!("\\u{u:04x}"));
                } else {
                    out.push_str(&format!("\\U{u:08x}"));
                }
            }
        }
    }
    out.push(quote);
    out
}

/// Python `repr(bytes)`.
pub fn repr_bytes(b: &[u8]) -> String {
    let quote = if b.contains(&b'\'') && !b.contains(&b'"') { b'"' } else { b'\'' };
    let mut s = String::with_capacity(b.len() + 3);
    s.push('b');
    s.push(quote as char);
    for &c in b {
        match c {
            b'\\' => s.push_str("\\\\"),
            b'\t' => s.push_str("\\t"),
            b'\n' => s.push_str("\\n"),
            b'\r' => s.push_str("\\r"),
            _ if c == quote => {
                s.push('\\');
                s.push(c as char);
            }
            0x20..=0x7e => s.push(c as char),
            _ => s.push_str(&format!("\\x{c:02x}")),
        }
    }
    s.push(quote as char);
    s
}

// ---- sorting ----
//
// Every slice::sort_by instantiation is its own copy of driftsort (5-12 KB
// on MIPS each, over 200 KB for kiln-host's sorts). These helpers sort an
// index list through one instantiation (a dyn comparator), then move the
// elements: a stable sort's result is unique for a consistent order, so it
// is the same as slice::sort_by's, and Python's list.sort is stable too.
// Cold paths only (config load, commands, status); motion and the serial
// code keep their own sorts.

/// list.sort(key=...) / sorted(): stable, by `cmp`
pub fn sort_by<T>(v: &mut [T], mut cmp: impl FnMut(&T, &T) -> std::cmp::Ordering) {
    if v.len() < 2 {
        return;
    }
    let mut idx: Vec<usize> = (0..v.len()).collect();
    {
        let s: &[T] = v;
        sort_indices(&mut idx, &mut |a, b| cmp(&s[a], &s[b]));
    }
    permute(v, &idx);
}

/// sort_by with a key (computed per comparison, as slice::sort_by_key)
pub fn sort_by_key<T, K: Ord>(v: &mut [T], mut key: impl FnMut(&T) -> K) {
    sort_by(v, |a, b| key(a).cmp(&key(b)))
}

/// list.sort() of an Ord type
pub fn sort<T: Ord>(v: &mut [T]) {
    sort_by(v, |a, b| a.cmp(b))
}

/// the one driftsort instantiation: indices by a dyn comparator
#[inline(never)]
fn sort_indices(idx: &mut [usize], cmp: &mut dyn FnMut(usize, usize) -> std::cmp::Ordering) {
    idx.sort_by(|a, b| cmp(*a, *b));
}

/// v[i] = old v[idx[i]] in place (idx a permutation)
fn permute<T>(v: &mut [T], idx: &[usize]) {
    for i in 0..v.len() {
        // the element for position i started at idx[i]; earlier swaps moved
        // what sat below i to the position that took it
        let mut j = idx[i];
        while j < i {
            j = idx[j];
        }
        v.swap(i, j);
    }
}

/// sorted() of floats (list.sort: stable, `<` on floats; no NaN)
pub fn sort_floats(v: &mut [f64]) {
    sort_by(v, |a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
}

/// sorted() of (float, float) tuples: by the first, then the second
pub fn sort_float_pairs(v: &mut [(f64, f64)]) {
    sort_by(v, |a, b| {
        a.0.partial_cmp(&b.0)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then(a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
    });
}

#[cfg(test)]
mod sort_tests {
    use super::*;

    // the same order as slice::sort_by (stable) on random keys with ties
    #[test]
    fn same_as_std_stable_sort() {
        let mut seed: u64 = 12345;
        let mut next = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 33) as u32
        };
        for n in [0usize, 1, 2, 3, 7, 20, 21, 33, 100, 257, 1000] {
            for _ in 0..20 {
                let v: Vec<(u32, usize)> = (0..n).map(|i| (next() % 13, i)).collect();
                let mut a = v.clone();
                a.sort_by(|x, y| x.0.cmp(&y.0));
                let mut b = v.clone();
                sort_by(&mut b, |x, y| x.0.cmp(&y.0));
                assert_eq!(a, b);
                let mut c = v.clone();
                sort_by_key(&mut c, |x| std::cmp::Reverse(x.0));
                let mut d = v;
                d.sort_by_key(|x| std::cmp::Reverse(x.0));
                assert_eq!(c, d);
            }
        }
        let mut s = vec!["b".to_string(), "a".into(), "c".into(), "a".into()];
        sort(&mut s);
        assert_eq!(s, ["a", "a", "b", "c"]);
        let mut f = vec![3.0, -0.0, 1.5, 0.0, -2.0];
        sort_floats(&mut f);
        assert_eq!(f.iter().map(|x| x.to_bits()).collect::<Vec<_>>(), [-2.0f64, -0.0, 0.0, 1.5, 3.0].iter().map(|x| x.to_bits()).collect::<Vec<_>>());
    }
}

#[cfg(test)]
mod fmt_e_tests {
    use super::fmt_e;

    // '%.3e' % v printed by CPython 3.14
    #[test]
    fn percent_e() {
        let cases: [(f64, &str); 13] = [
            (1.2345e-05, "1.234e-05"),
            (0.0, "0.000e+00"),
            (-0.0, "-0.000e+00"),
            (1e300, "1.000e+300"),
            (12345.678, "1.235e+04"),
            (2.5e-310, "2.500e-310"),
            (0.0099995, "9.999e-03"),
            (1.0005, "1.000e+00"),
            (0.00012345, "1.234e-04"),
            (-7.65e+22, "-7.650e+22"),
            (f64::INFINITY, "inf"),
            (f64::NAN, "nan"),
            (1.2355e-07, "1.235e-07"),
        ];
        for (v, want) in cases {
            assert_eq!(fmt_e(v, 3), want, "{v:e}");
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn int_str_as_python() {
        use super::int_str;
        // CPython 3.14: str(int(x))
        assert_eq!(int_str("12"), Ok("12".into()));
        assert_eq!(int_str(" +0_012 "), Ok("12".into()));
        assert_eq!(int_str("-0"), Ok("0".into()));
        assert_eq!(int_str("-5"), Ok("-5".into()));
        assert_eq!(int_str("\u{0663}\u{0661}"), Ok("31".into()));
        assert_eq!(int_str("\u{2003}7\u{3000}"), Ok("7".into()));
        assert_eq!(int_str("123456789012345678901234567890123456789012"), Ok("123456789012345678901234567890123456789012".into()));
        for bad in ["", " ", "+", "-", "_1", "1_", "1__2", "1.5", "1e3", "0x10", "- 5", "1 2", "\u{00b2}", "\u{2167}"] {
            assert_eq!(int_str(bad), Err(()), "{bad:?}");
        }
        assert!(int_str(&"9".repeat(4300)).is_ok());
        assert_eq!(int_str(&"9".repeat(4301)), Err(()));
        assert_eq!(int_str(&format!("0{}", "9".repeat(4300))), Err(()));
    }

    // CPython 3.14's int(s, 0) (ValueError as Err); '\u{96f}' (a
    // Devanagari 9) is 9 in CPython, refused here as everywhere
    #[test]
    fn int_base0() {
        let ok = [("0x0f", 15), ("0X0F", 15), ("15", 15), (" 15 ", 15), ("00", 0), ("0_0", 0), ("0x_f", 15), ("0o17", 15),
                  ("0b101", 5), ("-0x10", -16), ("+5", 5), ("1_000", 1000), ("127", 127), ("-1", -1), ("0xff_ff", 65535),
                  ("0x1f\n", 31)];
        for (s, v) in ok {
            assert_eq!(parse_int_base(s, 0), Ok(v), "{s:?}");
        }
        for s in ["017", "0x__f", "0x", "0x+5", "--5", "1__0", "_1", "1_", "0b2", "1e3", "", " ", "\u{96f}"] {
            assert_eq!(parse_int_base(s, 0), Err(()), "{s:?}");
        }
        assert_eq!(parse_int_base("ff", 16), Ok(255));
        assert_eq!(parse_int_base("0xff", 16), Ok(255));
        assert_eq!(parse_int_base("0b1", 16), Ok(177));
        assert_eq!(parse_int_base("017", 10), Ok(17));
        assert_eq!(parse_int_base("9".repeat(60).as_str(), 0), Ok(i128::MAX));
    }

    use super::*;

    // round_ndigits' integer path against its decimal-string path (the
    // same bits for every value): exact ties (0.0078125 = 7812.5e-6),
    // subnormals, values next to 2**53 / 10**nd, a spread of random bits
    #[test]
    fn round_ndigits_exact_path() {
        let slow = |x: f64, nd: usize| fmt_f(x, nd).parse::<f64>().unwrap();
        let mut vals = vec![0.0078125, -0.0078125, 2.5, 3.5, 0.125, 1e-300, 5e-324, -2.2e-308, 4.785645199999999, 1000.0000005,
                            9007199254.740991, 9007199254.740993, 123456789012.5, 1e15, 0.5e-6, 1.5e-6, 2.5e-6];
        let mut z: u64 = 0x2545f4914f6cdd1d;
        for _ in 0..200000 {
            z ^= z << 13;
            z ^= z >> 7;
            z ^= z << 17;
            let v = f64::from_bits(z);
            if v.is_finite() {
                vals.push(v);
            }
            // sample values like the accelerometer's (raw count * scale)
            vals.push(((z >> 48) as i16) as f64 * 4.785645199999999);
            vals.push(10. + (z >> 40) as f64 / 3e6);
        }
        for &v in &vals {
            for nd in 0..=15 {
                if let Some(r) = round_ndigits_exact(v, nd) {
                    assert_eq!(r.to_bits(), slow(v, nd).to_bits(), "round({v:e}, {nd})");
                }
            }
        }
        assert_eq!(round_ndigits(0.0078125, 6), 0.007812);
        assert_eq!(round_ndigits(-1e-9, 6).to_bits(), (-0.0f64).to_bits());
    }

    // the two paths' cost on the accelerometer's values (a bench: cargo
    // test --release -- --ignored --nocapture bench_round_ndigits)
    #[test]
    #[ignore]
    fn bench_round_ndigits() {
        let scale = 9.80665 * 1.952 / 4.;
        let vals: Vec<f64> = (0..200000)
            .map(|k: i64| if k % 4 == 0 { 1000. + k as f64 / 1600.123 } else { ((k * 7919) % 16384 - 8192) as f64 * 4. * scale })
            .collect();
        let t = std::time::Instant::now();
        let a: f64 = vals.iter().map(|&v| fmt_f(v, 6).parse::<f64>().unwrap()).sum();
        let slow = t.elapsed();
        let t = std::time::Instant::now();
        let b: f64 = vals.iter().map(|&v| round_ndigits(v, 6)).sum();
        let fast = t.elapsed();
        assert_eq!(a.to_bits(), b.to_bits());
        let ns = |d: std::time::Duration| d.as_nanos() as f64 / vals.len() as f64;
        println!("round(x, 6): string path {:.0} ns, integer path {:.0} ns per value", ns(slow), ns(fast));
    }

    // round(x, 2) as printed by CPython 3.14 (bits): heaters.py's and
    // temperature_sensor.py's get_status
    #[test]
    fn round_ndigits_cpython_bits() {
        let cases: &[(f64, u64)] = &[
            (0.125, 0x3fbeb851eb851eb8),
            (0.375, 0x3fd851eb851eb852),
            (-0.001, 0x8000000000000000),
            (2.675, 0x40055c28f5c28f5c),
            (24.715, 0x4038b5c28f5c28f6),
            (1e300, 0x7e37e43c8800759c),
            (123456.785, 0x40fe240ca3d70a3d),
            (-0.125, 0xbfbeb851eb851eb8),
            (0.005, 0x3f847ae147ae147b),
            (1.005, 0x3ff0000000000000),
            (99999999.0, 0x4197d783fc000000),
            (24.724999999999998, 0x4038b851eb851eb8),
            (220.0049999, 0x406b800000000000),
        ];
        for &(x, bits) in cases {
            assert_eq!(round_ndigits(x, 2).to_bits(), bits, "round({x}, 2)");
        }
    }

    #[test]
    fn round_and_percent_d() {
        // CPython 3.14: round(x, n), "%d" % x
        let r = |x: f64, n| round_ndigits(x, n).to_bits();
        assert_eq!(r(2.675, 2), 0x4005_5c28_f5c2_8f5c);
        assert_eq!(round_ndigits(0.125, 2), 0.12);
        assert_eq!(round_ndigits(0.375, 2), 0.38);
        assert_eq!(r(-0.001, 2), (-0.0f64).to_bits());
        assert_eq!(round_ndigits(0.07643518518518519, 6), 0.076435);
        assert_eq!(round_ndigits(1e300, 6), 1e300);
        assert_eq!(r(-0.0, 6), (-0.0f64).to_bits());
        assert_eq!(round_ndigits(0.0105, 2), 0.01);
        assert_eq!(r(5e-07, 6), 0);
        assert_eq!(round_ndigits(1.5e-06, 6), 2e-06);
        assert_eq!(round_ndigits(2.5e-06, 6), 3e-06);
        assert!(round_ndigits(f64::NAN, 2).is_nan());
        let d = |x| fmt_d_float(x).unwrap();
        assert_eq!(d(5.0), "5");
        assert_eq!(d(5.9), "5");
        assert_eq!(d(-0.5), "0");
        assert_eq!(d(-5.9), "-5");
        assert_eq!(d(1e20), "100000000000000000000");
        assert_eq!(d(2.0f64.powi(70)), "1180591620717411303424");
        assert!(fmt_d_float(f64::NAN).is_err());
    }

    #[test]
    fn repr_known() {
        let cases = [
            (0.0, "0.0"),
            (-0.0, "-0.0"),
            (1.0, "1.0"),
            (0.1, "0.1"),
            (1e16, "1e+16"),
            (1e15, "1000000000000000.0"),
            (0.0001, "0.0001"),
            (0.00001, "1e-05"),
            (9.999e-05, "9.999e-05"),
            (123.456, "123.456"),
            (-2.5e-7, "-2.5e-07"),
            (1.5e300, "1.5e+300"),
            (9999999999999999.0, "1e+16"),
            (100.0, "100.0"),
            (1.7976931348623157e308, "1.7976931348623157e+308"),
            (5e-324, "5e-324"),
            // exact decimal ties: CPython keeps the even digit
            (-1113178120592002.25, "-1113178120592002.2"),
            (-233891771783429.625, "-233891771783429.62"),
            (111659285584252.125, "111659285584252.12"),
        ];
        for (x, s) in cases {
            assert_eq!(repr(x), s);
        }
        assert_eq!(repr(f64::NAN), "nan");
        assert_eq!(repr(f64::NEG_INFINITY), "-inf");
    }

    // float()/int() skip only ASCII's six and non-ASCII spaces, not
    // \x1c-\x1f (str.strip() does): the table is CPython's
    #[test]
    fn number_space_as_python() {
    // CPython 3.14, per char C: bit 0 float(C+'1'), 1 float('1'+C), 2 int(C+'1'),
    // 3 int('1'+C), 4 int(C+'0x1'+C, 0), 5 float(C+C+'2.5'+C) parse; every
    // ASCII char, every non-ASCII str.isspace() char and four that aren't
    const NUM_SPACE: &[(u32, u8)] = &[
        (0x0, 0), (0x1, 0), (0x2, 0), (0x3, 0), (0x4, 0), (0x5, 0), (0x6, 0), (0x7, 0),
        (0x8, 0), (0x9, 63), (0xa, 63), (0xb, 63), (0xc, 63), (0xd, 63), (0xe, 0), (0xf, 0),
        (0x10, 0), (0x11, 0), (0x12, 0), (0x13, 0), (0x14, 0), (0x15, 0), (0x16, 0), (0x17, 0),
        (0x18, 0), (0x19, 0), (0x1a, 0), (0x1b, 0), (0x1c, 0), (0x1d, 0), (0x1e, 0), (0x1f, 0),
        (0x20, 63), (0x21, 0), (0x22, 0), (0x23, 0), (0x24, 0), (0x25, 0), (0x26, 0), (0x27, 0),
        (0x28, 0), (0x29, 0), (0x2a, 0), (0x2b, 5), (0x2c, 0), (0x2d, 5), (0x2e, 3), (0x2f, 0),
        (0x30, 47), (0x31, 47), (0x32, 47), (0x33, 47), (0x34, 47), (0x35, 47), (0x36, 47), (0x37, 47),
        (0x38, 47), (0x39, 47), (0x3a, 0), (0x3b, 0), (0x3c, 0), (0x3d, 0), (0x3e, 0), (0x3f, 0),
        (0x40, 0), (0x41, 0), (0x42, 0), (0x43, 0), (0x44, 0), (0x45, 0), (0x46, 0), (0x47, 0),
        (0x48, 0), (0x49, 0), (0x4a, 0), (0x4b, 0), (0x4c, 0), (0x4d, 0), (0x4e, 0), (0x4f, 0),
        (0x50, 0), (0x51, 0), (0x52, 0), (0x53, 0), (0x54, 0), (0x55, 0), (0x56, 0), (0x57, 0),
        (0x58, 0), (0x59, 0), (0x5a, 0), (0x5b, 0), (0x5c, 0), (0x5d, 0), (0x5e, 0), (0x5f, 0),
        (0x60, 0), (0x61, 0), (0x62, 0), (0x63, 0), (0x64, 0), (0x65, 0), (0x66, 0), (0x67, 0),
        (0x68, 0), (0x69, 0), (0x6a, 0), (0x6b, 0), (0x6c, 0), (0x6d, 0), (0x6e, 0), (0x6f, 0),
        (0x70, 0), (0x71, 0), (0x72, 0), (0x73, 0), (0x74, 0), (0x75, 0), (0x76, 0), (0x77, 0),
        (0x78, 0), (0x79, 0), (0x7a, 0), (0x7b, 0), (0x7c, 0), (0x7d, 0), (0x7e, 0), (0x7f, 0),
        (0x85, 63), (0xa0, 63), (0x1680, 63), (0x180e, 0), (0x2000, 63), (0x2001, 63), (0x2002, 63), (0x2003, 63),
        (0x2004, 63), (0x2005, 63), (0x2006, 63), (0x2007, 63), (0x2008, 63), (0x2009, 63), (0x200a, 63), (0x200b, 0),
        (0x2028, 63), (0x2029, 63), (0x202f, 63), (0x205f, 63), (0x2060, 0), (0x3000, 63), (0xfeff, 0),
    ];
        for &(cp, want) in NUM_SPACE {
            let c = char::from_u32(cp).unwrap().to_string();
            let got = [
                parse_float(&format!("{c}1")).is_ok(),
                parse_float(&format!("1{c}")).is_ok(),
                parse_int(&format!("{c}1")).is_ok() && int_str(&format!("{c}1")).is_ok(),
                parse_int(&format!("1{c}")).is_ok() && int_str(&format!("1{c}")).is_ok(),
                parse_int_base(&format!("{c}0x1{c}"), 0).is_ok(),
                parse_float(&format!("{c}{c}2.5{c}")).is_ok(),
            ];
            let mask = got.iter().enumerate().fold(0u8, |m, (i, &b)| m | (b as u8) << i);
            assert_eq!(mask, want, "U+{cp:04X}");
        }
        assert_eq!(parse_float("\x1c1"), Err(()));
        assert_eq!(int_str("\x1f7"), Err(()));
        assert_eq!(int_str("\u{3000}7\x0b"), Ok("7".into()));
    }

    #[test]
    fn whitespace() {
        assert_eq!(strip("\x1ca\x1f"), "a");
        assert_eq!(strip("\u{a0}a\t"), "a");
        assert_eq!(rstrip(" a \x1e"), " a");
        assert_eq!(split(" a\x1db "), vec!["a", "b"]);
    }

    #[test]
    fn float_parse() {
        assert_eq!(parse_float("1_0.5"), Ok(10.5));
        assert_eq!(parse_float(" 1e3 "), Ok(1000.0));
        assert_eq!(parse_float("\x0b12\x0c"), Ok(12.0));
        assert_eq!(parse_float(".5"), Ok(0.5));
        assert_eq!(parse_float("5."), Ok(5.0));
        assert_eq!(parse_float("-INF"), Ok(f64::NEG_INFINITY));
        assert!(parse_float("nan").unwrap().is_nan());
        assert_eq!(parse_float("1E400"), Ok(f64::INFINITY));
        for bad in ["", "abc", "1_", "_1", "1__0", "1e", ".", "--1", "0x10", "1,5"] {
            assert_eq!(parse_float(bad), Err(()), "{bad}");
        }
    }

    #[test]
    fn int_parse() {
        assert_eq!(parse_int(" 5 "), Ok(5));
        assert_eq!(parse_int("\u{85}12\u{2028}"), Ok(12));
        assert_eq!(parse_int("-1_0"), Ok(-10));
        assert_eq!(parse_int("1.0"), Err(()));
        assert_eq!(parse_int(""), Err(()));
        let big = parse_int("123456789012345678901234567890").unwrap();
        assert_eq!(int_to_i64(big), i64::MAX);
        let huge = parse_int("9999999999999999999999999999999999999999999").unwrap();
        assert_eq!(huge, i128::MAX);
        assert_eq!(int_to_i64(huge), i64::MAX);
        assert_eq!(int_to_i64(parse_int("-99999999999999999999999999999999999999999").unwrap()), i64::MIN);
    }

    #[test]
    fn percent_f() {
        assert_eq!(fmt_f(0.0005, 3), "0.001");
        assert_eq!(fmt_f(0.0015, 3), "0.002");
        assert_eq!(fmt_f(0.25, 1), "0.2");
        assert_eq!(fmt_f(0.5, 0), "0");
        assert_eq!(fmt_f(2.5, 0), "2");
        assert_eq!(fmt_f(2.675, 2), "2.67");
        assert_eq!(fmt_f(-0.0, 3), "-0.000");
        assert_eq!(fmt_f(f64::NAN, 3), "nan");
    }

    #[test]
    fn repr_text() {
        assert_eq!(repr_str("abc"), "'abc'");
        assert_eq!(repr_str("a'b"), "\"a'b\"");
        assert_eq!(repr_str("a'b\""), "'a\\'b\"'");
        assert_eq!(repr_str("x\n"), "'x\\n'");
        assert_eq!(repr_str("\u{7}\u{a0}é"), "'\\x07\\xa0é'");
        assert_eq!(repr_bytes(b""), "b''");
        assert_eq!(repr_bytes(b"ab\x00\x7f\xff\n\t\r\\"), r"b'ab\x00\x7f\xff\n\t\r\\'");
        assert_eq!(repr_bytes(b"it's"), "b\"it's\"");
        assert_eq!(repr_bytes(b"'\""), r#"b'\'"'"#);
    }
}
