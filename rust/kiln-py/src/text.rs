//! Python text handling the stage 7 ports need (Kiln's extras: the IFS and
//! weighing board serial replies, the plugin and config files):
//!
//! - `bytes.decode("ascii", "replace")`: one U+FFFD per byte above 0x7f
//!   (`String::from_utf8_lossy` gives one per invalid UTF-8 sequence, and
//!   keeps valid UTF-8 as it is).
//! - `bytes.strip()`: ASCII whitespace only (` \t\n\r\x0b\x0c`), where
//!   `str.strip()` (crate::strip) also strips \x1c..\x1f and Unicode
//!   spaces; `str.strip(chars)` / `rstrip(chars)` / `lstrip(chars)`.
//! - `re`: `$` (no MULTILINE) also matches before a final "\n"
//!   (`dollar_ends`); `\s` is `str.isspace()` (crate::is_space) and `\d`
//!   any Unicode decimal digit (category Nd, `is_re_digit`), not only
//!   0-9. Small hand matchers use these instead of a regex crate.

/// Python `bytes.decode("ascii", "replace")`
pub fn decode_ascii_replace(b: &[u8]) -> String {
    b.iter().map(|&c| if c < 0x80 { c as char } else { '\u{fffd}' }).collect()
}

/// Python's whitespace for `bytes` (bytes.isspace, bytes.strip)
pub fn is_bytes_space(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | b'\r' | 0x0b | 0x0c)
}

/// Python `bytes.strip()`
pub fn bytes_strip(b: &[u8]) -> &[u8] {
    let start = b.iter().position(|&c| !is_bytes_space(c)).unwrap_or(b.len());
    let end = b.iter().rposition(|&c| !is_bytes_space(c)).map_or(start, |i| i + 1);
    &b[start..end]
}

/// Python `str.strip(chars)`
pub fn strip_chars<'a>(s: &'a str, chars: &str) -> &'a str {
    s.trim_matches(|c| chars.contains(c))
}

/// Python `str.lstrip(chars)`
pub fn lstrip_chars<'a>(s: &'a str, chars: &str) -> &'a str {
    s.trim_start_matches(|c| chars.contains(c))
}

/// Python `str.rstrip(chars)`
pub fn rstrip_chars<'a>(s: &'a str, chars: &str) -> &'a str {
    s.trim_end_matches(|c| chars.contains(c))
}

/// Python `str.lstrip()`
pub fn lstrip(s: &str) -> &str {
    s.trim_start_matches(crate::is_space)
}

/// The texts a pattern anchored with `$` (no MULTILINE) may end at, in
/// the order `re` tries them: the whole string, then the string without
/// its final "\n" (`re.match(r'^\d+$', "12\n")` matches "12").
pub fn dollar_ends(s: &str) -> impl Iterator<Item = &str> {
    std::iter::once(s).chain(s.strip_suffix('\n'))
}

/// `re.match(r'^...$', s)` with a hand matcher of the whole text: true
/// when `whole` accepts one of `dollar_ends(s)`
pub fn re_match_to_end(s: &str, whole: impl Fn(&str) -> bool) -> bool {
    dollar_ends(s).any(whole)
}

/// The first digit of each run of Unicode decimal digits (category Nd,
/// CPython 3.14's Unicode 16.0); every run is ten or a multiple of ten
/// digits long, value (c - start) % 10
const ND_RUNS: &[(u32, u32)] = &[
    (0x30, 0x39), (0x660, 0x669), (0x6f0, 0x6f9), (0x7c0, 0x7c9), (0x966, 0x96f), (0x9e6, 0x9ef),
    (0xa66, 0xa6f), (0xae6, 0xaef), (0xb66, 0xb6f), (0xbe6, 0xbef), (0xc66, 0xc6f), (0xce6, 0xcef),
    (0xd66, 0xd6f), (0xde6, 0xdef), (0xe50, 0xe59), (0xed0, 0xed9), (0xf20, 0xf29), (0x1040, 0x1049),
    (0x1090, 0x1099), (0x17e0, 0x17e9), (0x1810, 0x1819), (0x1946, 0x194f), (0x19d0, 0x19d9),
    (0x1a80, 0x1a89), (0x1a90, 0x1a99), (0x1b50, 0x1b59), (0x1bb0, 0x1bb9), (0x1c40, 0x1c49),
    (0x1c50, 0x1c59), (0xa620, 0xa629), (0xa8d0, 0xa8d9), (0xa900, 0xa909), (0xa9d0, 0xa9d9),
    (0xa9f0, 0xa9f9), (0xaa50, 0xaa59), (0xabf0, 0xabf9), (0xff10, 0xff19), (0x104a0, 0x104a9),
    (0x10d30, 0x10d39), (0x10d40, 0x10d49), (0x11066, 0x1106f), (0x110f0, 0x110f9), (0x11136, 0x1113f),
    (0x111d0, 0x111d9), (0x112f0, 0x112f9), (0x11450, 0x11459), (0x114d0, 0x114d9), (0x11650, 0x11659),
    (0x116c0, 0x116c9), (0x116d0, 0x116e3), (0x11730, 0x11739), (0x118e0, 0x118e9), (0x11950, 0x11959),
    (0x11bf0, 0x11bf9), (0x11c50, 0x11c59), (0x11d50, 0x11d59), (0x11da0, 0x11da9), (0x11f50, 0x11f59),
    (0x16130, 0x16139), (0x16a60, 0x16a69), (0x16ac0, 0x16ac9), (0x16b50, 0x16b59), (0x16d70, 0x16d79),
    (0x1ccf0, 0x1ccf9), (0x1d7ce, 0x1d7ff), (0x1e140, 0x1e149), (0x1e2f0, 0x1e2f9), (0x1e4f0, 0x1e4f9),
    (0x1e5f1, 0x1e5fa), (0x1e950, 0x1e959), (0x1fbf0, 0x1fbf9),
];

/// `re`'s `\d` in a str pattern (`str.isdecimal()` of one character)
pub fn is_re_digit(c: char) -> bool {
    let u = c as u32;
    if u < 0x80 {
        return c.is_ascii_digit();
    }
    let i = ND_RUNS.partition_point(|&(_, end)| end < u);
    ND_RUNS.get(i).is_some_and(|&(start, _)| start <= u)
}

/// The digit's value (int() of a one-character `\d`)
pub fn re_digit_value(c: char) -> Option<u32> {
    let u = c as u32;
    let i = ND_RUNS.partition_point(|&(_, end)| end < u);
    ND_RUNS.get(i).filter(|&&(start, _)| start <= u).map(|&(start, _)| (u - start) % 10)
}

/// `re`'s `\s` in a str pattern
pub fn is_re_space(c: char) -> bool {
    crate::is_space(c)
}

#[cfg(test)]
mod tests {
    use super::*;

    // the values CPython 3.14 prints for each
    #[test]
    fn decode_replace() {
        assert_eq!(decode_ascii_replace(&[0x41, 0xff, 0x80, 0x42]), "A\u{fffd}\u{fffd}B");
        // valid UTF-8 is still two bytes above 0x7f: two replacements
        assert_eq!(decode_ascii_replace("é".as_bytes()), "\u{fffd}\u{fffd}");
        assert_ne!(String::from_utf8_lossy("é".as_bytes()), decode_ascii_replace("é".as_bytes()));
        // an invalid 3-byte sequence: one U+FFFD from_utf8_lossy, three here
        assert_eq!(String::from_utf8_lossy(&[0xe2, 0x82, 0x41]), "\u{fffd}A");
        assert_eq!(decode_ascii_replace(&[0xe2, 0x82, 0x41]), "\u{fffd}\u{fffd}A");
        assert_eq!(decode_ascii_replace(b"ok 12\r\n"), "ok 12\r\n");
    }

    #[test]
    fn strips() {
        // b"\x1c a \n".strip() == b'\x1c a'; "\x1c a\x1f".strip() == 'a'
        assert_eq!(bytes_strip(b"\x1c a \n"), b"\x1c a");
        assert_eq!(crate::strip("\x1c a\x1f"), "a");
        assert_eq!(bytes_strip(b" \t\x0b\x0c\r\n"), b"");
        assert_eq!(bytes_strip(b"x"), b"x");
        // "\x85\xa0x　".strip() == 'x'; U+180E and U+200B are not spaces
        assert_eq!(crate::strip("\u{85}\u{a0}x\u{3000}"), "x");
        assert_eq!(crate::strip("x\u{180e}"), "x\u{180e}");
        assert_eq!(crate::strip("x\u{200b}"), "x\u{200b}");
        assert_eq!(strip_chars("//a/b//", "/"), "a/b");
        assert_eq!(rstrip_chars("http://x/", "/"), "http://x");
        assert_eq!(lstrip_chars("--a-", "-"), "a-");
        assert_eq!(lstrip("\x1f a "), "a ");
    }

    #[test]
    fn dollar() {
        // re.match(r"^a$", "a\n") matches, "a\n\n" does not
        let a = |s: &str| re_match_to_end(s, |t| t == "a");
        assert!(a("a") && a("a\n"));
        assert!(!a("a\n\n") && !a("a\r\n") && !a("\na"));
        assert_eq!(dollar_ends("x\n").collect::<Vec<_>>(), vec!["x\n", "x"]);
        assert_eq!(dollar_ends("x").collect::<Vec<_>>(), vec!["x"]);
    }

    #[test]
    fn re_classes() {
        for c in ['0', '9', '\u{660}', '\u{96f}', '\u{ff19}', '\u{116e3}', '\u{1d7ff}', '\u{1fbf9}'] {
            assert!(is_re_digit(c), "{c:?}");
        }
        // not Nd: superscripts (No), roman numerals (Nl), fractions, letters
        for c in ['a', '/', ':', '\u{b2}', '\u{2167}', '\u{bd}', '\u{65f}', '\u{116e4}', '\u{1fbfa}'] {
            assert!(!is_re_digit(c), "{c:?}");
        }
        assert_eq!(re_digit_value('\u{96f}'), Some(9));
        assert_eq!(re_digit_value('\u{116da}'), Some(0));
        assert_eq!(re_digit_value('\u{1d7d8}'), Some(0));
        assert_eq!(re_digit_value('x'), None);
        assert!(is_re_space('\x1c') && is_re_space('\u{3000}') && !is_re_space('\u{200b}'));
        // the table: sorted, disjoint, runs of ten
        for w in ND_RUNS.windows(2) {
            assert!(w[0].1 < w[1].0);
        }
        assert!(ND_RUNS.iter().all(|&(s, e)| (e - s + 1) % 10 == 0));
        assert_eq!(ND_RUNS.len(), 71);
    }
}
