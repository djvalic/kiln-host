//! The shell's text handling, byte for byte: command substitution, head,
//! sed one-liners, tr and the glob and prefix patterns that
//! S68ad5x-update-agent uses on requests and program output.

/// `$(...)`: NUL bytes dropped (BusyBox ash and bash both drop them),
/// trailing newlines removed.
pub fn cmdsubst(v: &[u8]) -> Vec<u8> {
    let mut o: Vec<u8> = v.iter().copied().filter(|&b| b != 0).collect();
    while o.last() == Some(&b'\n') {
        o.pop();
    }
    o
}

/// `$(head -c N FILE | head -n 1)`: the first line of the first N bytes.
pub fn first_line(v: &[u8], n: usize) -> Vec<u8> {
    let v = &v[..v.len().min(n)];
    let end = v.iter().position(|&b| b == b'\n').unwrap_or(v.len());
    cmdsubst(&v[..end])
}

/// `printf '%s\n' "$r" | sed -n Np`: line N (1-based) of r, or empty.
pub fn line_n(r: &[u8], n: usize) -> Vec<u8> {
    r.split(|&b| b == b'\n').nth(n - 1).map(|l| l.to_vec()).unwrap_or_default()
}

/// `tr -c ' -~' ' '`: anything but printable ASCII becomes a space.
fn printable(v: &mut [u8]) {
    for b in v.iter_mut() {
        if !(0x20..=0x7e).contains(b) {
            *b = b' ';
        }
    }
}

/// S68's one_line (and memory_request's copy of it):
/// `printf '%s\n' "$*" | head -c 2000 | tr -c ' -~' ' ' | tr -s ' ' |
/// head -c 300 | sed 's/^ //; s/ $//'`.
pub fn one_line(v: &[u8]) -> Vec<u8> {
    let mut a = v.to_vec();
    a.push(b'\n');
    a.truncate(2000);
    printable(&mut a);
    let mut s: Vec<u8> = Vec::with_capacity(a.len());
    for b in a {
        if b == b' ' && s.last() == Some(&b' ') {
            continue;
        }
        s.push(b);
    }
    s.truncate(300);
    if s.first() == Some(&b' ') {
        s.remove(0);
    }
    if s.last() == Some(&b' ') {
        s.pop();
    }
    cmdsubst(&s)
}

/// webui_request's line: `printf '%s\n' "$out" | head -n 1 | head -c 300 |
/// tr -c ' -~' ' ' | sed 's/ *$//'`.
pub fn webui_line(v: &[u8]) -> Vec<u8> {
    let mut a = v.to_vec();
    a.push(b'\n');
    let end = a.iter().position(|&b| b == b'\n').map(|i| i + 1).unwrap_or(a.len());
    a.truncate(end.min(300));
    printable(&mut a);
    while a.last() == Some(&b' ') {
        a.pop();
    }
    cmdsubst(&a)
}

/// memory_request's `printf '%s\n' "$out" | sed -n 's/^done: //p' | tail -n 1`.
pub fn last_done(v: &[u8]) -> Vec<u8> {
    let mut d = Vec::new();
    for l in v.split(|&b| b == b'\n') {
        if let Some(rest) = l.strip_prefix(b"done: ") {
            d = rest.to_vec();
        }
    }
    cmdsubst(&d)
}

/// `${v#prefix}`
pub fn strip_prefix<'a>(v: &'a [u8], p: &[u8]) -> &'a [u8] {
    v.strip_prefix(p).unwrap_or(v)
}

/// `${v##*pat}`: what follows the last pat (v itself without one).
pub fn after_last<'a>(v: &'a [u8], pat: &[u8]) -> &'a [u8] {
    match find_last(v, pat) {
        Some(i) => &v[i + pat.len()..],
        None => v,
    }
}

pub fn contains(v: &[u8], pat: &[u8]) -> bool {
    v.windows(pat.len()).any(|w| w == pat)
}

fn find_last(v: &[u8], pat: &[u8]) -> Option<usize> {
    if pat.len() > v.len() {
        return None;
    }
    (0..=v.len() - pat.len()).rev().find(|&i| &v[i..i + pat.len()] == pat)
}

/// A shell glob PREFIX*SUFFIX
pub fn glob_ps(v: &[u8], prefix: &[u8], suffix: &[u8]) -> bool {
    v.len() >= prefix.len() + suffix.len() && v.starts_with(prefix) && v.ends_with(suffix)
}

/// S68's good_name: letters, digits, `. _ + -`, not starting with a dot or
/// a dash, at most 128 characters.
pub fn good_name(v: &[u8]) -> bool {
    if v.is_empty() || v[0] == b'.' || v[0] == b'-' {
        return false;
    }
    v.iter().all(|&b| b.is_ascii_alphanumeric() || b"._+-".contains(&b)) && v.len() <= 128
}

/// S68's good_sum: a sha256, exactly 64 lowercase hex digits
pub fn good_sum(v: &[u8]) -> bool {
    v.len() == 64 && v.iter().all(|&b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
}

/// `sed -n 's/.*"KEY": *"\([CLASS]*\)".*/\1/p' | head -n 1`: the value
/// of the last `"KEY": "value"` on the first line that has one (the
/// leading `.*` is greedy). `upper`: the class also has A-Z.
pub fn json_state(body: &[u8], key: &[u8], upper: bool) -> Vec<u8> {
    let ok = |b: u8| b.is_ascii_lowercase() || b == b'_' || (upper && b.is_ascii_uppercase());
    for line in body.split(|&b| b == b'\n') {
        let n = line.len();
        let mut i = n;
        while i > 0 {
            i -= 1;
            let rest = &line[i..];
            if !(rest.len() >= key.len() + 3
                && rest[0] == b'"'
                && rest[1..].starts_with(key)
                && rest[1 + key.len()..].starts_with(b"\":"))
            {
                continue;
            }
            let mut j = i + key.len() + 3;
            while j < n && line[j] == b' ' {
                j += 1;
            }
            if j >= n || line[j] != b'"' {
                continue;
            }
            let s = j + 1;
            let mut e = s;
            while e < n && ok(line[e]) {
                e += 1;
            }
            if e < n && line[e] == b'"' {
                return cmdsubst(&line[s..e]);
            }
        }
    }
    Vec::new()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn subst() {
        assert_eq!(cmdsubst(b"o\0n\n\n"), b"on");
        assert_eq!(first_line(b"on\nx", 64), b"on");
        assert_eq!(first_line(b"o\0n", 64), b"on");
        let long = [b'a'; 100];
        assert_eq!(first_line(&long, 64).len(), 64);
        assert_eq!(line_n(b"a\nb", 2), b"b");
        assert_eq!(line_n(b"a", 2), b"");
    }

    #[test]
    fn one_line_like_sh() {
        // printf 'a\tb  c\n\n' | head -c 2000 | tr -c ' -~' ' ' | tr -s ' ' | head -c 300 | sed ...
        assert_eq!(one_line(b"a\tb  c\n"), b"a b c");
        assert_eq!(one_line(b"  x"), b"x");
        assert_eq!(one_line(b""), b"");
        let long = vec![b'x'; 400];
        assert_eq!(one_line(&long).len(), 300);
    }

    #[test]
    fn webui() {
        assert_eq!(webui_line(b"done: x  \nmore"), b"done: x");
        assert_eq!(webui_line(b""), b"");
        assert_eq!(webui_line(b"a\x01b"), b"a b");
    }

    #[test]
    fn patterns() {
        assert!(glob_ps(b"kiln-os--update.zip", b"kiln-os-", b"-update.zip"));
        assert!(!glob_ps(b"kiln-os-update.zip", b"kiln-os-", b"-update.zip"));
        assert!(good_name(b"klipper-1.tar.gz"));
        assert!(!good_name(b"-x"));
        assert!(!good_name(b"a/b"));
        assert!(!good_name(&[b'a'; 129]));
        assert!(good_sum(&[b'a'; 64]));
        assert!(!good_sum(b"0af"));
        assert!(!good_sum(&[b'A'; 64]));
        assert!(!good_sum(&[b'a'; 63]));
        assert!(!good_sum(&[b'a'; 65]));
        assert_eq!(after_last(b"x refused: a refused: b", b"refused: "), b"b");
        assert_eq!(last_done(b"done: a\ndone: b\nc"), b"b");
    }

    #[test]
    fn json() {
        let b = br#"{"result": {"status": {"print_stats": {"state": "printing"}}}}"#;
        assert_eq!(json_state(b, b"state", false), b"printing");
        let b = br#"{"klippy_state": "ready", "x": {"state":"standby"}}"#;
        assert_eq!(json_state(b, b"state", false), b"standby");
        assert_eq!(json_state(b, b"klippy_state", false), b"ready");
        assert_eq!(json_state(br#"{"state": "Printing"}"#, b"state", false), b"");
        assert_eq!(json_state(br#"{"state": "Printing"}"#, b"state", true), b"Printing");
        // the last one on the line that matches wins (greedy .*)
        assert_eq!(json_state(br#""state": "a" "state": "B""#, b"state", false), b"a");
        assert_eq!(json_state(b"x\n\"state\": \"b\"\n\"state\": \"c\"", b"state", false), b"b");
    }
}
