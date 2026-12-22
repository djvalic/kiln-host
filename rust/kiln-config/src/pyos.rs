//! The parts of Python's os.path (posixpath), glob and fnmatch that
//! configfile.py's include handling uses, with their semantics: `*` and
//! `?` don't match a leading dot, `[...]` sets with `!` and ranges as
//! fnmatch.translate builds them, no escaping, `**` is a plain `*`
//! (klippy doesn't pass recursive=True).

use std::path::Path;

/// os.path.split
pub fn split(p: &str) -> (String, String) {
    let i = p.rfind('/').map(|i| i + 1).unwrap_or(0);
    let (head, tail) = (&p[..i], &p[i..]);
    let head = if !head.is_empty() && head != "/".repeat(head.len()) {
        head.trim_end_matches('/')
    } else {
        head
    };
    (head.to_string(), tail.to_string())
}

/// os.path.splitext (genericpath._splitext: leading dots of the last
/// component are not an extension)
pub fn splitext(p: &str) -> (String, String) {
    let sep = p.rfind('/').map_or(-1, |i| i as isize);
    if let Some(dot) = p.rfind('.')
        && dot as isize > sep
        && p[(sep + 1) as usize..dot].bytes().any(|c| c != b'.')
    {
        return (p[..dot].to_string(), p[dot..].to_string());
    }
    (p.to_string(), String::new())
}

/// os.path.dirname
pub fn dirname(p: &str) -> String {
    split(p).0
}

/// os.path.join(a, b)
pub fn join(a: &str, b: &str) -> String {
    if b.starts_with('/') {
        return b.to_string();
    }
    if a.is_empty() || a.ends_with('/') {
        format!("{a}{b}")
    } else {
        format!("{a}/{b}")
    }
}

/// os.path.normpath
pub fn normpath(p: &str) -> String {
    if p.is_empty() {
        return ".".into();
    }
    let initial = if p.starts_with('/') {
        if p.starts_with("//") && !p.starts_with("///") { 2 } else { 1 }
    } else {
        0
    };
    let mut parts: Vec<&str> = Vec::new();
    for comp in p.split('/') {
        if comp.is_empty() || comp == "." {
            continue;
        }
        if comp != ".." || (initial == 0 && parts.is_empty()) || parts.last() == Some(&"..") {
            parts.push(comp);
        } else if !parts.is_empty() {
            parts.pop();
        }
    }
    let s = format!("{}{}", "/".repeat(initial), parts.join("/"));
    if s.is_empty() { ".".into() } else { s }
}

/// os.path.abspath
pub fn abspath(p: &str) -> String {
    if p.starts_with('/') {
        normpath(p)
    } else {
        let cwd = std::env::current_dir().map(|d| d.to_string_lossy().into_owned()).unwrap_or_default();
        normpath(&join(&cwd, p))
    }
}

/// os.path.realpath(p) (posixpath.realpath, strict=False, CPython 3.14):
/// links resolved part by part; from the first part that can't be read
/// (missing, no access) the rest is taken as it is
pub fn realpath(p: &str) -> String {
    use std::collections::HashMap;
    // None: the marker of a link whose target is resolved (the link's
    // path is popped next)
    let mut rest: Vec<Option<String>> = p.split('/').rev().map(|s| Some(s.to_string())).collect();
    let mut part_count = rest.len();
    let mut path = if p.starts_with('/') {
        "/".to_string()
    } else {
        std::env::current_dir().map(|d| d.to_string_lossy().into_owned()).unwrap_or_default()
    };
    let mut seen: HashMap<String, Option<String>> = HashMap::new();
    while part_count > 0 {
        let Some(name) = rest.pop().expect("part") else {
            let link = rest.pop().flatten().expect("link");
            seen.insert(link, Some(path.clone()));
            continue;
        };
        part_count -= 1;
        if name.is_empty() || name == "." {
            continue;
        }
        if name == ".." {
            path.truncate(path.rfind('/').unwrap_or(0));
            if path.is_empty() {
                path.push('/');
            }
            continue;
        }
        let newpath = if path == "/" { format!("/{name}") } else { format!("{path}/{name}") };
        let target = match std::fs::symlink_metadata(&newpath) {
            Ok(m) if !m.file_type().is_symlink() => {
                path = newpath;
                continue;
            }
            Ok(_) => {
                if let Some(s) = seen.get(&newpath) {
                    // resolved before, or a loop (not resolved yet)
                    path = s.clone().unwrap_or(newpath);
                    continue;
                }
                std::fs::read_link(&newpath).map(|t| t.to_string_lossy().into_owned())
            }
            Err(e) => Err(e),
        };
        let Ok(target) = target else {
            path = newpath;
            continue;
        };
        if target.starts_with('/') {
            path = "/".into();
        }
        seen.insert(newpath.clone(), None);
        rest.push(Some(newpath));
        rest.push(None);
        let parts: Vec<&str> = target.split('/').collect();
        part_count += parts.len();
        rest.extend(parts.into_iter().rev().map(|s| Some(s.to_string())));
    }
    path
}

/// os.path.relpath(path, start)
pub fn relpath(path: &str, start: &str) -> String {
    let a = abspath(start);
    let b = abspath(path);
    let sl: Vec<&str> = a.split('/').filter(|x| !x.is_empty()).collect();
    let pl: Vec<&str> = b.split('/').filter(|x| !x.is_empty()).collect();
    let i = sl.iter().zip(&pl).take_while(|(x, y)| x == y).count();
    let mut rel: Vec<&str> = vec![".."; sl.len() - i];
    rel.extend(&pl[i..]);
    if rel.is_empty() { ".".into() } else { rel.join("/") }
}

/// glob.has_magic
pub fn has_magic(s: &str) -> bool {
    s.contains(['*', '?', '['])
}

fn lexists(p: &str) -> bool {
    std::fs::symlink_metadata(p).is_ok()
}

fn isdir(p: &str) -> bool {
    Path::new(p).is_dir()
}

/// glob._listdir: names in a directory (os.scandir order), only
/// directories when dironly
fn listdir(dirname: &str, dironly: bool) -> Vec<String> {
    let d = if dirname.is_empty() { "." } else { dirname };
    let Ok(rd) = std::fs::read_dir(d) else { return Vec::new() };
    let mut out = Vec::new();
    for e in rd.flatten() {
        let name = e.file_name().to_string_lossy().into_owned();
        if dironly && !Path::new(&join(d, &name)).is_dir() {
            continue;
        }
        out.push(name);
    }
    out
}

/// glob._join
fn gjoin(a: &str, b: &str) -> String {
    if a.is_empty() || b.is_empty() {
        return if a.is_empty() { b.to_string() } else { a.to_string() };
    }
    join(a, b)
}

/// glob.glob(pathname): matching paths (unsorted, as Python's).
pub fn glob(pathname: &str) -> Vec<String> {
    let mut out = iglob(pathname, false);
    if pathname.is_empty() {
        out.retain(|s| !s.is_empty());
    }
    out
}

// glob._iglob
fn iglob(pathname: &str, dironly: bool) -> Vec<String> {
    let (dirname, basename) = split(pathname);
    if !has_magic(pathname) {
        if !basename.is_empty() {
            if lexists(pathname) {
                return vec![pathname.to_string()];
            }
        } else if isdir(&dirname) {
            return vec![pathname.to_string()];
        }
        return Vec::new();
    }
    if dirname.is_empty() {
        return glob1("", &basename, dironly);
    }
    let dirs = if dirname != pathname && has_magic(&dirname) {
        iglob(&dirname, true)
    } else {
        vec![dirname.clone()]
    };
    let mut out = Vec::new();
    for d in dirs {
        let names = if has_magic(&basename) {
            glob1(&d, &basename, dironly)
        } else {
            glob0(&d, &basename)
        };
        for n in names {
            out.push(join(&d, &n));
        }
    }
    out
}

// glob._glob1
fn glob1(dirname: &str, pattern: &str, dironly: bool) -> Vec<String> {
    let names = listdir(dirname, dironly);
    let hidden_ok = pattern.starts_with('.');
    let pat = Pattern::new(pattern);
    names.into_iter().filter(|n| (hidden_ok || !n.starts_with('.')) && pat.matches(n)).collect()
}

// glob._glob0
fn glob0(dirname: &str, basename: &str) -> Vec<String> {
    if !basename.is_empty() {
        if lexists(&gjoin(dirname, basename)) {
            return vec![basename.to_string()];
        }
    } else if isdir(dirname) {
        return vec![basename.to_string()];
    }
    Vec::new()
}

#[derive(Debug)]
enum Tok {
    Star,
    Any,
    Lit(char),
    /// a translated `[...]`: (negated, ranges); never matches when empty
    Set(bool, Vec<(char, char)>),
    AnyChar,
    Never,
}

/// A shell pattern as fnmatch.translate turns it into a regex.
pub struct Pattern(Vec<Tok>);

impl Pattern {
    // fnmatch._translate
    pub fn new(pat: &str) -> Pattern {
        let p: Vec<char> = pat.chars().collect();
        let n = p.len();
        let mut res = Vec::new();
        let mut i = 0;
        while i < n {
            let c = p[i];
            i += 1;
            match c {
                '*' => {
                    res.push(Tok::Star);
                    while i < n && p[i] == '*' {
                        i += 1;
                    }
                }
                '?' => res.push(Tok::Any),
                '[' => {
                    let mut j = i;
                    if j < n && p[j] == '!' {
                        j += 1;
                    }
                    if j < n && p[j] == ']' {
                        j += 1;
                    }
                    while j < n && p[j] != ']' {
                        j += 1;
                    }
                    if j >= n {
                        res.push(Tok::Lit('['));
                        continue;
                    }
                    res.push(translate_set(&p, i, j));
                    i = j + 1;
                }
                c => res.push(Tok::Lit(c)),
            }
        }
        Pattern(res)
    }

    pub fn matches(&self, name: &str) -> bool {
        let s: Vec<char> = name.chars().collect();
        match_here(&self.0, &s)
    }
}

/// fnmatch's `[...]` translation (pat[i..j] is the set body): ranges are
/// chunk joins, empty ranges dropped, as the regex it builds.
fn translate_set(p: &[char], mut i: usize, j: usize) -> Tok {
    let stuff: String = p[i..j].iter().collect();
    let body: Vec<char>;
    if !stuff.contains('-') {
        body = stuff.chars().collect();
        return set_from_chunks(vec![body]);
    }
    let mut chunks: Vec<Vec<char>> = Vec::new();
    let mut k = if p[i] == '!' { i + 2 } else { i + 1 };
    loop {
        // pat.find('-', k, j)
        let found = (k..j).find(|&x| p[x] == '-');
        let Some(kk) = found else { break };
        chunks.push(p[i..kk].to_vec());
        i = kk + 1;
        k = kk + 3;
    }
    let chunk = p[i..j].to_vec();
    if !chunk.is_empty() {
        chunks.push(chunk);
    } else {
        chunks.last_mut().unwrap().push('-');
    }
    // remove empty ranges
    let mut k = chunks.len().saturating_sub(1);
    while k > 0 {
        let a = *chunks[k - 1].last().unwrap_or(&'\0');
        let b = *chunks[k].first().unwrap_or(&'\0');
        if !chunks[k - 1].is_empty() && !chunks[k].is_empty() && a > b {
            let mut merged = chunks[k - 1][..chunks[k - 1].len() - 1].to_vec();
            merged.extend_from_slice(&chunks[k][1..]);
            chunks[k - 1] = merged;
            chunks.remove(k);
        }
        k -= 1;
    }
    set_from_chunks(chunks)
}

/// The regex set `'-'.join(chunks)`: the chars of each chunk are
/// literals, each join a range from the last char before to the first after.
fn set_from_chunks(chunks: Vec<Vec<char>>) -> Tok {
    let flat: String = chunks.iter().map(|c| c.iter().collect::<String>()).collect::<Vec<_>>().join("-");
    if flat.is_empty() {
        return Tok::Never;
    }
    if flat == "!" {
        return Tok::AnyChar;
    }
    let mut negate = false;
    let mut chunks = chunks;
    if chunks[0].first() == Some(&'!') {
        negate = true;
        chunks[0].remove(0);
    }
    let mut ranges = Vec::new();
    for (idx, c) in chunks.iter().enumerate() {
        for &ch in c {
            ranges.push((ch, ch));
        }
        if idx > 0 {
            let a = chunks[idx - 1].last().copied();
            let b = c.first().copied();
            if let (Some(a), Some(b)) = (a, b) {
                ranges.push((a, b));
            } else {
                // a join next to an empty chunk is a literal '-'
                ranges.push(('-', '-'));
            }
        }
    }
    Tok::Set(negate, ranges)
}

fn match_here(toks: &[Tok], s: &[char]) -> bool {
    match toks.first() {
        None => s.is_empty(),
        Some(Tok::Star) => (0..=s.len()).any(|k| match_here(&toks[1..], &s[k..])),
        Some(t) => {
            let Some(&c) = s.first() else { return false };
            let ok = match t {
                Tok::Any | Tok::AnyChar => true,
                Tok::Lit(l) => *l == c,
                Tok::Set(neg, r) => r.iter().any(|&(a, b)| a <= c && c <= b) != *neg,
                Tok::Never => false,
                Tok::Star => unreachable!(),
            };
            ok && match_here(&toks[1..], &s[1..])
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn paths() {
        assert_eq!(split("/a/b/c.cfg"), ("/a/b".into(), "c.cfg".into()));
        assert_eq!(split("c.cfg"), ("".into(), "c.cfg".into()));
        assert_eq!(split("/c.cfg"), ("/".into(), "c.cfg".into()));
        assert_eq!(split("a//b"), ("a".into(), "b".into()));
        assert_eq!(join("/a", "/b"), "/b");
        assert_eq!(join("", "b"), "b");
        assert_eq!(join("/a/", "b"), "/a/b");
        assert_eq!(normpath("/a/./b/../c//d"), "/a/c/d");
        assert_eq!(normpath("../x/.."), "..");
        assert_eq!(normpath("//a"), "//a");
        assert_eq!(normpath("/../a"), "/a");
    }

    // os.path.realpath against CPython 3.14 on the same tree: a/b, l1 ->
    // a/b, l2 -> /abs/l1, loop1 <-> loop2, rel -> ../NAME/a
    #[test]
    fn realpath_as_python() {
        let d = std::env::temp_dir().join(format!("kiln-pyos-realpath-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(d.join("a/b")).unwrap();
        let base = d.to_string_lossy().into_owned();
        let name = d.file_name().unwrap().to_string_lossy().into_owned();
        std::os::unix::fs::symlink("a/b", d.join("l1")).unwrap();
        std::os::unix::fs::symlink(format!("{base}/l1"), d.join("l2")).unwrap();
        std::os::unix::fs::symlink("loop2", d.join("loop1")).unwrap();
        std::os::unix::fs::symlink("loop1", d.join("loop2")).unwrap();
        std::os::unix::fs::symlink(format!("../{name}/a"), d.join("rel")).unwrap();
        // the base itself may sit under a link (/tmp): resolved as Python does
        let b = realpath(&base);
        for (p, want) in [
            ("l1", "a/b"),
            ("l2/c/d", "a/b/c/d"),
            ("l2/../x", "a/x"),
            ("loop1/x", "loop1/x"),
            ("rel/b/../b", "a/b"),
            ("a/missing/../b", "a/b"),
            ("/", ""),
            ("//a/", "a"),
            (".", ""),
        ] {
            let want = if want.is_empty() { b.clone() } else { format!("{b}/{want}") };
            assert_eq!(realpath(&format!("{base}/{p}")), want, "{p}");
        }
        assert_eq!(realpath("/"), "/");
        assert_eq!(realpath("/.."), "/");
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn fnmatch() {
        let m = |p: &str, s: &str| Pattern::new(p).matches(s);
        assert!(m("*.cfg", "a.cfg"));
        assert!(!m("*.cfg", "a.cfgx"));
        assert!(m("plugi[n].cfg", "plugin.cfg"));
        assert!(m("a?c", "abc"));
        assert!(m("[!a]x", "bx"));
        assert!(!m("[!a]x", "ax"));
        assert!(m("[]a]", "]"));
        assert!(m("[a-c]", "b"));
        assert!(!m("[c-a]", "b"));
        assert!(m("[a-]", "-"));
        assert!(m("[a-b-d]", "-"));
        assert!(!m("[a-b-d]", "c"));
        assert!(m("x[", "x["));
        assert!(m("*a*b", "xaab"));
    }
}
