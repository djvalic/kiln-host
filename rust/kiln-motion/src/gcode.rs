//! A tiny port of gcode.py's line parsing: the traditional `G1 X10`
//! split (`args_r`), line numbers and checksums, extended commands
//! (`SET_GCODE_OFFSET Z=0.1`, shlex-style), and `GCodeCommand`'s typed
//! getters with their error messages. Dispatch, macros, mux commands and
//! the rest of the G-code layer are stage 3.

use crate::error::CommandError;
use crate::py;

/// A Python dict of str -> str: insertion order kept, a key set again
/// keeps its place and takes the new value.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Params(Vec<(String, String)>);

impl Params {
    pub fn new() -> Params {
        Params(Vec::new())
    }
    pub fn get(&self, k: &str) -> Option<&String> {
        self.0.iter().find(|(n, _)| n == k).map(|(_, v)| v)
    }
    pub fn contains_key(&self, k: &str) -> bool {
        self.get(k).is_some()
    }
    pub fn insert(&mut self, k: String, v: String) {
        match self.0.iter_mut().find(|(n, _)| *n == k) {
            Some(e) => e.1 = v,
            None => self.0.push((k, v)),
        }
    }
    pub fn remove(&mut self, k: &str) -> Option<String> {
        let i = self.0.iter().position(|(n, _)| n == k)?;
        Some(self.0.remove(i).1)
    }
    pub fn len(&self) -> usize {
        self.0.len()
    }
    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
    pub fn iter(&self) -> impl Iterator<Item = (&String, &String)> {
        self.0.iter().map(|(k, v)| (k, v))
    }
}

impl FromIterator<(String, String)> for Params {
    fn from_iter<I: IntoIterator<Item = (String, String)>>(it: I) -> Params {
        let mut p = Params::new();
        for (k, v) in it {
            p.insert(k, v);
        }
        p
    }
}

impl std::ops::Index<&str> for Params {
    type Output = String;
    fn index(&self, k: &str) -> &String {
        self.get(k).expect("no such param")
    }
}

/// gcode.py `GCodeCommand` (the parsing half).
#[derive(Clone, Debug)]
pub struct GCodeCommand {
    pub command: String,
    pub commandline: String,
    pub params: Params,
}

/// A bound for `get_float`/`get_int`, printed like Python's `%s` of the
/// float or int constant.
#[derive(Clone, Copy, Debug)]
pub enum Num {
    F(f64),
    I(i128),
}

impl Num {
    fn as_f64(&self) -> f64 {
        match *self {
            Num::F(v) => v,
            Num::I(v) => v as f64,
        }
    }
    fn text(&self) -> String {
        match *self {
            Num::F(v) => py::repr(v),
            Num::I(v) => v.to_string(),
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Check {
    pub minval: Option<Num>,
    pub maxval: Option<Num>,
    pub above: Option<Num>,
    pub below: Option<Num>,
}

impl Check {
    pub const NONE: Check = Check { minval: None, maxval: None, above: None, below: None };
    pub fn above(v: f64) -> Check {
        Check { above: Some(Num::F(v)), ..Check::NONE }
    }
    pub fn minval(v: f64) -> Check {
        Check { minval: Some(Num::F(v)), ..Check::NONE }
    }
}

impl GCodeCommand {
    pub fn get_command_parameters(&self) -> &Params {
        &self.params
    }

    pub fn error(&self, msg: String) -> CommandError {
        CommandError(msg)
    }

    fn check(&self, name: &str, value: f64, c: &Check) -> Result<(), CommandError> {
        let cl = &self.commandline;
        if let Some(m) = c.minval
            && value < m.as_f64()
        {
            return Err(CommandError(format!("Error on '{cl}': {name} must have minimum of {}", m.text())));
        }
        if let Some(m) = c.maxval
            && value > m.as_f64()
        {
            return Err(CommandError(format!("Error on '{cl}': {name} must have maximum of {}", m.text())));
        }
        if let Some(m) = c.above
            && value <= m.as_f64()
        {
            return Err(CommandError(format!("Error on '{cl}': {name} must be above {}", m.text())));
        }
        if let Some(m) = c.below
            && value >= m.as_f64()
        {
            return Err(CommandError(format!("Error on '{cl}': {name} must be below {}", m.text())));
        }
        Ok(())
    }

    /// gcmd.get(name, default) with parser=str
    pub fn get(&self, name: &str, default: Option<&str>) -> Result<Option<String>, CommandError> {
        match self.params.get(name) {
            Some(v) => Ok(Some(v.clone())),
            None => match default {
                Some(d) => Ok(Some(d.to_string())),
                None => Err(self.missing(name)),
            },
        }
    }

    fn missing(&self, name: &str) -> CommandError {
        CommandError(format!("Error on '{}': missing {}", self.commandline, name))
    }

    /// gcmd.get_float(name, default, ...). `default` None is "required";
    /// Some(None) is Python's `default=None` (absent gives None).
    pub fn get_float(&self, name: &str, default: Option<Option<f64>>, c: Check) -> Result<Option<f64>, CommandError> {
        let Some(raw) = self.params.get(name) else {
            return match default {
                Some(d) => Ok(d),
                None => Err(self.missing(name)),
            };
        };
        let v = py::parse_float(raw).map_err(|_| {
            CommandError(format!("Error on '{}': unable to parse {}", self.commandline, raw))
        })?;
        self.check(name, v, &c)?;
        Ok(Some(v))
    }

    /// gcmd.get_int(name, default, minval, maxval)
    pub fn get_int(&self, name: &str, default: Option<Option<i128>>, c: Check) -> Result<Option<i128>, CommandError> {
        self.get_int_with(name, default, py::parse_int, c)
    }

    /// gcmd.get(name, default, parser=..., minval, maxval) with an int
    /// parser (`lambda x: int(x, 0)`: `|s| py::parse_int_base(s, 0)`)
    pub fn get_int_with(
        &self,
        name: &str,
        default: Option<Option<i128>>,
        parser: impl Fn(&str) -> Result<i128, ()>,
        c: Check,
    ) -> Result<Option<i128>, CommandError> {
        let Some(raw) = self.params.get(name) else {
            return match default {
                Some(d) => Ok(d),
                None => Err(self.missing(name)),
            };
        };
        let v = parser(raw).map_err(|_| {
            CommandError(format!("Error on '{}': unable to parse {}", self.commandline, raw))
        })?;
        self.check(name, v as f64, &c)?;
        Ok(Some(v))
    }

    /// get_raw_command_parameters()
    pub fn get_raw_command_parameters(&self) -> String {
        let command: Vec<char> = self.command.chars().collect();
        let origline: Vec<char> = self.commandline.chars().collect();
        let mut param_start = command.len() as i64;
        let mut param_end = origline.len() as i64;
        let head: String = slice(&origline, 0, param_start).iter().collect();
        if head.to_uppercase() != self.command {
            // Skip any gcode line-number and ignore any trailing checksum
            let up: Vec<char> = self.commandline.to_uppercase().chars().collect();
            param_start += find(&up, &command);
            if let Some(end) = origline.iter().rposition(|&c| c == '*') {
                let tail = &origline[end + 1..];
                if !tail.is_empty() && tail.iter().all(|c| c.is_ascii_digit()) {
                    param_end = end as i64;
                }
            }
        }
        let next = slice(&origline, param_start, param_start + 1);
        if !next.is_empty() && next.iter().all(|&c| py::is_space(c)) {
            param_start += 1;
        }
        slice(&origline, param_start, param_end).iter().collect()
    }
}

/// Python slice s[a:b] (negative indices count from the end).
fn slice(s: &[char], a: i64, b: i64) -> &[char] {
    let n = s.len() as i64;
    let fix = |i: i64| -> usize {
        let i = if i < 0 { i + n } else { i };
        i.clamp(0, n) as usize
    };
    let (a, b) = (fix(a), fix(b));
    if a >= b { &s[0..0] } else { &s[a..b] }
}

/// Python str.find (char index or -1)
fn find(hay: &[char], needle: &[char]) -> i64 {
    if needle.is_empty() {
        return 0;
    }
    if needle.len() > hay.len() {
        return -1;
    }
    (0..=hay.len() - needle.len())
        .find(|&i| hay[i..i + needle.len()] == *needle)
        .map(|i| i as i64)
        .unwrap_or(-1)
}

/// `args_r.split(line.upper())` with args_r = `([A-Z_]+|[A-Z*])`.
fn args_split(s: &str) -> Vec<String> {
    let mut parts = Vec::new();
    let mut cur = String::new();
    let chars: Vec<char> = s.chars().collect();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        if c.is_ascii_uppercase() || c == '_' {
            parts.push(std::mem::take(&mut cur));
            let mut tok = String::new();
            while i < chars.len() && (chars[i].is_ascii_uppercase() || chars[i] == '_') {
                tok.push(chars[i]);
                i += 1;
            }
            parts.push(tok);
            continue;
        }
        if c == '*' {
            parts.push(std::mem::take(&mut cur));
            parts.push("*".into());
            i += 1;
            continue;
        }
        cur.push(c);
        i += 1;
    }
    parts.push(cur);
    parts
}

/// GCodeDispatch._process_commands, the parse half for one line: strip,
/// drop the `;` comment, split into command and params.
pub fn parse_line(line: &str) -> GCodeCommand {
    let origline = py::strip(line).to_string();
    let mut l = origline.as_str();
    if let Some(cpos) = l.find(';') {
        l = &l[..cpos];
    }
    let parts = args_split(&l.to_uppercase());
    let join = |a: usize, b: usize| -> String { parts.get(a..b.min(parts.len())).map(|p| p.concat()).unwrap_or_default() };
    let cmd = if join(0, 2) == "N" {
        // Skip line number at start of command
        py::strip(&join(3, 5)).to_string()
    } else {
        py::strip(&join(0, 3)).to_string()
    };
    let mut params = Params::new();
    let mut i = 1;
    while i < parts.len() {
        let v = parts.get(i + 1).map(|s| py::strip(s).to_string()).unwrap_or_default();
        params.insert(parts[i].clone(), v);
        i += 2;
    }
    GCodeCommand { command: cmd, commandline: origline, params }
}

/// GCodeDispatch.is_traditional_gcode(cmd)
pub fn is_traditional_gcode(cmd: &str) -> bool {
    let up = cmd.to_uppercase();
    let Some(first) = py::split(&up).into_iter().next() else { return false };
    let c: Vec<char> = first.chars().collect();
    if c.len() < 2 {
        return false;
    }
    let rest: String = c[1..].iter().collect();
    if py::parse_float(&rest).is_err() {
        return false;
    }
    c[0].is_uppercase() && c[1].is_ascii_digit()
}

/// shlex.shlex(s, posix=True) with whitespace_split=True and
/// commenters='#;' (GCodeDispatch._get_extended_params). Err is
/// shlex's ValueError (unclosed quote, trailing escape).
/// shlex's whitespace (not Unicode's: NBSP stays inside a word)
const SHLEX_WS: &str = " \t\r\n";

pub fn shlex_split(s: &str) -> Result<Vec<String>, ()> {
    #[derive(PartialEq, Clone, Copy)]
    enum St {
        Space,
        Word,
        Quote(char),
        Esc(char), // the state to return to
    }
    let mut out = Vec::new();
    let mut tok = String::new();
    let mut quoted = false;
    let mut st = St::Space;
    let mut chars = s.chars().peekable();
    loop {
        let c = chars.next();
        match st {
            St::Space => match c {
                None => break,
                Some(c) if SHLEX_WS.contains(c) => {}
                Some('#') | Some(';') => {
                    // comment: skip to end of line
                    for c in chars.by_ref() {
                        if c == '\n' {
                            break;
                        }
                    }
                }
                Some('\\') => st = St::Esc('a'),
                Some(q @ ('\'' | '"')) => {
                    st = St::Quote(q);
                }
                Some(c) => {
                    tok.push(c);
                    st = St::Word;
                }
            },
            St::Word => match c {
                None => {
                    out.push(std::mem::take(&mut tok));
                    break;
                }
                Some(c) if SHLEX_WS.contains(c) => {
                    out.push(std::mem::take(&mut tok));
                    quoted = false;
                    st = St::Space;
                }
                Some('#') | Some(';') => {
                    for c in chars.by_ref() {
                        if c == '\n' {
                            break;
                        }
                    }
                    st = St::Space;
                    if !tok.is_empty() || quoted {
                        out.push(std::mem::take(&mut tok));
                        quoted = false;
                    }
                }
                Some('\\') => st = St::Esc('a'),
                Some(q @ ('\'' | '"')) => st = St::Quote(q),
                Some(c) => tok.push(c),
            },
            St::Quote(q) => match c {
                None => return Err(()), // No closing quotation
                Some(c) if c == q => {
                    quoted = true;
                    st = St::Word;
                }
                Some('\\') if q == '"' => st = St::Esc(q),
                Some(c) => tok.push(c),
            },
            St::Esc(back) => match c {
                None => return Err(()), // No escaped character
                Some(c) => {
                    // In quotes, the escape is kept unless it escapes the
                    // quote or itself
                    if back != 'a' && c != back && c != '\\' {
                        tok.push('\\');
                    }
                    tok.push(c);
                    st = if back == 'a' { St::Word } else { St::Quote(back) };
                }
            },
        }
    }
    // A token that only had quotes ('') is kept (posix)
    let _ = quoted;
    Ok(out)
}

/// GCodeDispatch._get_extended_params(gcmd): replace the params with the
/// `KEY=value` pairs of the raw parameters.
pub fn get_extended_params(gcmd: &mut GCodeCommand) -> Result<(), CommandError> {
    let raw = gcmd.get_raw_command_parameters();
    let malformed = || CommandError(format!("Malformed command '{}'", gcmd.commandline));
    let toks = shlex_split(&raw).map_err(|_| malformed())?;
    let mut eparams = Params::new();
    for t in toks {
        let Some((k, v)) = t.split_once('=') else { return Err(malformed()) };
        eparams.insert(k.to_uppercase(), v.to_string());
    }
    gcmd.params = eparams;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn traditional() {
        let g = parse_line("  G1 X10 y-2.5 E.3 F1200 ; move Z5");
        assert_eq!(g.command, "G1");
        assert_eq!(g.commandline, "G1 X10 y-2.5 E.3 F1200 ; move Z5");
        assert_eq!(g.params["X"], "10");
        assert_eq!(g.params["Y"], "-2.5");
        assert_eq!(g.params["E"], ".3");
        assert!(!g.params.contains_key("Z"));
        let g = parse_line("N10 G1 X118 *55");
        assert_eq!(g.command, "G1");
        assert_eq!(g.params["*"], "55");
        let g = parse_line("G1 X1_0");
        assert_eq!(g.params["X"], "1");
        assert_eq!(g.params["_"], "0");
        let g = parse_line("M117 123");
        assert_eq!(g.command, "M117 123");
        assert_eq!(parse_line("; only a comment").command, "");
    }

    #[test]
    fn extended() {
        let mut g = parse_line("set_gcode_offset z=0.1 MOVE=1 ; c");
        assert_eq!(g.command, "SET_GCODE_OFFSET");
        get_extended_params(&mut g).unwrap();
        assert_eq!(g.params["Z"], "0.1");
        assert_eq!(g.params["MOVE"], "1");
        let mut g = parse_line("SET_VELOCITY_LIMIT ACCEL=\"1500\" VELOCITY='250'");
        get_extended_params(&mut g).unwrap();
        assert_eq!(g.params["ACCEL"], "1500");
        assert_eq!(g.params["VELOCITY"], "250");
        let mut g = parse_line("SET_GCODE_OFFSET Z");
        assert!(get_extended_params(&mut g).is_err());
        let mut g = parse_line("SET_GCODE_OFFSET Z=\"0.1");
        assert!(get_extended_params(&mut g).is_err());
        let mut g = parse_line("N5 SAVE_GCODE_STATE NAME=a*12");
        get_extended_params(&mut g).unwrap();
        assert_eq!(g.params["NAME"], "a");
    }

    #[test]
    fn shlex_klipper() {
        // python-shlex.md vectors for _get_extended_params
        let ext = |raw: &str| {
            let mut g = parse_line(&format!("RESPOND {raw}"));
            get_extended_params(&mut g).map(|_| g.params.iter().map(|(k, v)| format!("{k}={v}")).collect::<Vec<_>>())
        };
        assert_eq!(ext("A=x\u{a0}B=2").unwrap(), vec!["A=x\u{a0}B=2"]);
        assert_eq!(ext("MSG=a;b c=1").unwrap(), vec!["MSG=a"]);
        assert_eq!(ext("A='it''s'").unwrap(), vec!["A=its"]);
        assert_eq!(ext("A=1 a=2").unwrap(), vec!["A=2"]);
        assert_eq!(ext("B=1 A=2 B=3").unwrap(), vec!["B=3", "A=2"]);
        assert_eq!(ext("A=1\tB=2").unwrap(), vec!["A=1", "B=2"]);
        assert!(ext("A=1 FOO").is_err());
        assert!(ext("A=\"x").is_err());
    }

    #[test]
    fn traditional_names() {
        assert!(is_traditional_gcode("G1"));
        assert!(is_traditional_gcode("M220"));
        assert!(!is_traditional_gcode("SET_GCODE_OFFSET"));
        assert!(!is_traditional_gcode("G"));
    }
}
