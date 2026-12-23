//! klipper/extras/ifs.py's "nobody purges" warning at a print's start
//! (Kiln a1a360e1): purge mode 2 leaves the purge of a colour change to the
//! slicer, and the slicer settings in the file (`Slicer`, read with the
//! filaments, file_scan.rs) show a change G-code that flushes nothing and
//! no prime tower that does. slicer_lines, code_flushes and file_purge_mode
//! are ifs.py's, their regexes written out; flush_cases.json has CPython's
//! answers (tools/edge-oracle/kiln/ifs_flush_cases.py).

use super::file_scan::used_tools;
use super::ops::purge_mode;
use super::state::ifs;
use crate::printer::Host;

/// ifs.CHANGE_CODE_KEYS, FILAMENT_CODE_KEYS, START_CODE_KEYS, TOWER_KEYS,
/// CHANGE_COUNT_KEYS: OrcaSlicer's and PrusaSlicer's names
const CHANGE_CODE_KEYS: [&str; 2] = ["change_filament_gcode", "toolchange_gcode"];
const FILAMENT_CODE_KEYS: [&str; 4] = ["filament_start_gcode", "filament_end_gcode", "start_filament_gcode", "end_filament_gcode"];
const START_CODE_KEYS: [&str; 2] = ["machine_start_gcode", "start_gcode"];
const TOWER_KEYS: [&str; 2] = ["enable_prime_tower", "wipe_tower"];
const CHANGE_COUNT_KEYS: [&str; 2] = ["total filament change", "total toolchanges"];
const IN_TOWER: &str = "purge_in_prime_tower";

/// ifs.FLUSH_MACROS, MAY_FLUSH_CODES and NO_FLUSH_RE's plain names
const FLUSH_MACROS: [&str; 2] = ["_GOTO_TRASH", "_SBROS_TRASH"];
const MAY_FLUSH_CODES: [&str; 8] = ["M0", "M1", "M25", "M226", "M600", "M601", "M701", "M702"];
const NO_FLUSH: [&str; 9] = [
    "SAVE_VARIABLE", "SAVE_GCODE_STATE", "RESTORE_GCODE_STATE", "RESPOND", "TEMPERATURE_WAIT",
    "TIMELAPSE_TAKE_FRAME", "_DISABLE_SENSOR", "_ENABLE_SENSOR", "BED_MESH_PROFILE",
];

/// _parse_file_filaments' fourth value: the SLICER_KEYS lines as text and
/// 'saves', the G-code lines near the top that may set a save variable
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Slicer {
    pub saves: Vec<String>,
    keys: Vec<(&'static str, String)>,
}

impl Slicer {
    /// slicer[key] = value for one of SLICER_KEYS; false for another key
    #[optimize(size)]
    pub fn set(&mut self, key: &str, value: &str) -> bool {
        let known = CHANGE_CODE_KEYS.iter().chain(&FILAMENT_CODE_KEYS).chain(&START_CODE_KEYS).chain(&TOWER_KEYS).chain(&CHANGE_COUNT_KEYS).chain([&IN_TOWER]);
        let Some(&k) = known.into_iter().find(|k| **k == key) else { return false };
        match self.keys.iter_mut().find(|(n, _)| *n == k) {
            Some(e) => e.1 = value.to_string(),
            None => self.keys.push((k, value.to_string())),
        }
        true
    }

    #[optimize(size)]
    pub fn get(&self, key: &str) -> Option<&str> {
        self.keys.iter().find(|(n, _)| *n == key).map(|(_, v)| v.as_str())
    }
}

/// re's \w in a str pattern
#[optimize(size)]
fn is_w(c: char) -> bool {
    c.is_alphanumeric() || c == '_'
}

#[optimize(size)]
fn skip_ws(s: &str) -> &str {
    s.trim_start_matches(kiln_py::text::is_re_space)
}

/// The run of characters f takes at the start of s, and the rest
#[optimize(size)]
fn run(s: &str, f: impl Fn(char) -> bool) -> (&str, &str) {
    s.split_at(s.find(|c| !f(c)).unwrap_or(s.len()))
}

// ifs.slicer_lines: a slicer setting's G-code (one line in the file:
// newlines as \n, a list as "..";"..") as its lines
#[optimize(size)]
fn slicer_lines(value: &str) -> Vec<String> {
    let value = value.replace("\";\"", "\"\\n\"");
    let mut out = String::with_capacity(value.len());
    let mut it = value.chars().peekable();
    while let Some(c) = it.next() {
        // r'\\(.)': the character after a backslash (. is no newline)
        if c == '\\'
            && let Some(n) = it.next_if(|n| *n != '\n')
        {
            out.push(match n {
                'n' | 'r' => '\n',
                't' => ' ',
                n => n,
            });
        } else {
            out.push(c);
        }
    }
    out.split('\n').map(|l| kiln_py::strip(kiln_py::text::strip_chars(kiln_py::strip(l), "\"")).to_string()).collect()
}

/// TEMPLATE_TAG_RE.sub('\n', text): `\{\s*(?:if|elsif|else|endif)\b[^}]*\}`
#[optimize(size)]
fn cut_tags(text: &str) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(i) = rest.find('{') {
        out.push_str(&rest[..i]);
        let inner = &rest[i + 1..];
        let (word, after) = run(skip_ws(inner), is_w);
        if matches!(word, "if" | "elsif" | "else" | "endif")
            && let Some(end) = after.find('}')
        {
            out.push('\n');
            rest = &after[end + 1..];
        } else {
            out.push('{');
            rest = inner;
        }
    }
    out.push_str(rest);
    out
}

/// TEMPLATE_SET_RE.match(line):
/// `\{\s*(?:(?:local|global)\s+)?\w+(?:\[\w+\])?\s*=[^=]`
#[optimize(size)]
fn sets_variable(line: &str) -> bool {
    #[optimize(size)]
    fn assign(s: &str) -> bool {
        let (name, mut rest) = run(s, is_w);
        if name.is_empty() {
            return false;
        }
        if let Some(i) = rest.strip_prefix('[') {
            let (n, r) = run(i, is_w);
            match r.strip_prefix(']') {
                Some(r) if !n.is_empty() => rest = r,
                _ => return false,
            }
        }
        skip_ws(rest).strip_prefix('=').and_then(|r| r.chars().next()).is_some_and(|c| c != '=')
    }
    let Some(s) = line.strip_prefix('{').map(skip_ws) else { return false };
    let (word, rest) = run(s, is_w);
    let after = skip_ws(rest);
    (matches!(word, "local" | "global") && after.len() < rest.len() && assign(after)) || assign(s)
}

/// `X\d+(?:\.\d+)?` after the letter, whole; first: only 0-3 before a '.'
/// (MOVE_RE's G[0-3])
#[optimize(size)]
fn code_number(s: &str, first: bool) -> bool {
    let (a, rest) = run(s, kiln_py::text::is_re_digit);
    let whole = |r: &str| r.is_empty() || r.strip_prefix('.').is_some_and(|f| !f.is_empty() && f.chars().all(kiln_py::text::is_re_digit));
    (if first { matches!(a, "0" | "1" | "2" | "3") } else { !a.is_empty() }) && whole(rest)
}

/// NO_FLUSH_RE.fullmatch(cmd)
#[optimize(size)]
fn no_flush(cmd: &str) -> bool {
    let words = |s: &str| s.chars().all(is_w);
    NO_FLUSH.contains(&cmd)
        || cmd.strip_prefix("SET_").is_some_and(|r| !r.is_empty() && words(r))
        || cmd.strip_prefix("EXCLUDE_OBJECT").is_some_and(words)
        || cmd.strip_prefix('T').is_some_and(|r| r.chars().all(kiln_py::text::is_re_digit))
        || cmd.strip_prefix(['G', 'M']).is_some_and(|r| code_number(r, false))
}

/// E_WORD_RE.search(line, at): `\bE\s*([-+]?)\s*(\d*\.?\d+|[\[{(]\s*-?)`,
/// any case: (the sign is '-', the amount)
#[optimize(size)]
fn e_word(line: &str, at: usize) -> Option<(bool, String)> {
    let digit = kiln_py::text::is_re_digit;
    let mut prev = line[..at].chars().next_back();
    for (i, c) in line[at..].char_indices() {
        let word_start = !prev.is_some_and(is_w);
        prev = Some(c);
        if !word_start || !matches!(c, 'E' | 'e') {
            continue;
        }
        let s = skip_ws(&line[at + i + 1..]);
        let (minus, s) = match s.chars().next() {
            Some(c @ ('-' | '+')) => (c == '-', skip_ws(&s[1..])),
            _ => (false, s),
        };
        if let Some(open) = s.chars().next().filter(|c| matches!(c, '[' | '{' | '(')) {
            let inner = skip_ws(&s[1..]);
            let neg = if inner.starts_with('-') { "-" } else { "" };
            return Some((minus, format!("{open}{neg}")));
        }
        let (a, rest) = run(s, digit);
        let frac = rest.strip_prefix('.').map(|r| run(r, digit).0).unwrap_or("");
        if !frac.is_empty() {
            return Some((minus, format!("{a}.{frac}")));
        }
        if !a.is_empty() {
            return Some((minus, a.to_string()));
        }
    }
    None
}

// ifs.code_flushes: whether the G-code of a filament change (still with
// the slicer's placeholders) flushes: Some(true) (a purge box macro, a move
// with a positive E), Some(false) (nothing in it extrudes), None (a macro
// or a placeholder that may)
#[optimize(size)]
fn code_flushes(lines: &[String]) -> Option<bool> {
    let mut known = Some(false);
    for line in cut_tags(&lines.join("\n")).split('\n') {
        let line = kiln_py::strip(line.split(';').next().unwrap_or(""));
        if line.is_empty() || sets_variable(line) {
            continue;
        }
        // `[A-Za-z_][\w.]*` at the start, in capitals
        let word = if line.starts_with(|c: char| c.is_ascii_alphabetic() || c == '_') { run(line, |c| is_w(c) || c == '.').0 } else { "" };
        let cmd = word.to_uppercase();
        if FLUSH_MACROS.contains(&cmd.as_str()) {
            return Some(true);
        }
        if cmd.strip_prefix('G').is_some_and(|r| code_number(r, true)) {
            match e_word(line, word.len()) {
                None | Some((true, _)) => {}
                Some((_, amount)) => {
                    let positive = if amount.starts_with(['[', '{', '(']) { !amount.ends_with('-') } else { kiln_py::parse_float(&amount).is_ok_and(|v| v > 0.) };
                    if positive {
                        return Some(true);
                    }
                }
            }
        } else if MAY_FLUSH_CODES.contains(&cmd.as_str()) || !no_flush(&cmd) {
            known = None;
        }
    }
    known
}

/// s without prefix, ASCII case aside
#[optimize(size)]
fn strip_ci<'a>(s: &'a str, prefix: &str) -> Option<&'a str> {
    let head = s.get(..prefix.len())?;
    head.eq_ignore_ascii_case(prefix).then(|| &s[prefix.len()..])
}

/// `COMMAND\b.*\bNAME\s*=\s*REST` at the start of s, any case, the last
/// NAME first (.* is greedy): what rest gives for one
#[optimize(size)]
fn param<'a>(s: &'a str, command: &str, name: &str, rest: impl Fn(&'a str) -> Option<&'a str>) -> Option<&'a str> {
    let args = strip_ci(s, command)?;
    if args.chars().next().is_some_and(is_w) {
        return None;
    }
    let args = args.split('\n').next().unwrap_or(args);
    for (i, _) in args.char_indices().rev() {
        if args[..i].chars().next_back().is_some_and(is_w) {
            continue;
        }
        if let Some(v) = strip_ci(&args[i..], name).map(skip_ws).and_then(|r| r.strip_prefix('=')).map(skip_ws).and_then(&rest) {
            return Some(v);
        }
    }
    None
}

/// `["\\']*([^\s"\\';]+)`: the group
#[optimize(size)]
fn quoted(s: &str) -> Option<&str> {
    let v = run(s.trim_start_matches(['"', '\\', '\'']), |c| !kiln_py::text::is_re_space(c) && !matches!(c, '"' | '\\' | '\'' | ';')).0;
    (!v.is_empty()).then_some(v)
}

/// file_purge_mode's patterns on one line: what SAVE_VARIABLE of variable
/// (or zMod's SAVE_ZMOD_DATA) sets, one value per pattern that matches
#[optimize(size)]
fn saved_values<'a>(line: &'a str, variable: &str) -> impl Iterator<Item = &'a str> {
    let line = kiln_py::strip(line);
    let a = param(line, "SAVE_VARIABLE", "VARIABLE", |r| {
        let r = strip_ci(r.trim_start_matches(['"', '\\', '\'']), variable)?.trim_start_matches(['"', '\\', '\'']);
        let v = skip_ws(r);
        (v.len() < r.len()).then_some(v)?;
        quoted(skip_ws(skip_ws(strip_ci(v, "VALUE")?).strip_prefix('=')?))
    });
    let b = (variable == "use_trash_on_print").then(|| param(line, "SAVE_ZMOD_DATA", "USE_TRASH_ON_PRINT", quoted)).flatten();
    a.into_iter().chain(b)
}

// ifs.file_purge_mode: the purge mode a file's start G-code sets, as
// text: Some("") when it sets none, None when that isn't clear
#[optimize(size)]
fn file_purge_mode(slicer: &Slicer, variable: &str) -> Option<String> {
    if let Some(v) = slicer.saves.iter().flat_map(|l| saved_values(l, variable)).next() {
        return Some(v.to_string());
    }
    for key in START_CODE_KEYS {
        let lines = slicer_lines(slicer.get(key).unwrap_or(""));
        let mut found: Vec<&str> = lines.iter().flat_map(|l| saved_values(l, variable)).collect();
        found.sort_unstable();
        found.dedup();
        match found.as_slice() {
            [] => {}
            [v] => return Some(v.to_string()),
            _ => return None,
        }
    }
    Some(String::new())
}

impl Host {
    // IFS._tools_purge_here: T0 is Kiln's own (ifs.cfg: an IFS_SWAP with no
    // PURGE=), so a change purges as purge_mode_variable says
    #[optimize(size)]
    fn ifs_tools_purge_here(&mut self) -> bool {
        use kiln_config::gcode_commands::Cmd;
        if !self.pkg_j.by_object.contains_key("gcode_macro T0") || !self.printer.has_object("configfile") {
            return false;
        }
        if let Some(e) = self.printer.gcode.handlers(true).get("T0")
            && !matches!(&e.h, Cmd::Macro(alias) if alias == "T0")
        {
            // another module took the command over
            return false;
        }
        let st = self.printer.configfile().borrow().get_status();
        let gcode = st.get("settings").and_then(|s| s.get("gcode_macro t0")).and_then(|s| s.get("gcode")).and_then(|g| g.as_str()).unwrap_or("");
        gcode.contains("IFS_SWAP") && !gcode.contains("PURGE=")
    }

    // IFS._warn_no_flush: a message only, at a print's start
    #[optimize(size)]
    pub(super) fn ifs_warn_no_flush(&mut self) {
        let Some(name) = ifs(self).cfg.purge_mode_variable.clone().filter(|v| !v.is_empty()) else { return };
        let (_, _, used, slicer) = self.ifs_file_filaments();
        let (saved, tools) = (purge_mode(self), ifs(self).tools());
        if let Some(text) = no_flush_text(&slicer, &used, tools, &name, saved)
            && self.ifs_tools_purge_here()
        {
            self.respond_info(&text, true);
        }
    }
}

// IFS._warn_no_flush's decision (saved: the purge mode saved now): the
// text, None when somebody purges or any of it isn't known
#[optimize(size)]
fn no_flush_text(slicer: &Slicer, used: &[String], tools: std::ops::Range<usize>, name: &str, saved: Option<i64>) -> Option<String> {
    let codes: Vec<&str> = CHANGE_CODE_KEYS.iter().filter_map(|k| slicer.get(k)).collect();
    if codes.is_empty() {
        return None;
    }
    let mode = file_purge_mode(slicer, name)?;
    let in_file = !mode.is_empty();
    if if in_file { mode != "2" } else { saved != Some(2) } {
        return None;
    }
    // The prime tower takes the flush, unless the printer's profile keeps
    // it out of there (purge_in_prime_tower 0)
    if TOWER_KEYS.iter().any(|k| slicer.get(k) == Some("1")) && slicer.get(IN_TOWER) != Some("0") {
        return None;
    }
    let lines: Vec<String> = codes.into_iter().chain(FILAMENT_CODE_KEYS.iter().filter_map(|k| slicer.get(k))).flat_map(slicer_lines).collect();
    if code_flushes(&lines) != Some(false) {
        return None;
    }
    let digits = |v: &&str| !v.is_empty() && v.bytes().all(|c| c.is_ascii_digit());
    let many = match CHANGE_COUNT_KEYS.iter().filter_map(|k| slicer.get(k)).find(digits) {
        None => {
            // Only the tools the line names: one filament, no change
            if used_tools(used, tools).into_iter().filter(|&t| t < used.len()).count() < 2 {
                return None;
            }
            "the colour changes".to_string()
        }
        Some(n) => match n.trim_start_matches('0') {
            "" => return None,
            "1" => format!("the {n} colour change"),
            _ => format!("the {n} colour changes"),
        },
    };
    let how = if in_file { "in the slicer's start G-code".to_string() } else { format!("(SAVE_VARIABLE VARIABLE={name} VALUE=1)") };
    Some(format!(
        "IFS: warning: nobody purges at {many} of this print: {name} is 2 (the slicer flushes at the purge box), but the file's filament change G-code has no flush. Set {name} to 1 {how}, so the printer purges at the box."
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    // slicer_lines, code_flushes and file_purge_mode against CPython
    // running ifs.py's (flush_cases.json)
    #[test]
    #[optimize(size)]
    fn flush_cases_as_python() {
        let cases: serde_json::Value = serde_json::from_str(include_str!("flush_cases.json")).unwrap();
        let text = |v: &serde_json::Value| v.as_str().map(str::to_string);
        let mut n = [0; 4];
        for c in cases["codes"].as_array().unwrap() {
            let lines = slicer_lines(c[0].as_str().unwrap());
            let want: Vec<String> = c[1].as_array().unwrap().iter().filter_map(text).collect();
            assert_eq!(lines, want, "slicer_lines {}", c[0]);
            assert_eq!(code_flushes(&lines), c[2].as_bool(), "code_flushes {}", c[0]);
            n[match c[2].as_bool() { Some(true) => 0, Some(false) => 1, None => 2 }] += 1;
        }
        for c in cases["modes"].as_array().unwrap() {
            let mut s = Slicer { saves: c[0].as_array().unwrap().iter().filter_map(text).collect(), ..Default::default() };
            for (k, v) in c[1].as_object().unwrap() {
                assert!(s.set(k, v.as_str().unwrap()));
            }
            assert_eq!(file_purge_mode(&s, c[2].as_str().unwrap()), text(&c[3]), "file_purge_mode {c}");
            n[3] += 1;
        }
        assert!(n.iter().all(|&x| x > 20), "{n:?}");
    }

    // test_ifs.py 18b3's files: the texts, and every case that stays silent
    #[test]
    #[optimize(size)]
    fn no_flush_texts() {
        const NAME: &str = "use_trash_on_print";
        let case = |saves: &[&str], keys: &[(&str, &str)], used: &[&str], saved: Option<i64>| {
            let mut s = Slicer { saves: saves.iter().map(|l| l.to_string()).collect(), ..Default::default() };
            for (k, v) in keys {
                assert!(s.set(k, v), "{k}");
            }
            let used: Vec<String> = used.iter().map(|u| u.to_string()).collect();
            no_flush_text(&s, &used, 0..4, NAME, saved)
        };
        let (code, count, two) = (("change_filament_gcode", "T[next_extruder]"), ("total filament change", "12"), &["100.0", "50.0"][..]);
        let text = |many: &str, how: &str| {
            Some(format!("IFS: warning: nobody purges at {many} of this print: use_trash_on_print is 2 (the slicer flushes at the purge box), but the file's filament change G-code has no flush. Set use_trash_on_print to 1 {how}, so the printer purges at the box."))
        };
        let var = "(SAVE_VARIABLE VARIABLE=use_trash_on_print VALUE=1)";
        assert_eq!(case(&[], &[code, count], two, Some(2)), text("the 12 colour changes", var));
        assert_eq!(case(&[], &[code], two, Some(2)), text("the colour changes", var));
        assert_eq!(case(&[], &[("toolchange_gcode", ""), ("total toolchanges", "1")], two, Some(2)), text("the 1 colour change", var));
        let save = |v: &str| format!("SAVE_VARIABLE VARIABLE=use_trash_on_print VALUE={v}");
        assert_eq!(case(&[&save("2")], &[code, count], two, Some(0)), text("the 12 colour changes", "in the slicer's start G-code"));
        assert_eq!(case(&[], &[code, count, ("enable_prime_tower", "1"), (IN_TOWER, "0")], two, Some(2)), text("the 12 colour changes", var));
        for saved in [Some(0), Some(1), None] {
            assert_eq!(case(&[], &[code, count], two, saved), None);
        }
        assert_eq!(case(&[&save("1")], &[code, count], two, Some(2)), None);
        assert_eq!(case(&[&save("[mode]")], &[code, count], two, Some(2)), None);
        for keys in [
            &[("change_filament_gcode", "_GOTO_TRASH\\nG1 E50"), count][..],
            &[("change_filament_gcode", "T1\\nMY_PURGE"), count],
            &[code, count, ("filament_start_gcode", "\"\";\"G1 E40 F300\\n\"")],
            &[count],
            &[code, count, ("wipe_tower", "1")],
            &[code, ("total filament change", "0")],
        ] {
            assert_eq!(case(&[], keys, two, Some(2)), None, "{keys:?}");
        }
        assert_eq!(case(&[], &[code], &["100.0", "0.0"], Some(2)), None);
        assert_eq!(case(&[], &[code], &[], Some(2)), None);
    }
}
