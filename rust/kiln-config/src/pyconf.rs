//! Python 3.14's `configparser.RawConfigParser` as klippy creates it
//! (configfile.py `_create_fileconfig`): `strict=False`,
//! `inline_comment_prefixes=(';', '#')`, and the defaults: delimiters `=`
//! and `:`, full-line comments `#` and `;`, `empty_lines_in_values=True`,
//! no values without a delimiter, option names lowercased, no
//! interpolation, a `[DEFAULT]` section whose options every section has.
//! Error texts as configparser's.

use crate::py::{self, repr_str};

/// configparser.Error (and subclasses): the message is what `str(e)` gives.
#[derive(Clone, Debug, PartialEq)]
pub struct ParseError(pub String);

/// Insertion-ordered string map (Python dict).
#[derive(Clone, Debug)]
pub struct OrderedMap<V> {
    keys: Vec<String>,
    map: std::collections::HashMap<String, V>,
}

impl<V> Default for OrderedMap<V> {
    fn default() -> Self {
        OrderedMap::new()
    }
}

impl<V> OrderedMap<V> {
    pub fn new() -> Self {
        OrderedMap { keys: Vec::new(), map: std::collections::HashMap::new() }
    }
    pub fn get(&self, k: &str) -> Option<&V> {
        self.map.get(k)
    }
    pub fn get_mut(&mut self, k: &str) -> Option<&mut V> {
        self.map.get_mut(k)
    }
    pub fn contains(&self, k: &str) -> bool {
        self.map.contains_key(k)
    }
    /// dict[k] = v (keeps the first insertion position)
    pub fn insert(&mut self, k: &str, v: V) {
        if self.map.insert(k.to_string(), v).is_none() {
            self.keys.push(k.to_string());
        }
    }
    pub fn remove(&mut self, k: &str) -> Option<V> {
        let v = self.map.remove(k)?;
        self.keys.retain(|x| x != k);
        Some(v)
    }
    pub fn keys(&self) -> impl Iterator<Item = &String> {
        self.keys.iter()
    }
    pub fn iter(&self) -> impl Iterator<Item = (&String, &V)> {
        self.keys.iter().map(|k| (k, &self.map[k]))
    }
    pub fn len(&self) -> usize {
        self.keys.len()
    }
    pub fn is_empty(&self) -> bool {
        self.keys.is_empty()
    }
}

/// A value while a file is read (lines, joined at the end) or after.
#[derive(Clone, Debug)]
enum Val {
    Lines(Vec<String>),
    Str(String),
}

const DEFAULTSECT: &str = "DEFAULT";

#[derive(Clone, Debug, Default)]
pub struct RawConfigParser {
    sections: OrderedMap<OrderedMap<Val>>,
    defaults: OrderedMap<Val>,
    /// kiln-config only (stage 17, refusal texts): where each section's
    /// first header is, "FILE:LINE" and the files that included it
    pub origins: Vec<(String, String)>,
}

/// configparser `_Line`: the raw line, and `clean` (stripped, comments off)
struct Line<'a> {
    raw: &'a str,
    clean: String,
    has_comments: bool,
}

/// configparser `_CommentSpec.strip` for prefixes `#`, `;` (full line) and
/// `;`, `#` (inline: at the start or after whitespace): the text before
/// the leftmost match, right-stripped.
fn comment_strip(text: &str) -> String {
    let mut prev_space = true; // `^` counts as a match start
    for (i, c) in text.char_indices() {
        if c == '#' || c == ';' {
            if i == 0 {
                return String::new();
            }
            if prev_space {
                // the match starts at the whitespace before the prefix
                let start = text[..i].char_indices().last().map(|(j, _)| j).unwrap_or(0);
                return py::rstrip(&text[..start]).to_string();
            }
        }
        prev_space = py::isspace(c);
    }
    py::rstrip(text).to_string()
}

impl<'a> Line<'a> {
    fn new(raw: &'a str) -> Line<'a> {
        let trimmed = py::strip(raw);
        let clean = comment_strip(trimmed);
        let has_comments = trimmed != clean;
        Line { raw, clean, has_comments }
    }
}

/// `SECTCRE.match(clean)`: `\[(?P<header>.+)\]` from the start; greedy,
/// so the header runs to the last `]`.
fn match_section(clean: &str) -> Option<&str> {
    if !clean.starts_with('[') {
        return None;
    }
    let end = clean.rfind(']')?;
    if end < 2 {
        return None;
    }
    let header = &clean[1..end];
    // `.` doesn't match a newline (clean has none: lines are split on it)
    if header.contains('\n') {
        return None;
    }
    Some(header)
}

/// `OPTCRE.match(clean)`: option (words without `=`/`:`), delimiter,
/// value. The option is the text before the first delimiter, right-
/// stripped; the value the rest, stripped. None if there is no delimiter.
fn match_option(clean: &str) -> Option<(String, String)> {
    let pos = clean.find(['=', ':'])?;
    let option = py::rstrip(&clean[..pos]).to_string();
    let value = py::strip(&clean[pos + 1..]).to_string();
    Some((option, value))
}

struct ReadState {
    cursect: Option<Option<String>>, // Some(None) = DEFAULT
    sectname: Option<String>,
    optname: Option<String>,
    lineno: usize,
    indent_level: usize,
    cur_indent_level: usize,
    errors: Vec<(usize, String)>,
}

impl RawConfigParser {
    /// Where section `name`'s first header is: "FILE:LINE (included from
    /// FILE:LINE, ...)" (None: no header read from a file, e.g. a default)
    pub fn origin(&self, name: &str) -> Option<&str> {
        self.origins.iter().find(|(s, _)| s == name).map(|(_, o)| o.as_str())
    }

    pub fn new() -> RawConfigParser {
        RawConfigParser::default()
    }

    /// `read_file(f, source)` / `read_string`: parse `data` (lines split
    /// on '\n', as io.StringIO iterates).
    pub fn read_string(&mut self, data: &str, fpname: &str) -> Result<(), ParseError> {
        let r = self.read_inner(data, fpname);
        self.join_multiline_values();
        r
    }

    fn cursect_mut(&mut self, st: &ReadState) -> Option<&mut OrderedMap<Val>> {
        match &st.cursect {
            None => None,
            Some(None) => Some(&mut self.defaults),
            Some(Some(name)) => self.sections.get_mut(name),
        }
    }

    // configparser.RawConfigParser._read_inner
    fn read_inner(&mut self, data: &str, fpname: &str) -> Result<(), ParseError> {
        let mut st = ReadState {
            cursect: None,
            sectname: None,
            optname: None,
            lineno: 0,
            indent_level: 0,
            cur_indent_level: 0,
            errors: Vec::new(),
        };
        // io.StringIO iteration: lines keep their '\n'
        let mut lines: Vec<&str> = data.split_inclusive('\n').collect();
        if data.is_empty() {
            lines.clear();
        }
        for (i, raw) in lines.into_iter().enumerate() {
            st.lineno = i + 1;
            let line = Line::new(raw);
            if line.clean.is_empty() {
                // empty_lines_in_values: keep the empty line in the value,
                // unless the line had a comment
                if !line.has_comments
                    && st.optname.as_deref().is_some_and(|o| !o.is_empty())
                {
                    let opt = st.optname.clone().unwrap();
                    if let Some(sect) = self.cursect_mut(&st)
                        && let Some(Val::Lines(v)) = sect.get_mut(&opt)
                    {
                        v.push(String::new());
                    }
                }
                continue;
            }
            st.cur_indent_level = raw.chars().position(|c| !py::isspace(c)).unwrap_or(0);
            // _handle_continuation_line
            let is_continue = st.cursect.is_some()
                && st.optname.as_deref().is_some_and(|o| !o.is_empty())
                && st.cur_indent_level > st.indent_level;
            if is_continue {
                let opt = st.optname.clone().unwrap();
                if let Some(sect) = self.cursect_mut(&st) {
                    match sect.get_mut(&opt) {
                        Some(Val::Lines(v)) => v.push(line.clean.clone()),
                        Some(v @ Val::Str(_)) => {
                            // not reachable: options set in this read are lists
                            let Val::Str(s) = v.clone() else { unreachable!() };
                            *v = Val::Lines(vec![s, line.clean.clone()]);
                        }
                        None => {}
                    }
                }
                continue;
            }
            // _handle_rest
            st.indent_level = st.cur_indent_level;
            match match_section(&line.clean) {
                Some(header) => self.handle_header(&mut st, header),
                None => {
                    if st.cursect.is_none() {
                        return Err(ParseError(format!(
                            "File contains no section headers.\nfile: {}, line: {}\n{}",
                            repr_str(fpname),
                            st.lineno,
                            repr_str(line.raw)
                        )));
                    }
                    self.handle_option(&mut st, &line);
                }
            }
        }
        if st.errors.is_empty() {
            return Ok(());
        }
        let mut msg = format!("Source contains parsing errors: {}", repr_str(fpname));
        for (lineno, l) in &st.errors {
            msg.push_str(&format!("\n\t[line {:2}]: {}", lineno, repr_str(l)));
        }
        Err(ParseError(msg))
    }

    // configparser.RawConfigParser._handle_header (strict=False: an
    // existing section continues)
    fn handle_header(&mut self, st: &mut ReadState, sectname: &str) {
        st.sectname = Some(sectname.to_string());
        if self.sections.contains(sectname) {
            st.cursect = Some(Some(sectname.to_string()));
        } else if sectname == DEFAULTSECT {
            st.cursect = Some(None);
        } else {
            self.sections.insert(sectname, OrderedMap::new());
            st.cursect = Some(Some(sectname.to_string()));
        }
        st.optname = None;
    }

    // configparser.RawConfigParser._handle_option
    fn handle_option(&mut self, st: &mut ReadState, line: &Line) {
        st.indent_level = st.cur_indent_level;
        let Some((option, value)) = match_option(&line.clean) else {
            st.errors.push((st.lineno, line.raw.to_string()));
            return;
        };
        if option.is_empty() {
            st.errors.push((st.lineno, line.raw.to_string()));
        }
        let optname = py::lower(py::rstrip(&option));
        st.optname = Some(optname.clone());
        if let Some(sect) = self.cursect_mut(st) {
            sect.insert(&optname, Val::Lines(vec![value]));
        }
    }

    // configparser.RawConfigParser._join_multiline_values
    fn join_multiline_values(&mut self) {
        fn join(opts: &mut OrderedMap<Val>) {
            let keys: Vec<String> = opts.keys().cloned().collect();
            for k in keys {
                let v = opts.get_mut(&k).unwrap();
                if let Val::Lines(lines) = v {
                    *v = Val::Str(py::rstrip(&lines.join("\n")).to_string());
                }
            }
        }
        join(&mut self.defaults);
        let names: Vec<String> = self.sections.keys().cloned().collect();
        for n in names {
            join(self.sections.get_mut(&n).unwrap());
        }
    }

    /// `sections()`: names in file order, without DEFAULT
    pub fn sections(&self) -> Vec<String> {
        self.sections.keys().cloned().collect()
    }

    pub fn has_section(&self, section: &str) -> bool {
        self.sections.contains(section)
    }

    /// `options(section)`: the section's options, then DEFAULT's;
    /// NoSectionError if missing
    pub fn options(&self, section: &str) -> Result<Vec<String>, ParseError> {
        let Some(s) = self.sections.get(section) else {
            return Err(ParseError(format!("No section: {}", repr_str(section))));
        };
        let mut out: Vec<String> = s.keys().cloned().collect();
        for k in self.defaults.keys() {
            if !s.contains(k) {
                out.push(k.clone());
            }
        }
        Ok(out)
    }

    /// `has_option(section, option)`
    pub fn has_option(&self, section: &str, option: &str) -> bool {
        let option = py::lower(option);
        if section.is_empty() || section == DEFAULTSECT {
            return self.defaults.contains(&option);
        }
        match self.sections.get(section) {
            None => false,
            Some(s) => s.contains(&option) || self.defaults.contains(&option),
        }
    }

    /// `get(section, option)` (raw): NoSectionError / NoOptionError
    pub fn get(&self, section: &str, option: &str) -> Result<String, ParseError> {
        let sect = match self.sections.get(section) {
            Some(s) => Some(s),
            None if section == DEFAULTSECT => None,
            None => return Err(ParseError(format!("No section: {}", repr_str(section)))),
        };
        let opt = py::lower(option);
        let v = sect.and_then(|s| s.get(&opt)).or_else(|| self.defaults.get(&opt));
        match v {
            Some(Val::Str(s)) => Ok(s.clone()),
            Some(Val::Lines(l)) => Ok(l.join("\n")),
            None => Err(ParseError(format!(
                "No option {} in section: {}",
                repr_str(&opt),
                repr_str(section)
            ))),
        }
    }

    /// `add_section(section)`
    pub fn add_section(&mut self, section: &str) -> Result<(), ParseError> {
        if section == DEFAULTSECT {
            return Err(ParseError(format!("Invalid section name: {}", repr_str(section))));
        }
        if self.sections.contains(section) {
            return Err(ParseError(format!("Section {} already exists", repr_str(section))));
        }
        self.sections.insert(section, OrderedMap::new());
        Ok(())
    }

    /// `set(section, option, value)`
    pub fn set(&mut self, section: &str, option: &str, value: &str) -> Result<(), ParseError> {
        let opt = py::lower(option);
        if section.is_empty() || section == DEFAULTSECT {
            self.defaults.insert(&opt, Val::Str(value.to_string()));
            return Ok(());
        }
        match self.sections.get_mut(section) {
            Some(s) => {
                s.insert(&opt, Val::Str(value.to_string()));
                Ok(())
            }
            None => Err(ParseError(format!("No section: {}", repr_str(section)))),
        }
    }

    pub fn remove_section(&mut self, section: &str) -> bool {
        self.sections.remove(section).is_some()
    }

    /// `write(fp)` with space around delimiters: `[sect]`, `key = value`
    /// (continuation lines as "\n\t"), a blank line after each section.
    pub fn write(&self) -> String {
        fn section(out: &mut String, name: &str, items: &OrderedMap<Val>) {
            out.push_str(&format!("[{name}]\n"));
            for (k, v) in items.iter() {
                let v = match v {
                    Val::Str(s) => s.clone(),
                    Val::Lines(l) => l.join("\n"),
                };
                let v = v.replace("\r\n", "\n").replace('\r', "\n").replace('\n', "\n\t");
                out.push_str(&format!("{k} = {v}\n"));
            }
            out.push('\n');
        }
        let mut out = String::new();
        if !self.defaults.is_empty() {
            section(&mut out, DEFAULTSECT, &self.defaults);
        }
        for (name, items) in self.sections.iter() {
            section(&mut out, name, items);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(s: &str) -> Result<RawConfigParser, ParseError> {
        let mut p = RawConfigParser::new();
        p.read_string(s, "f.cfg")?;
        Ok(p)
    }

    #[test]
    fn basic_and_multiline() {
        let p = parse("[a]\nX: 1 ; c\ny = two words\ng:\n  G28\n\n  G1 X1\n  ; c\n\nz: 3\n").unwrap();
        assert_eq!(p.sections(), vec!["a"]);
        assert_eq!(p.get("a", "x").unwrap(), "1");
        assert_eq!(p.get("a", "y").unwrap(), "two words");
        assert_eq!(p.get("a", "g").unwrap(), "\nG28\n\nG1 X1");
        assert_eq!(p.get("a", "z").unwrap(), "3");
        assert_eq!(p.options("a").unwrap(), vec!["x", "y", "g", "z"]);
    }

    #[test]
    fn headers() {
        let p = parse("[a b] tail\nk:v\n[x]y]\n[a b]\nk2: w\n").unwrap();
        assert_eq!(p.sections(), vec!["a b", "x]y"]);
        assert_eq!(p.options("a b").unwrap(), vec!["k", "k2"]);
    }

    #[test]
    fn defaults_section() {
        let p = parse("[DEFAULT]\nd: 1\n[s]\nk: 2\n").unwrap();
        assert_eq!(p.sections(), vec!["s"]);
        assert!(p.has_option("s", "d"));
        assert_eq!(p.options("s").unwrap(), vec!["k", "d"]);
    }

    #[test]
    fn errors() {
        let e = parse("k: v\n").unwrap_err();
        assert_eq!(e.0, "File contains no section headers.\nfile: 'f.cfg', line: 1\n'k: v\\n'");
        let e = parse("[s]\njunk\nk: v\n: x\n").unwrap_err();
        assert_eq!(e.0, "Source contains parsing errors: 'f.cfg'\n\t[line  2]: 'junk\\n'\n\t[line  4]: ': x\\n'");
    }

    #[test]
    fn inline_comment_needs_space() {
        let p = parse("[s]\na: x;y\nb: x ;y\nc: ;y\n").unwrap();
        assert_eq!(p.get("s", "a").unwrap(), "x;y");
        assert_eq!(p.get("s", "b").unwrap(), "x");
        assert_eq!(p.get("s", "c").unwrap(), "");
    }
}
