//! Python's `ast.literal_eval` followed by `json.dumps` (gcode_macro's
//! `variable_*` options): numbers, strings, True/False/None, lists,
//! tuples, dicts, sets; the value as JSON. Valid literals parse as in
//! Python; the error texts for invalid ones are close but not always
//! Python's (SyntaxError details, and "malformed node" names an AST
//! object address Python prints and this can't).

use serde_json::{Map, Value as Json};

#[derive(Debug, Clone, PartialEq)]
enum Lit {
    None,
    Bool(bool),
    Int(i128),
    Float(f64),
    Complex,
    Str(String),
    Bytes,
    List(Vec<Lit>),
    Tuple(Vec<Lit>),
    Set(Vec<Lit>),
    Dict(Vec<(Lit, Lit)>),
}

pub enum LitError {
    /// SyntaxError: its str()
    Syntax(String),
    /// ValueError from literal_eval (malformed node)
    Value(String),
    /// TypeError from json.dumps
    Type(String),
}

impl LitError {
    pub fn msg(&self) -> &str {
        match self {
            LitError::Syntax(s) | LitError::Value(s) | LitError::Type(s) => s,
        }
    }
}

struct P<'a> {
    s: Vec<char>,
    i: usize,
    depth: usize,
    _src: &'a str,
}

fn syntax(line: usize) -> LitError {
    LitError::Syntax(format!("invalid syntax (<unknown>, line {line})"))
}

impl P<'_> {
    fn line(&self) -> usize {
        1 + self.s[..self.i.min(self.s.len())].iter().filter(|&&c| c == '\n').count()
    }
    /// skip spaces (and newlines inside brackets, and `\` line joins)
    fn ws(&mut self) {
        while self.i < self.s.len() {
            let c = self.s[self.i];
            if c == ' ' || c == '\t' || c == '\x0c' {
                self.i += 1;
            } else if (c == '\n' || c == '\r') && self.depth > 0 {
                self.i += 1;
            } else if c == '\\' && self.s.get(self.i + 1) == Some(&'\n') {
                self.i += 2;
            } else {
                break;
            }
        }
    }
    fn peek(&self) -> Option<char> {
        self.s.get(self.i).copied()
    }
    fn eat(&mut self, c: char) -> bool {
        self.ws();
        if self.peek() == Some(c) {
            self.i += 1;
            true
        } else {
            false
        }
    }

    fn expr(&mut self) -> Result<Lit, LitError> {
        // a top-level tuple without parentheses: "1, 2"
        let first = self.value()?;
        self.ws();
        if self.depth == 0 && self.peek() == Some(',') {
            let mut items = vec![first];
            while self.eat(',') {
                self.ws();
                if self.peek().is_none() || self.peek() == Some('\n') {
                    break;
                }
                items.push(self.value()?);
            }
            return Ok(Lit::Tuple(items));
        }
        Ok(first)
    }

    fn seq(&mut self, close: char) -> Result<(Vec<Lit>, bool), LitError> {
        // items up to `close`; whether a comma was seen
        self.depth += 1;
        let mut items = Vec::new();
        let mut comma = false;
        loop {
            if self.eat(close) {
                break;
            }
            items.push(self.value()?);
            if self.eat(',') {
                comma = true;
                continue;
            }
            if self.eat(close) {
                break;
            }
            return Err(syntax(self.line()));
        }
        self.depth -= 1;
        Ok((items, comma))
    }

    fn value(&mut self) -> Result<Lit, LitError> {
        self.ws();
        let Some(c) = self.peek() else { return Err(syntax(self.line())) };
        // unary + / -
        if c == '-' || c == '+' {
            self.i += 1;
            let v = self.value()?;
            return match v {
                Lit::Int(i) => Ok(Lit::Int(if c == '-' { -i } else { i })),
                Lit::Float(f) => Ok(Lit::Float(if c == '-' { -f } else { f })),
                Lit::Complex => Ok(Lit::Complex),
                Lit::Bool(_) => Err(LitError::Value("malformed node or string on line 1: <ast.UnaryOp object>".into())),
                _ => Err(LitError::Value("malformed node or string on line 1: <ast.UnaryOp object>".into())),
            };
        }
        let v = match c {
            '[' => {
                self.i += 1;
                Lit::List(self.seq(']')?.0)
            }
            '(' => {
                self.i += 1;
                let (items, comma) = self.seq(')')?;
                if items.len() == 1 && !comma { items.into_iter().next().unwrap() } else { Lit::Tuple(items) }
            }
            '{' => {
                self.i += 1;
                self.depth += 1;
                if self.eat('}') {
                    self.depth -= 1;
                    Lit::Dict(Vec::new())
                } else {
                    let k = self.value()?;
                    if self.eat(':') {
                        let v = self.value()?;
                        let mut d = vec![(k, v)];
                        loop {
                            if self.eat('}') {
                                break;
                            }
                            if !self.eat(',') {
                                return Err(syntax(self.line()));
                            }
                            if self.eat('}') {
                                break;
                            }
                            let k = self.value()?;
                            if !self.eat(':') {
                                return Err(syntax(self.line()));
                            }
                            let v = self.value()?;
                            d.push((k, v));
                        }
                        self.depth -= 1;
                        Lit::Dict(d)
                    } else {
                        let mut items = vec![k];
                        loop {
                            if self.eat('}') {
                                break;
                            }
                            if !self.eat(',') {
                                return Err(syntax(self.line()));
                            }
                            if self.eat('}') {
                                break;
                            }
                            items.push(self.value()?);
                        }
                        self.depth -= 1;
                        Lit::Set(items)
                    }
                }
            }
            c if c.is_ascii_digit() || (c == '.' && self.s.get(self.i + 1).is_some_and(|d| d.is_ascii_digit())) => self.number()?,
            c if c.is_alphabetic() || c == '_' => {
                let start = self.i;
                while self.peek().is_some_and(|c| c.is_alphanumeric() || c == '_') {
                    self.i += 1;
                }
                let word: String = self.s[start..self.i].iter().collect();
                if matches!(self.peek(), Some('\'' | '"')) {
                    let w = word.to_lowercase();
                    if ["r", "u", "b", "br", "rb", "f", "fr", "rf"].contains(&w.as_str()) {
                        return self.strings(&w);
                    }
                    return Err(syntax(self.line()));
                }
                match word.as_str() {
                    "True" => Lit::Bool(true),
                    "False" => Lit::Bool(false),
                    "None" => Lit::None,
                    _ => return Err(LitError::Value("malformed node or string on line 1: <ast.Name object>".into())),
                }
            }
            '\'' | '"' => return self.strings(""),
            _ => return Err(syntax(self.line())),
        };
        self.ws();
        // complex: a + bj
        if matches!(v, Lit::Int(_) | Lit::Float(_) | Lit::Complex) && matches!(self.peek(), Some('+' | '-')) && self.depth > 0 {
            let save = self.i;
            self.i += 1;
            if let Ok(Lit::Complex) = self.value() {
                return Ok(Lit::Complex);
            }
            self.i = save;
        }
        Ok(v)
    }

    fn number(&mut self) -> Result<Lit, LitError> {
        let start = self.i;
        let l = self.line();
        let s: String;
        if self.peek() == Some('0') && matches!(self.s.get(self.i + 1), Some('x' | 'X' | 'o' | 'O' | 'b' | 'B')) {
            let radix = match self.s[self.i + 1].to_ascii_lowercase() {
                'x' => 16,
                'o' => 8,
                _ => 2,
            };
            self.i += 2;
            let ds = self.i;
            while self.peek().is_some_and(|c| c.is_ascii_alphanumeric() || c == '_') {
                self.i += 1;
            }
            let digits: String = self.s[ds..self.i].iter().filter(|&&c| c != '_').collect();
            return i128::from_str_radix(&digits, radix).map(Lit::Int).map_err(|_| syntax(l));
        }
        while self.peek().is_some_and(|c| c.is_ascii_digit() || c == '_' || c == '.') {
            self.i += 1;
        }
        if matches!(self.peek(), Some('e' | 'E')) {
            self.i += 1;
            if matches!(self.peek(), Some('+' | '-')) {
                self.i += 1;
            }
            while self.peek().is_some_and(|c| c.is_ascii_digit() || c == '_') {
                self.i += 1;
            }
        }
        s = self.s[start..self.i].iter().collect();
        if matches!(self.peek(), Some('j' | 'J')) {
            self.i += 1;
            return Ok(Lit::Complex);
        }
        if self.peek().is_some_and(|c| c.is_alphanumeric() || c == '_') {
            return Err(syntax(l));
        }
        if s.contains(['.', 'e', 'E']) {
            crate::py::parse_float(&s).map(Lit::Float).map_err(|_| syntax(l))
        } else {
            let digits: String = s.chars().filter(|&c| c != '_').collect();
            if digits.len() > 1 && digits.starts_with('0') && digits.chars().any(|c| c != '0') {
                return Err(syntax(l));
            }
            crate::py::parse_int(&s).map(Lit::Int).map_err(|_| syntax(l))
        }
    }

    /// One or more adjacent string literals (implicitly joined).
    fn strings(&mut self, prefix: &str) -> Result<Lit, LitError> {
        let mut out = String::new();
        let mut bytes = prefix.contains('b');
        let mut prefix = prefix.to_string();
        loop {
            if prefix.contains('f') {
                return Err(LitError::Value("malformed node or string on line 1: <ast.JoinedStr object>".into()));
            }
            out.push_str(&self.one_string(prefix.contains('r'))?);
            self.ws();
            // another literal follows?
            let save = self.i;
            let mut np = String::new();
            while self.peek().is_some_and(|c| c.is_ascii_alphabetic()) && np.len() < 2 {
                np.push(self.peek().unwrap().to_ascii_lowercase());
                self.i += 1;
            }
            if matches!(self.peek(), Some('\'' | '"')) && ["", "r", "u", "b", "br", "rb", "f", "fr", "rf"].contains(&np.as_str()) {
                if np.contains('b') != bytes {
                    return Err(LitError::Syntax("cannot mix bytes and nonbytes literals (<unknown>, line 1)".into()));
                }
                bytes = np.contains('b');
                prefix = np;
                continue;
            }
            self.i = save;
            break;
        }
        Ok(if bytes { Lit::Bytes } else { Lit::Str(out) })
    }

    fn one_string(&mut self, raw: bool) -> Result<String, LitError> {
        let q = self.peek().unwrap();
        let l = self.line();
        let triple = self.s.get(self.i + 1) == Some(&q) && self.s.get(self.i + 2) == Some(&q);
        self.i += if triple { 3 } else { 1 };
        let mut out = String::new();
        loop {
            let Some(c) = self.peek() else {
                return Err(LitError::Syntax(if triple {
                    format!("unterminated triple-quoted string literal (detected at line {}) (<unknown>, line {l})", self.line())
                } else {
                    format!("unterminated string literal (detected at line {l}) (<unknown>, line {l})")
                }));
            };
            if c == q {
                if !triple {
                    self.i += 1;
                    return Ok(out);
                }
                if self.s.get(self.i + 1) == Some(&q) && self.s.get(self.i + 2) == Some(&q) {
                    self.i += 3;
                    return Ok(out);
                }
            }
            if c == '\n' && !triple {
                return Err(LitError::Syntax(format!("unterminated string literal (detected at line {l}) (<unknown>, line {l})")));
            }
            self.i += 1;
            if c == '\\' {
                let Some(e) = self.peek() else { continue };
                self.i += 1;
                if raw {
                    out.push('\\');
                    out.push(e);
                    continue;
                }
                match e {
                    '\n' => {}
                    'n' => out.push('\n'),
                    't' => out.push('\t'),
                    'r' => out.push('\r'),
                    '0'..='7' => {
                        let mut v = e.to_digit(8).unwrap();
                        for _ in 0..2 {
                            if let Some(d) = self.peek().and_then(|c| c.to_digit(8)) {
                                v = v * 8 + d;
                                self.i += 1;
                            }
                        }
                        out.push(char::from_u32(v).unwrap_or('\u{fffd}'));
                    }
                    'x' | 'u' | 'U' => {
                        let n = match e { 'x' => 2, 'u' => 4, _ => 8 };
                        let hex: String = self.s[self.i..(self.i + n).min(self.s.len())].iter().collect();
                        self.i += n;
                        match u32::from_str_radix(&hex, 16).ok().and_then(char::from_u32) {
                            Some(ch) if hex.len() == n => out.push(ch),
                            _ => return Err(LitError::Syntax(format!("(unicode error) 'unicodeescape' codec can't decode bytes (<unknown>, line {l})"))),
                        }
                    }
                    'a' => out.push('\x07'),
                    'b' => out.push('\x08'),
                    'f' => out.push('\x0c'),
                    'v' => out.push('\x0b'),
                    '\\' | '\'' | '"' => out.push(e),
                    e => {
                        out.push('\\');
                        out.push(e);
                    }
                }
            } else {
                out.push(c);
            }
        }
    }
}

fn to_json(v: &Lit) -> Result<Json, LitError> {
    Ok(match v {
        Lit::None => Json::Null,
        Lit::Bool(b) => Json::Bool(*b),
        Lit::Int(i) => match i64::try_from(*i) {
            Ok(i) => Json::from(i),
            Err(_) => Json::from(*i as f64),
        },
        Lit::Float(f) => serde_json::Number::from_f64(*f).map(Json::Number).unwrap_or(Json::Null),
        Lit::Complex => return Err(LitError::Type("Object of type complex is not JSON serializable".into())),
        Lit::Bytes => return Err(LitError::Type("Object of type bytes is not JSON serializable".into())),
        Lit::Set(_) => return Err(LitError::Type("Object of type set is not JSON serializable".into())),
        Lit::Str(s) => Json::from(s.as_str()),
        Lit::List(v) | Lit::Tuple(v) => Json::Array(v.iter().map(to_json).collect::<Result<_, _>>()?),
        Lit::Dict(d) => {
            let mut m = Map::new();
            for (k, v) in d {
                let key = match k {
                    Lit::Str(s) => s.clone(),
                    Lit::Int(i) => i.to_string(),
                    Lit::Float(f) => crate::py::float_repr(*f),
                    Lit::Bool(true) => "true".into(),
                    Lit::Bool(false) => "false".into(),
                    Lit::None => "null".into(),
                    _ => return Err(LitError::Type(format!("keys must be str, int, float, bool or None, not {}", type_name(k)))),
                };
                m.insert(key, to_json(v)?);
            }
            Json::Object(m)
        }
    })
}

fn type_name(v: &Lit) -> &'static str {
    match v {
        Lit::Tuple(_) => "tuple",
        Lit::List(_) => "list",
        Lit::Dict(_) => "dict",
        Lit::Set(_) => "set",
        Lit::Bytes => "bytes",
        Lit::Complex => "complex",
        _ => "object",
    }
}

/// `json.dumps(ast.literal_eval(text))`'s value, or the error.
pub fn literal_eval_json(text: &str) -> Result<Json, LitError> {
    // literal_eval: lstrip(" \t") then parse in eval mode
    let t = text.trim_start_matches([' ', '\t']);
    let mut p = P { s: t.chars().collect(), i: 0, depth: 0, _src: text };
    // leading blank lines are fine in eval mode
    while matches!(p.peek(), Some('\n' | '\r' | ' ' | '\t')) {
        p.i += 1;
    }
    let v = p.expr()?;
    // only whitespace (and newlines) may follow
    while matches!(p.peek(), Some(' ' | '\t' | '\n' | '\r' | '\x0c')) {
        p.i += 1;
    }
    if p.i < p.s.len() {
        return Err(syntax(p.line()));
    }
    to_json(&v)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ok(s: &str) -> Json {
        literal_eval_json(s).unwrap_or_else(|e| panic!("{s}: {}", e.msg()))
    }

    #[test]
    fn values() {
        assert_eq!(ok("5"), Json::from(5));
        assert_eq!(ok(" -2.5"), Json::from(-2.5));
        assert_eq!(ok("'a'"), Json::from("a"));
        assert_eq!(ok("\"a\" 'b'"), Json::from("ab"));
        assert_eq!(ok("True"), Json::from(true));
        assert_eq!(ok("None"), Json::Null);
        assert_eq!(ok("[1, 'x', (2, 3)]"), serde_json::json!([1, "x", [2, 3]]));
        assert_eq!(ok("{'a': 1, 2: [None]}"), serde_json::json!({"a": 1, "2": [null]}));
        assert_eq!(ok("\n[1,\n 2]\n"), serde_json::json!([1, 2]));
        assert_eq!(ok("0x10"), Json::from(16));
        assert_eq!(ok("1_000"), Json::from(1000));
        assert_eq!(ok("1, 2"), serde_json::json!([1, 2]));
        assert_eq!(ok("()"), serde_json::json!([]));
    }

    #[test]
    fn errors() {
        assert!(matches!(literal_eval_json("abc"), Err(LitError::Value(_))));
        assert!(matches!(literal_eval_json("{1, 2}"), Err(LitError::Type(_))));
        assert!(matches!(literal_eval_json("[1,"), Err(LitError::Syntax(_))));
        assert!(matches!(literal_eval_json("1 2"), Err(LitError::Syntax(_))));
        assert!(matches!(literal_eval_json(""), Err(LitError::Syntax(_))));
    }
}
