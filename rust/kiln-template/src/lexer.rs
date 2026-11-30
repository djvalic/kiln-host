//! jinja2/lexer.py (Jinja2 3.1.6) under Klipper's environment:
//! `Environment('{%', '%}', '{', '}')`, comments `{# #}`, no line
//! statements, trim_blocks and lstrip_blocks off, keep_trailing_newline
//! off. The `-` after `{` (and before `}`) is Jinja's whitespace control:
//! `{-7//2}` is `7//2` with the whitespace before it stripped.
//!
//! Python's lexer is a generator the parser pulls from, so a lexer error
//! is raised only when the parser asks for that token. `tokenize` lexes
//! up to the first error and keeps it; the token stream raises it when
//! the parser reaches it, the same moment.

use crate::error::SyntaxError;
use kiln_py::{is_space, repr_str};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    Add,
    Sub,
    Div,
    FloorDiv,
    Mul,
    Mod,
    Pow,
    Tilde,
    LBracket,
    RBracket,
    LParen,
    RParen,
    LBrace,
    RBrace,
    Eq,
    Ne,
    Gt,
    GtEq,
    Lt,
    LtEq,
    Assign,
    Dot,
    Colon,
    Pipe,
    Comma,
    Semicolon,
}

impl Op {
    pub fn text(self) -> &'static str {
        match self {
            Op::Add => "+",
            Op::Sub => "-",
            Op::Div => "/",
            Op::FloorDiv => "//",
            Op::Mul => "*",
            Op::Mod => "%",
            Op::Pow => "**",
            Op::Tilde => "~",
            Op::LBracket => "[",
            Op::RBracket => "]",
            Op::LParen => "(",
            Op::RParen => ")",
            Op::LBrace => "{",
            Op::RBrace => "}",
            Op::Eq => "==",
            Op::Ne => "!=",
            Op::Gt => ">",
            Op::GtEq => ">=",
            Op::Lt => "<",
            Op::LtEq => "<=",
            Op::Assign => "=",
            Op::Dot => ".",
            Op::Colon => ":",
            Op::Pipe => "|",
            Op::Comma => ",",
            Op::Semicolon => ";",
        }
    }
    /// the token type name (lexer.py's TOKEN_* strings)
    pub fn type_name(self) -> &'static str {
        match self {
            Op::Add => "add",
            Op::Sub => "sub",
            Op::Div => "div",
            Op::FloorDiv => "floordiv",
            Op::Mul => "mul",
            Op::Mod => "mod",
            Op::Pow => "pow",
            Op::Tilde => "tilde",
            Op::LBracket => "lbracket",
            Op::RBracket => "rbracket",
            Op::LParen => "lparen",
            Op::RParen => "rparen",
            Op::LBrace => "lbrace",
            Op::RBrace => "rbrace",
            Op::Eq => "eq",
            Op::Ne => "ne",
            Op::Gt => "gt",
            Op::GtEq => "gteq",
            Op::Lt => "lt",
            Op::LtEq => "lteq",
            Op::Assign => "assign",
            Op::Dot => "dot",
            Op::Colon => "colon",
            Op::Pipe => "pipe",
            Op::Comma => "comma",
            Op::Semicolon => "semicolon",
        }
    }
}

// lexer.py operator_re: longest first
const OPERATORS: [(&str, Op); 26] = [
    ("//", Op::FloorDiv),
    ("**", Op::Pow),
    ("==", Op::Eq),
    ("!=", Op::Ne),
    (">=", Op::GtEq),
    ("<=", Op::LtEq),
    ("+", Op::Add),
    ("-", Op::Sub),
    ("/", Op::Div),
    ("*", Op::Mul),
    ("%", Op::Mod),
    ("~", Op::Tilde),
    ("[", Op::LBracket),
    ("]", Op::RBracket),
    ("(", Op::LParen),
    (")", Op::RParen),
    ("{", Op::LBrace),
    ("}", Op::RBrace),
    (">", Op::Gt),
    ("<", Op::Lt),
    ("=", Op::Assign),
    (".", Op::Dot),
    (":", Op::Colon),
    ("|", Op::Pipe),
    (",", Op::Comma),
    (";", Op::Semicolon),
];

#[derive(Clone, Debug, PartialEq)]
pub enum Tok {
    Data(String),
    VariableBegin,
    VariableEnd,
    BlockBegin,
    BlockEnd,
    Name(String),
    Str(String),
    /// an int literal (Python ints are unbounded; beyond i64 is kept as
    /// text and refused at render)
    Int(i64),
    BigInt(String),
    Float(f64),
    Op(Op),
    Eof,
    Initial,
}

impl Tok {
    /// lexer.py's token type
    pub fn type_name(&self) -> &'static str {
        match self {
            Tok::Data(_) => "data",
            Tok::VariableBegin => "variable_begin",
            Tok::VariableEnd => "variable_end",
            Tok::BlockBegin => "block_begin",
            Tok::BlockEnd => "block_end",
            Tok::Name(_) => "name",
            Tok::Str(_) => "string",
            Tok::Int(_) | Tok::BigInt(_) => "integer",
            Tok::Float(_) => "float",
            Tok::Op(o) => o.type_name(),
            Tok::Eof => "eof",
            Tok::Initial => "initial",
        }
    }
}

#[derive(Clone, Debug)]
pub struct Token {
    pub lineno: u32,
    pub tok: Tok,
}

/// lexer.py _describe_token_type
pub fn describe_type(ty: &str) -> String {
    for (s, o) in OPERATORS {
        if o.type_name() == ty {
            return s.to_string();
        }
    }
    match ty {
        "comment_begin" => "begin of comment",
        "comment_end" => "end of comment",
        "comment" => "comment",
        "linecomment" => "comment",
        "block_begin" => "begin of statement block",
        "block_end" => "end of statement block",
        "variable_begin" => "begin of print statement",
        "variable_end" => "end of print statement",
        "linestatement_begin" => "begin of line statement",
        "linestatement_end" => "end of line statement",
        "data" => "template data / text",
        "eof" => "end of template",
        t => t,
    }
    .to_string()
}

/// lexer.py describe_token
pub fn describe_token(t: &Tok) -> String {
    if let Tok::Name(n) = t {
        return n.clone();
    }
    describe_type(t.type_name())
}

/// lexer.py describe_token_expr ("name:endfor" -> "endfor")
pub fn describe_token_expr(expr: &str) -> String {
    if let Some((ty, val)) = expr.split_once(':') {
        if ty == "name" {
            return val.to_string();
        }
        return describe_type(ty);
    }
    describe_type(expr)
}

pub struct Lexed {
    pub tokens: Vec<Token>,
    /// the first lexer error, raised when the parser reaches it
    pub error: Option<SyntaxError>,
}

#[derive(Clone, Copy, PartialEq)]
enum State {
    Root,
    Comment,
    Block,
    Variable,
    Raw,
}

fn is_digit(c: char) -> bool {
    // Python re's \d is any Unicode decimal digit; ASCII only here
    c.is_ascii_digit()
}

/// Python re's \w for one char (str.isalnum() or '_'), plus the extra
/// combining characters of jinja2/_identifier.py (approximated by Rust's
/// alphanumeric, which includes Other_Alphabetic marks)
fn is_name_char(c: char) -> bool {
    c == '_' || c.is_alphanumeric() || matches!(c, '\u{b7}' | '\u{387}') || ('\u{300}'..='\u{36f}').contains(&c)
}

/// str.isidentifier() (approximated for non-ASCII: XID_Start/XID_Continue
/// by Rust's alphabetic/alphanumeric)
fn is_identifier(s: &str) -> bool {
    let mut it = s.chars();
    match it.next() {
        Some(c) if c == '_' || c.is_alphabetic() => {}
        _ => return false,
    }
    it.all(is_name_char)
}

struct Lexer<'a> {
    s: &'a [char],
    pos: usize,
    lineno: u32,
    out: Vec<Token>,
}

fn count_nl(s: &[char]) -> u32 {
    s.iter().filter(|&&c| c == '\n').count() as u32
}

impl<'a> Lexer<'a> {
    fn at(&self, i: usize) -> Option<char> {
        self.s.get(i).copied()
    }
    fn starts(&self, i: usize, pat: &str) -> bool {
        let mut j = i;
        for c in pat.chars() {
            if self.at(j) != Some(c) {
                return false;
            }
            j += 1;
        }
        true
    }
    fn skip_ws(&self, mut i: usize) -> usize {
        while let Some(c) = self.at(i) {
            if !is_space(c) {
                break;
            }
            i += 1;
        }
        i
    }
    fn push(&mut self, tok: Tok) {
        self.out.push(Token { lineno: self.lineno, tok });
    }
    fn err(&self, msg: String) -> SyntaxError {
        SyntaxError { lineno: self.lineno, message: msg }
    }

    /// root_raw_re at i: `{%(-|+|)\s*raw\s*(?:-%}\s*|%})`; the end of the
    /// match
    fn match_raw_begin(&self, i: usize) -> Option<usize> {
        if !self.starts(i, "{%") {
            return None;
        }
        let mut j = i + 2;
        if matches!(self.at(j), Some('-') | Some('+')) {
            // (\-|\+|) tries '-' / '+' first; if the rest fails Python
            // backtracks to the empty sign, which then needs \s*raw at j
            if let Some(e) = self.raw_rest(j + 1) {
                return Some(e);
            }
        }
        j = self.raw_rest(j)?;
        Some(j)
    }
    fn raw_rest(&self, j: usize) -> Option<usize> {
        let j = self.skip_ws(j);
        if !self.starts(j, "raw") {
            return None;
        }
        // \s*raw\s*: "raw" followed by \s* then the end; "rawx" fails
        let mut k = self.skip_ws(j + 3);
        if self.starts(k, "-%}") {
            k = self.skip_ws(k + 3);
            return Some(k);
        }
        if self.starts(k, "%}") {
            return Some(k + 2);
        }
        // \s* is greedy; a shorter \s* can't reach "-%}"/"%}" either
        None
    }

    fn sign(&self, i: usize) -> (char, usize) {
        match self.at(i) {
            Some('-') => ('-', i + 1),
            Some('+') => ('+', i + 1),
            _ => (' ', i),
        }
    }

    fn data_token(&mut self, text: &[char], strip: bool) {
        // OptionalLStrip: '-' strips the whitespace before the tag
        let mut t = text;
        let mut stripped_nl = 0;
        if strip {
            let mut e = t.len();
            while e > 0 && is_space(t[e - 1]) {
                e -= 1;
            }
            stripped_nl = count_nl(&t[e..]);
            t = &t[..e];
        }
        if !t.is_empty() {
            self.push(Tok::Data(t.iter().collect()));
        }
        self.lineno += count_nl(t) + stripped_nl;
    }

    fn run(&mut self) -> Option<SyntaxError> {
        let mut stack = vec![State::Root];
        let mut balancing: Vec<char> = Vec::new();
        let n = self.s.len();
        loop {
            let state = *stack.last().unwrap();
            match state {
                State::Root => {
                    if self.pos >= n {
                        return None;
                    }
                    // (.*?)(?:raw_begin|comment_begin|block_begin|variable_begin)
                    let mut i = self.pos;
                    let mut found = None;
                    while i < n {
                        if self.s[i] == '{' {
                            if let Some(e) = self.match_raw_begin(i) {
                                found = Some((i, State::Raw, e, '?'));
                                break;
                            }
                            let (st, after) = match self.at(i + 1) {
                                Some('#') => (State::Comment, i + 2),
                                Some('%') => (State::Block, i + 2),
                                _ => (State::Variable, i + 1),
                            };
                            let (sg, e) = self.sign(after);
                            found = Some((i, st, e, sg));
                            break;
                        }
                        i += 1;
                    }
                    let Some((start, st, end, sg)) = found else {
                        // data: .+
                        let text: Vec<char> = self.s[self.pos..].to_vec();
                        self.push(Tok::Data(text.iter().collect()));
                        self.lineno += count_nl(&text);
                        return None;
                    };
                    let text: Vec<char> = self.s[self.pos..start].to_vec();
                    let strip = if st == State::Raw {
                        // the raw rule's own sign group
                        self.at(start + 2) == Some('-')
                    } else {
                        sg == '-'
                    };
                    self.data_token(&text, strip);
                    let begin: Vec<char> = self.s[start..end].to_vec();
                    match st {
                        State::Variable => self.push(Tok::VariableBegin),
                        State::Block => self.push(Tok::BlockBegin),
                        _ => {} // comment_begin, raw_begin: not passed to the parser
                    }
                    self.lineno += count_nl(&begin);
                    self.pos = end;
                    stack.push(st);
                }
                State::Comment => {
                    // (.*?)((?:\+#}|\-#}\s*|#}))
                    let mut i = self.pos;
                    let mut found = None;
                    while i < n {
                        if self.starts(i, "+#}") {
                            found = Some((i, i + 3));
                            break;
                        }
                        if self.starts(i, "-#}") {
                            found = Some((i, self.skip_ws(i + 3)));
                            break;
                        }
                        if self.starts(i, "#}") {
                            found = Some((i, i + 2));
                            break;
                        }
                        i += 1;
                    }
                    match found {
                        Some((s, e)) => {
                            self.lineno += count_nl(&self.s[self.pos..s]);
                            self.lineno += count_nl(&self.s[s..e]);
                            self.pos = e;
                            stack.pop();
                        }
                        None => {
                            if self.pos >= n {
                                return None;
                            }
                            return Some(self.err("Missing end of comment tag".into()));
                        }
                    }
                }
                State::Raw => {
                    // (.*?)((?:{%(-|+|))\s*endraw\s*(?:+%}|-%}\s*|%}))
                    let mut i = self.pos;
                    let mut found = None;
                    while i < n {
                        if self.starts(i, "{%") {
                            let mut j = i + 2;
                            let mut sg = ' ';
                            if matches!(self.at(j), Some('-') | Some('+')) {
                                sg = self.s[j];
                                j += 1;
                            }
                            let j2 = self.skip_ws(j);
                            if self.starts(j2, "endraw") {
                                let k = self.skip_ws(j2 + 6);
                                let end = if self.starts(k, "+%}") {
                                    Some(k + 3)
                                } else if self.starts(k, "-%}") {
                                    Some(self.skip_ws(k + 3))
                                } else if self.starts(k, "%}") {
                                    Some(k + 2)
                                } else {
                                    None
                                };
                                if let Some(e) = end {
                                    found = Some((i, e, sg));
                                    break;
                                }
                            }
                        }
                        i += 1;
                    }
                    match found {
                        Some((s, e, sg)) => {
                            let text: Vec<char> = self.s[self.pos..s].to_vec();
                            self.data_token(&text, sg == '-');
                            self.lineno += count_nl(&self.s[s..e]);
                            self.pos = e;
                            stack.pop();
                        }
                        None => {
                            if self.pos >= n {
                                return None;
                            }
                            return Some(self.err("Missing end of raw directive".into()));
                        }
                    }
                }
                State::Block | State::Variable => {
                    if self.pos >= n {
                        return None;
                    }
                    let p = self.pos;
                    // the end rule, only with balanced braces
                    if balancing.is_empty() {
                        let end = if state == State::Block {
                            if self.starts(p, "+%}") {
                                Some(p + 3)
                            } else if self.starts(p, "-%}") {
                                Some(self.skip_ws(p + 3))
                            } else if self.starts(p, "%}") {
                                Some(p + 2)
                            } else {
                                None
                            }
                        } else if self.starts(p, "-}") {
                            Some(self.skip_ws(p + 2))
                        } else if self.starts(p, "}") {
                            Some(p + 1)
                        } else {
                            None
                        };
                        if let Some(e) = end {
                            self.push(if state == State::Block { Tok::BlockEnd } else { Tok::VariableEnd });
                            self.lineno += count_nl(&self.s[p..e]);
                            self.pos = e;
                            stack.pop();
                            continue;
                        }
                    }
                    if let Some(r) = self.tag_token(p, &mut balancing) {
                        if let Err(e) = r {
                            return Some(e);
                        }
                        continue;
                    }
                    return Some(self.err(format!(
                        "unexpected char {} at {}",
                        repr_str(&self.s[p].to_string()),
                        p
                    )));
                }
            }
        }
    }

    /// whitespace, float, integer, name, string, operator at p; None if
    /// none matches
    fn tag_token(&mut self, p: usize, balancing: &mut Vec<char>) -> Option<Result<(), SyntaxError>> {
        let c = self.s[p];
        // whitespace
        if is_space(c) {
            let e = self.skip_ws(p);
            self.lineno += count_nl(&self.s[p..e]);
            self.pos = e;
            return Some(Ok(()));
        }
        // float
        if is_digit(c) && !(p > 0 && self.s[p - 1] == '.') {
            if let Some(e) = self.match_float(p) {
                let text: String = self.s[p..e].iter().filter(|&&c| c != '_').collect();
                let v = text.parse::<f64>().unwrap_or(f64::NAN);
                self.push(Tok::Float(v));
                self.pos = e;
                return Some(Ok(()));
            }
        }
        // integer
        if is_digit(c) {
            let (e, radix) = self.match_int(p);
            let mut text: String = self.s[p..e].iter().filter(|&&c| c != '_').collect();
            if radix != 10 {
                text = text[2..].to_string();
            }
            let tok = match i64::from_str_radix(&text, radix) {
                Ok(v) => Tok::Int(v),
                Err(_) => Tok::BigInt(self.s[p..e].iter().collect()),
            };
            self.push(tok);
            self.pos = e;
            return Some(Ok(()));
        }
        // name
        if is_name_char(c) {
            let mut e = p;
            while e < self.s.len() && is_name_char(self.s[e]) {
                e += 1;
            }
            let name: String = self.s[p..e].iter().collect();
            if !is_identifier(&name) {
                return Some(Err(self.err("Invalid character in identifier".into())));
            }
            self.push(Tok::Name(name));
            self.pos = e;
            return Some(Ok(()));
        }
        // string
        if c == '\'' || c == '"' {
            let mut i = p + 1;
            let mut closed = None;
            while i < self.s.len() {
                let d = self.s[i];
                if d == '\\' {
                    if i + 1 >= self.s.len() {
                        break;
                    }
                    i += 2;
                    continue;
                }
                if d == c {
                    closed = Some(i);
                    break;
                }
                i += 1;
            }
            if let Some(e) = closed {
                let raw = &self.s[p + 1..e];
                let lineno = self.lineno;
                match unescape(raw) {
                    Ok(v) => self.push(Tok::Str(v)),
                    Err(m) => return Some(Err(SyntaxError { lineno, message: m })),
                }
                self.lineno += count_nl(&self.s[p..e + 1]);
                self.pos = e + 1;
                return Some(Ok(()));
            }
            // an unterminated quote matches no rule
        }
        // operator
        for (s, op) in OPERATORS {
            if self.starts(p, s) {
                match s {
                    "{" => balancing.push('}'),
                    "(" => balancing.push(')'),
                    "[" => balancing.push(']'),
                    "}" | ")" | "]" => {
                        let Some(expected) = balancing.pop() else {
                            return Some(Err(self.err(format!("unexpected '{s}'"))));
                        };
                        if expected.to_string() != s {
                            return Some(Err(self.err(format!("unexpected '{s}', expected '{expected}'"))));
                        }
                    }
                    _ => {}
                }
                self.push(Tok::Op(op));
                self.pos = p + s.chars().count();
                return Some(Ok(()));
            }
        }
        None
    }

    /// `(\d+_)*\d+` at i: the end
    fn digits(&self, i: usize) -> Option<usize> {
        if !self.at(i).is_some_and(is_digit) {
            return None;
        }
        let mut e = i;
        loop {
            while self.at(e).is_some_and(is_digit) {
                e += 1;
            }
            if self.at(e) == Some('_') && self.at(e + 1).is_some_and(is_digit) {
                e += 1;
                continue;
            }
            return Some(e);
        }
    }

    /// float_re at p (the lookbehind checked by the caller)
    fn match_float(&self, p: usize) -> Option<usize> {
        let ip = self.digits(p)?;
        let exp = |i: usize| -> Option<usize> {
            if !matches!(self.at(i), Some('e') | Some('E')) {
                return None;
            }
            let mut j = i + 1;
            if matches!(self.at(j), Some('+') | Some('-')) {
                j += 1;
            }
            self.digits(j)
        };
        let frac = |i: usize| -> Option<usize> {
            if self.at(i) != Some('.') {
                return None;
            }
            self.digits(i + 1)
        };
        // (\.digits)?e[+-]?digits
        if let Some(f) = frac(ip) {
            if let Some(e) = exp(f) {
                return Some(e);
            }
        }
        if let Some(e) = exp(ip) {
            return Some(e);
        }
        // \.digits
        frac(ip)
    }

    /// integer_re at p: (end, radix)
    fn match_int(&self, p: usize) -> (usize, u32) {
        let prefixed = |radix: u32, ok: &dyn Fn(char) -> bool| -> Option<usize> {
            // 0b(_?[01])+ : at least one digit
            let mut e = p + 2;
            let mut any = false;
            loop {
                let mut j = e;
                if self.at(j) == Some('_') {
                    j += 1;
                }
                if self.at(j).is_some_and(ok) {
                    e = j + 1;
                    any = true;
                } else {
                    break;
                }
            }
            let _ = radix;
            any.then_some(e)
        };
        if self.at(p) == Some('0') {
            match self.at(p + 1) {
                Some('b') | Some('B') => {
                    if let Some(e) = prefixed(2, &|c| c == '0' || c == '1') {
                        return (e, 2);
                    }
                }
                Some('o') | Some('O') => {
                    if let Some(e) = prefixed(8, &|c| ('0'..='7').contains(&c)) {
                        return (e, 8);
                    }
                }
                Some('x') | Some('X') => {
                    if let Some(e) = prefixed(16, &|c| c.is_ascii_hexdigit()) {
                        return (e, 16);
                    }
                }
                _ => {}
            }
            // 0(_?0)*
            let mut e = p + 1;
            loop {
                let mut j = e;
                if self.at(j) == Some('_') {
                    j += 1;
                }
                if self.at(j) == Some('0') {
                    e = j + 1;
                } else {
                    break;
                }
            }
            return (e, 10);
        }
        // [1-9](_?\d)*
        let mut e = p + 1;
        loop {
            let mut j = e;
            if self.at(j) == Some('_') {
                j += 1;
            }
            if self.at(j).is_some_and(is_digit) {
                e = j + 1;
            } else {
                break;
            }
        }
        (e, 10)
    }
}

/// The string token's value: newlines normalized, then
/// `.encode("ascii", "backslashreplace").decode("unicode-escape")`. Err:
/// the text of the UnicodeDecodeError after its last ':'.
fn unescape(raw: &[char]) -> Result<String, String> {
    // _normalize_newlines: \r\n and \r -> \n
    let mut s: Vec<char> = Vec::with_capacity(raw.len());
    let mut i = 0;
    while i < raw.len() {
        if raw[i] == '\r' {
            s.push('\n');
            if raw.get(i + 1) == Some(&'\n') {
                i += 1;
            }
        } else {
            s.push(raw[i]);
        }
        i += 1;
    }
    // non-ASCII characters come back unchanged (backslashreplace then
    // unicode-escape); escapes are Python's
    let mut out = String::with_capacity(s.len());
    let mut i = 0;
    while i < s.len() {
        let c = s[i];
        if c != '\\' {
            out.push(c);
            i += 1;
            continue;
        }
        let Some(&d) = s.get(i + 1) else {
            return Err("\\ at end of string".into());
        };
        i += 2;
        match d {
            '\n' => {}
            '\\' => out.push('\\'),
            '\'' => out.push('\''),
            '"' => out.push('"'),
            'a' => out.push('\u{7}'),
            'b' => out.push('\u{8}'),
            'f' => out.push('\u{c}'),
            'n' => out.push('\n'),
            'r' => out.push('\r'),
            't' => out.push('\t'),
            'v' => out.push('\u{b}'),
            '0'..='7' => {
                let mut v = d as u32 - '0' as u32;
                let mut k = 0;
                while k < 2 && s.get(i).is_some_and(|c| ('0'..='7').contains(c)) {
                    v = v * 8 + (s[i] as u32 - '0' as u32);
                    i += 1;
                    k += 1;
                }
                out.push(char::from_u32(v).unwrap_or('\u{fffd}'));
            }
            'x' | 'u' | 'U' => {
                let (n, what) = match d {
                    'x' => (2, "truncated \\xXX escape"),
                    'u' => (4, "truncated \\uXXXX escape"),
                    _ => (8, "truncated \\UXXXXXXXX escape"),
                };
                let mut v: u32 = 0;
                for k in 0..n {
                    match s.get(i + k).and_then(|c| c.to_digit(16)) {
                        Some(h) if s[i + k].is_ascii() => v = v * 16 + h,
                        _ => return Err(what.into()),
                    }
                }
                i += n;
                match char::from_u32(v) {
                    Some(ch) => out.push(ch),
                    None => return Err("illegal Unicode character".into()),
                }
            }
            'N' => return Err("kiln-template: \\N{...} escapes are not supported".into()),
            other if !other.is_ascii() => {
                // backslashreplace made the char "\xe9", so the decoder
                // sees "\\" and then "xe9" as text
                out.push('\\');
                let u = other as u32;
                if u <= 0xff {
                    out.push_str(&format!("x{u:02x}"));
                } else if u <= 0xffff {
                    out.push_str(&format!("u{u:04x}"));
                } else {
                    out.push_str(&format!("U{u:08x}"));
                }
            }
            other => {
                // unknown escapes stay as they are
                out.push('\\');
                out.push(other);
            }
        }
    }
    Ok(out)
}

/// lexer.py Lexer.tokeniter + wrap: the source's lines split on \r\n, \r
/// and \n, a trailing empty line dropped (keep_trailing_newline off)
pub fn tokenize(source: &str) -> Lexed {
    let mut lines: Vec<&str> = Vec::new();
    let mut start = 0;
    let b = source.as_bytes();
    let mut i = 0;
    while i < b.len() {
        if b[i] == b'\n' || b[i] == b'\r' {
            lines.push(&source[start..i]);
            if b[i] == b'\r' && i + 1 < b.len() && b[i + 1] == b'\n' {
                i += 1;
            }
            start = i + 1;
        }
        i += 1;
    }
    lines.push(&source[start..]);
    if lines.last() == Some(&"") {
        lines.pop();
    }
    let joined = lines.join("\n");
    let chars: Vec<char> = joined.chars().collect();
    let mut lx = Lexer { s: &chars, pos: 0, lineno: 1, out: Vec::new() };
    let error = lx.run();
    Lexed { tokens: lx.out, error }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn toks(s: &str) -> Vec<Tok> {
        tokenize(s).tokens.into_iter().map(|t| t.tok).collect()
    }

    #[test]
    fn whitespace_control() {
        // {-7//2}: the '-' is whitespace control, not a minus
        assert_eq!(
            toks("a {-7//2} b"),
            vec![
                Tok::Data("a".into()),
                Tok::VariableBegin,
                Tok::Int(7),
                Tok::Op(Op::FloorDiv),
                Tok::Int(2),
                Tok::VariableEnd,
                Tok::Data(" b".into())
            ]
        );
        assert_eq!(toks("{ {'a':1} }").len(), 7);
        assert_eq!(toks("x{# c #}y"), vec![Tok::Data("x".into()), Tok::Data("y".into())]);
    }

    #[test]
    fn numbers() {
        assert_eq!(toks("{1.5e3}")[1], Tok::Float(1500.0));
        assert_eq!(toks("{0x1F}")[1], Tok::Int(31));
        assert_eq!(toks("{1_000}")[1], Tok::Int(1000));
        assert_eq!(toks("{007}")[1..3], [Tok::Int(0), Tok::Int(7)]);
    }

    #[test]
    fn errors() {
        let l = tokenize("{ a ! b }");
        assert_eq!(l.error.unwrap().message, "unexpected char '!' at 4");
        let l = tokenize("{ (a] }");
        assert_eq!(l.error.unwrap().message, "unexpected ']', expected ')'");
    }
}
