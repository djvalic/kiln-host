//! Port of klippy/configfile.py (Klipper at the Kiln pin, with Kiln's
//! patch): ConfigWrapper (the getters and their error texts),
//! ConfigFileReader (includes with globs), ConfigAutoSave (the SAVE_CONFIG
//! block), ConfigValidate (unused options and sections) and PrinterConfig
//! (deprecations, warnings, status).

use crate::error::{Error, Result};
use crate::py::{self, PyVal};
use crate::pyconf::{OrderedMap, RawConfigParser};
use crate::pyos;
use crate::trace::Trace;
use serde_json::{Value as Json, json};
use std::cell::RefCell;
use std::collections::HashSet;
use std::rc::Rc;

/// Shared by a printer and every ConfigWrapper it hands out: the trace and
/// configfile's warnings (PrinterConfig.deprecated / status_warnings).
#[derive(Default)]
pub struct Shared {
    pub trace: RefCell<Trace>,
    pub warnings: RefCell<Warnings>,
    /// where the load is: start, read, load, check_unused, connect
    pub phase: std::cell::Cell<&'static str>,
    /// record no trace (a runtime that doesn't write it keeps no ops)
    pub no_trace: std::cell::Cell<bool>,
    /// where logging.warning() writes (kiln-host: klippy.log); none: the
    /// trace only (kiln-config-check)
    pub log_hook: RefCell<Option<Rc<dyn Fn(&str)>>>,
}

#[derive(Default)]
pub struct Warnings {
    deprecated: HashSet<String>,
    /// PrinterConfig.status_warnings
    pub status: Vec<Json>,
    /// logging.warning() lines from the config layer: (phase, text)
    pub log: Vec<(&'static str, String)>,
}

impl Shared {
    /// Record an op (its index; usize::MAX when not tracing, which
    /// Trace::set ignores)
    pub fn rec(&self, op: &str, fields: Vec<(&str, Json)>) -> usize {
        if self.no_trace.get() {
            return usize::MAX;
        }
        self.trace.borrow_mut().rec(op, fields)
    }

    pub fn set_phase(&self, p: &'static str) {
        self.phase.set(p);
    }

    /// logging.warning
    pub fn log_warning(&self, msg: &str) {
        self.warnings.borrow_mut().log.push((self.phase.get(), msg.to_string()));
        self.rec("log_warning", vec![("msg", json!(msg))]);
        let hook = self.log_hook.borrow().clone();
        if let Some(h) = hook {
            h(msg);
        }
    }

    // PrinterConfig._add_deprecated
    fn add_deprecated(&self, data: Json) -> bool {
        let key = data.to_string();
        let mut w = self.warnings.borrow_mut();
        if !w.deprecated.insert(key) {
            return false;
        }
        w.status.push(data);
        true
    }

    // PrinterConfig.runtime_warning
    pub fn runtime_warning(&self, msg: &str) {
        self.rec("runtime_warning", vec![("msg", json!(msg))]);
        let res = json!({"type": "runtime_warning", "message": msg});
        if self.add_deprecated(res) {
            self.log_warning(msg);
        }
    }

    // PrinterConfig.deprecate
    pub fn deprecate(&self, section: &str, option: &str, value: Option<&PyVal>, msg: Option<&str>) {
        self.rec(
            "pc_deprecate",
            vec![
                ("sec", json!(section)),
                ("opt", json!(option)),
                ("value", value.map(|v| v.to_json()).unwrap_or(Json::Null)),
                ("msg", msg.map(Json::from).unwrap_or(Json::Null)),
            ],
        );
        let mut res = serde_json::Map::new();
        let defmsg = match value {
            None => {
                res.insert("type".into(), json!("deprecated_option"));
                format!("Option '{option}' in section '{section}' is deprecated.")
            }
            Some(v) => {
                res.insert("type".into(), json!("deprecated_value"));
                res.insert("value".into(), v.to_json());
                format!("Value '{}' in option '{option}' in section '{section}' is deprecated.", v.py_str())
            }
        };
        res.insert("message".into(), json!(msg.map(str::to_string).unwrap_or(defmsg)));
        res.insert("section".into(), json!(section));
        res.insert("option".into(), json!(option));
        self.add_deprecated(Json::Object(res));
    }

    // PrinterConfig.deprecate_gcode
    pub fn deprecate_gcode(&self, cmd: &str, param: Option<&str>, value: Option<&PyVal>, msg: Option<&str>) {
        let defmsg = match (param, value) {
            (None, _) => format!("Command '{cmd}' is deprecated."),
            (Some(p), None) => format!("Parameter '{p}' in command '{cmd}' is deprecated."),
            (Some(p), Some(v)) => format!("Value '{p}={}' in command '{cmd}' is deprecated.", v.py_str()),
        };
        let vstr = value.map(|v| v.py_str()).unwrap_or_else(|| "None".into());
        self.add_deprecated(json!({"type": "deprecated_gcode",
            "message": msg.map(str::to_string).unwrap_or(defmsg),
            "command": cmd, "parameter": param, "value": vstr}));
    }
}

/// A limit as a Python number: `minval=0` and `minval=0.` print differently.
#[derive(Clone, Copy, Debug)]
pub enum Num {
    I(i64),
    F(f64),
}

impl Num {
    fn f(self) -> f64 {
        match self {
            Num::I(i) => i as f64,
            Num::F(f) => f,
        }
    }
    fn py_str(self) -> String {
        match self {
            Num::I(i) => i.to_string(),
            Num::F(f) => crate::py::float_repr(f),
        }
    }
    fn json(self) -> Json {
        match self {
            Num::I(i) => json!(i),
            Num::F(f) => PyVal::Float(f).to_json(),
        }
    }
}
impl From<i32> for Num {
    fn from(i: i32) -> Num {
        Num::I(i as i64)
    }
}
impl From<i64> for Num {
    fn from(i: i64) -> Num {
        Num::I(i)
    }
}
impl From<f64> for Num {
    fn from(f: f64) -> Num {
        Num::F(f)
    }
}

/// configfile `access_tracking`: (section.lower(), option.lower()) -> value
pub type Tracking = OrderedMap<PyVal>;

fn tkey(section: &str, option: &str) -> String {
    format!("{}\u{0}{}", py::lower(section), py::lower(option))
}

/// configfile.ConfigWrapper
#[derive(Clone)]
pub struct ConfigWrapper {
    pub section: String,
    pub fileconfig: Rc<RawConfigParser>,
    tracking: Rc<RefCell<Tracking>>,
    pub shared: Rc<Shared>,
    /// the printer's main config (config_trace.py's "main")
    main: bool,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum ListParser {
    Str,
    Int,
    Float,
}

#[derive(Clone, Copy, PartialEq)]
enum Acc {
    Get,
    GetInt,
    GetFloat,
    GetBoolean,
    GetChoice,
    GetLists,
    GetList,
    GetIntList,
    GetFloatList,
}

impl Acc {
    fn name(self) -> &'static str {
        match self {
            Acc::Get => "get",
            Acc::GetInt => "getint",
            Acc::GetFloat => "getfloat",
            Acc::GetBoolean => "getboolean",
            Acc::GetChoice => "getchoice",
            Acc::GetLists => "getlists",
            Acc::GetList => "getlist",
            Acc::GetIntList => "getintlist",
            Acc::GetFloatList => "getfloatlist",
        }
    }
}

/// One getter call being set up: `cfg.getfloat("x").d(1.).above(0.).f()?`
/// is `config.getfloat('x', 1., above=0.)`. Only the arguments set are
/// passed (and traced), as in the Python call.
pub struct Get<'a> {
    cw: &'a ConfigWrapper,
    acc: Acc,
    opt: String,
    default: Option<PyVal>,
    minval: Option<Num>,
    maxval: Option<Num>,
    above: Option<Num>,
    below: Option<Num>,
    note_valid: Option<bool>,
    choices: Vec<(PyVal, PyVal)>,
    choices_dict: bool,
    seps: Option<Vec<String>>,
    sep: Option<String>,
    count: Option<usize>,
    parser: Option<ListParser>,
}

impl<'a> Get<'a> {
    /// default value
    pub fn d(mut self, v: impl Into<PyVal>) -> Self {
        self.default = Some(v.into());
        self
    }
    /// default=None
    pub fn none(mut self) -> Self {
        self.default = Some(PyVal::None);
        self
    }
    /// default given as an Option (None: default=None)
    pub fn dopt(mut self, v: Option<PyVal>) -> Self {
        self.default = Some(v.unwrap_or(PyVal::None));
        self
    }
    pub fn minval(mut self, v: impl Into<Num>) -> Self {
        self.minval = Some(v.into());
        self
    }
    pub fn maxval(mut self, v: impl Into<Num>) -> Self {
        self.maxval = Some(v.into());
        self
    }
    pub fn above(mut self, v: impl Into<Num>) -> Self {
        self.above = Some(v.into());
        self
    }
    pub fn below(mut self, v: impl Into<Num>) -> Self {
        self.below = Some(v.into());
        self
    }
    /// note_valid=False
    pub fn nv(mut self) -> Self {
        self.note_valid = Some(false);
        self
    }
    pub fn note_valid(mut self, v: bool) -> Self {
        self.note_valid = Some(v);
        self
    }
    /// getlists seps=(...)
    pub fn seps(mut self, seps: &[&str]) -> Self {
        self.seps = Some(seps.iter().map(|s| s.to_string()).collect());
        self
    }
    /// getlist/getintlist/getfloatlist sep=
    pub fn sep(mut self, sep: &str) -> Self {
        self.sep = Some(sep.to_string());
        self
    }
    pub fn count(mut self, n: usize) -> Self {
        self.count = Some(n);
        self
    }
    /// getlists parser=
    pub fn parser(mut self, p: ListParser) -> Self {
        self.parser = Some(p);
        self
    }

    /// Run the getter: the value as Python returns it.
    pub fn val(self) -> Result<PyVal> {
        let cw = self.cw;
        let mut f: Vec<(&str, Json)> = vec![
            ("acc", json!(self.acc.name())),
            ("sec", json!(cw.section)),
            ("opt", json!(self.opt)),
            ("file", json!(cw.fileconfig.has_option(&cw.section, &self.opt))),
            ("main", json!(cw.main)),
        ];
        if self.acc == Acc::GetChoice {
            f.push(("choices", Json::Array(self.choices.iter().map(|(k, _)| k.to_json()).collect())));
            if self.choices_dict && self.choices.iter().any(|(k, v)| k != v) {
                f.push(("choice_values", Json::Array(self.choices.iter().map(|(_, v)| v.to_json()).collect())));
            }
        }
        if let Some(d) = &self.default {
            f.push(("default", d.to_json()));
        }
        for (k, v) in [("minval", self.minval), ("maxval", self.maxval), ("above", self.above), ("below", self.below)] {
            if let Some(v) = v {
                f.push((k, v.json()));
            }
        }
        if let Some(s) = &self.seps {
            f.push(("seps", json!(s)));
        }
        if let Some(s) = &self.sep {
            f.push(("sep", json!(s)));
        }
        if let Some(c) = self.count {
            f.push(("count", json!(c)));
        }
        if let Some(p) = self.parser {
            f.push(("parser", json!(match p { ListParser::Str => "str", ListParser::Int => "int", ListParser::Float => "float" })));
        }
        if let Some(nv) = self.note_valid {
            f.push(("note_valid", json!(nv)));
        }
        if cw.fileconfig.has_option(&cw.section, &self.opt)
            && let Ok(raw) = cw.fileconfig.get(&cw.section, &self.opt)
        {
            f.push(("raw", json!(raw)));
        }
        let idx = cw.shared.rec("get", f);
        let r = self.run(idx);
        match &r {
            Ok(v) => cw.shared.trace.borrow_mut().set(idx, "val", v.to_json()),
            Err(e) => cw.shared.trace.borrow_mut().set(idx, "err", json!(e.msg)),
        }
        r
    }

    fn run(&self, idx: usize) -> Result<PyVal> {
        let cw = self.cw;
        let nv = self.note_valid.unwrap_or(true);
        let def = self.default.as_ref();
        match self.acc {
            Acc::Get => cw.get_wrapper(idx, Parser::Str, &self.opt, def, None, nv),
            Acc::GetInt => cw.get_wrapper(idx, Parser::Int, &self.opt, def, Some(self.bounds()), nv),
            Acc::GetFloat => cw.get_wrapper(idx, Parser::Float, &self.opt, def, Some(self.bounds()), nv),
            Acc::GetBoolean => cw.get_wrapper(idx, Parser::Bool, &self.opt, def, None, nv),
            Acc::GetChoice => {
                // ConfigWrapper.getchoice
                let int_keys = matches!(self.choices.first(), Some((PyVal::Int(_), _)));
                let p = if int_keys { Parser::Int } else { Parser::Str };
                let c = cw.get_wrapper(idx, p, &self.opt, def, Some(Bounds::default()), nv)?;
                match self.choices.iter().find(|(k, _)| k.py_eq(&c)) {
                    Some((_, v)) => Ok(v.clone()),
                    None => Err(Error::config(format!(
                        "Choice '{}' for option '{}' in section '{}' is not a valid choice",
                        c.py_str(),
                        self.opt,
                        cw.section
                    ))),
                }
            }
            Acc::GetLists | Acc::GetList | Acc::GetIntList | Acc::GetFloatList => {
                let seps = match (&self.seps, &self.sep) {
                    (Some(s), _) => s.clone(),
                    (None, Some(s)) => vec![s.clone()],
                    (None, None) => vec![",".to_string()],
                };
                let parser = match self.acc {
                    Acc::GetIntList => ListParser::Int,
                    Acc::GetFloatList => ListParser::Float,
                    Acc::GetList => ListParser::Str,
                    _ => self.parser.unwrap_or(ListParser::Str),
                };
                let lp = Parser::List { seps, count: self.count, parser };
                cw.get_wrapper(idx, lp, &self.opt, def, None, nv)
            }
        }
    }

    fn bounds(&self) -> Bounds {
        Bounds { minval: self.minval, maxval: self.maxval, above: self.above, below: self.below }
    }

    // Typed results. A None where the type is required is a bug in the
    // calling module (Python would fail later with a TypeError).
    pub fn s(self) -> Result<String> {
        let opt = self.opt.clone();
        match self.val()? {
            PyVal::Str(s) => Ok(s),
            v => Err(type_err(&opt, &v)),
        }
    }
    pub fn os(self) -> Result<Option<String>> {
        let opt = self.opt.clone();
        match self.val()? {
            PyVal::Str(s) => Ok(Some(s)),
            PyVal::None => Ok(None),
            v => Err(type_err(&opt, &v)),
        }
    }
    pub fn f(self) -> Result<f64> {
        let opt = self.opt.clone();
        let v = self.val()?;
        v.as_f64().ok_or_else(|| type_err(&opt, &v))
    }
    pub fn of(self) -> Result<Option<f64>> {
        let opt = self.opt.clone();
        let v = self.val()?;
        if v.is_none() {
            return Ok(None);
        }
        v.as_f64().map(Some).ok_or_else(|| type_err(&opt, &v))
    }
    pub fn i(self) -> Result<i64> {
        let opt = self.opt.clone();
        let v = self.val()?;
        v.as_i64().ok_or_else(|| type_err(&opt, &v))
    }
    pub fn oi(self) -> Result<Option<i64>> {
        let opt = self.opt.clone();
        let v = self.val()?;
        if v.is_none() {
            return Ok(None);
        }
        v.as_i64().map(Some).ok_or_else(|| type_err(&opt, &v))
    }
    pub fn b(self) -> Result<bool> {
        Ok(self.val()?.truthy())
    }
}

fn type_err(opt: &str, v: &PyVal) -> Error {
    Error::internal("TypeError", format!("kiln-config: option '{opt}' gave {}", v.py_repr()))
}

#[derive(Clone, Copy, Default)]
struct Bounds {
    minval: Option<Num>,
    maxval: Option<Num>,
    above: Option<Num>,
    below: Option<Num>,
}

enum Parser {
    Str,
    Int,
    Float,
    Bool,
    List { seps: Vec<String>, count: Option<usize>, parser: ListParser },
}

impl Parser {
    fn wtype(&self) -> &'static str {
        match self {
            Parser::Str => "str",
            Parser::Int => "int",
            Parser::Float => "float",
            Parser::Bool => "bool",
            Parser::List { .. } => "list",
        }
    }
}

/// Choices for getchoice: a list (`['a', 'b']`) or a dict.
pub enum Choices {
    List(Vec<PyVal>),
    Dict(Vec<(PyVal, PyVal)>),
}

impl Choices {
    pub fn list<T: Into<PyVal> + Clone>(items: &[T]) -> Choices {
        Choices::List(items.iter().cloned().map(Into::into).collect())
    }
    pub fn dict<K: Into<PyVal> + Clone, V: Into<PyVal> + Clone>(items: &[(K, V)]) -> Choices {
        Choices::Dict(items.iter().cloned().map(|(k, v)| (k.into(), v.into())).collect())
    }
}

/// configparser's BOOLEAN_STATES
fn parse_bool(s: &str) -> Option<bool> {
    match py::lower(s).as_str() {
        "1" | "yes" | "true" | "on" => Some(true),
        "0" | "no" | "false" | "off" => Some(false),
        _ => None,
    }
}

/// ConfigWrapper.getlists' lparser
fn lparser(
    value: &str,
    pos: usize,
    seps: &[String],
    count: Option<usize>,
    parser: ListParser,
    opt: &str,
    section: &str,
) -> std::result::Result<PyVal, Error> {
    let parts: Vec<String> = if py::strip(value).is_empty() {
        Vec::new()
    } else {
        value.split(seps[pos].as_str()).map(|p| py::strip(p).to_string()).collect()
    };
    if pos > 0 {
        let mut out = Vec::new();
        for p in parts.iter().filter(|p| !p.is_empty()) {
            out.push(lparser(p, pos - 1, seps, count, parser, opt, section)?);
        }
        return Ok(PyVal::Tuple(out));
    }
    let unable = || Error::internal("ValueError", "");
    let mut res = Vec::new();
    for p in &parts {
        res.push(match parser {
            ListParser::Str => PyVal::Str(p.clone()),
            ListParser::Int => PyVal::Int(py::int_to_i64(py::parse_int(p).map_err(|_| unable())?)),
            ListParser::Float => PyVal::Float(py::parse_float(p).map_err(|_| unable())?),
        });
    }
    if let Some(c) = count
        && res.len() != c
    {
        return Err(Error::config(format!("Option '{opt}' in section '{section}' must have {c} elements")));
    }
    Ok(PyVal::Tuple(res))
}

impl ConfigWrapper {
    pub fn new(fileconfig: Rc<RawConfigParser>, tracking: Rc<RefCell<Tracking>>, shared: Rc<Shared>, section: &str, main: bool) -> ConfigWrapper {
        ConfigWrapper { section: section.to_string(), fileconfig, tracking, shared, main }
    }

    pub fn get_name(&self) -> &str {
        &self.section
    }

    // ConfigWrapper._get_wrapper
    fn get_wrapper(&self, idx: usize, parser: Parser, option: &str, default: Option<&PyVal>, bounds: Option<Bounds>, note_valid: bool) -> Result<PyVal> {
        let note = |v: &PyVal| {
            let mut t = self.shared.trace.borrow_mut();
            t.set(idx, "wtype", json!(parser.wtype()));
            t.set(idx, "wval", v.to_json());
        };
        if !self.fileconfig.has_option(&self.section, option) {
            if let Some(d) = default {
                if note_valid && !d.is_none() {
                    self.tracking.borrow_mut().insert(&tkey(&self.section, option), d.clone());
                }
                note(d);
                return Ok(d.clone());
            }
            return Err(Error::config(format!(
                "Option '{option}' in section '{}' must be specified",
                self.section
            )));
        }
        let raw = self.fileconfig.get(&self.section, option)?;
        let unable = || Error::config(format!("Unable to parse option '{option}' in section '{}'", self.section));
        let v = match &parser {
            Parser::Str => PyVal::Str(raw),
            Parser::Int => {
                let i = py::parse_int(&raw).map_err(|_| unable())?;
                PyVal::Int(py::int_to_i64(i))
            }
            Parser::Float => PyVal::Float(py::parse_float(&raw).map_err(|_| unable())?),
            Parser::Bool => PyVal::Bool(parse_bool(&raw).ok_or_else(unable)?),
            Parser::List { seps, count, parser } => {
                match lparser(&raw, seps.len() - 1, seps, *count, *parser, option, &self.section) {
                    Ok(v) => v,
                    Err(e) if e.kind == crate::error::ErrorKind::Config => return Err(e),
                    Err(_) => return Err(unable()),
                }
            }
        };
        if note_valid {
            self.tracking.borrow_mut().insert(&tkey(&self.section, option), v.clone());
        }
        let b = bounds.unwrap_or_default();
        if let Some(x) = v.as_f64() {
            let s = &self.section;
            if let Some(m) = b.minval
                && x < m.f()
            {
                return Err(Error::config(format!("Option '{option}' in section '{s}' must have minimum of {}", m.py_str())));
            }
            if let Some(m) = b.maxval
                && x > m.f()
            {
                return Err(Error::config(format!("Option '{option}' in section '{s}' must have maximum of {}", m.py_str())));
            }
            if let Some(m) = b.above
                && x <= m.f()
            {
                return Err(Error::config(format!("Option '{option}' in section '{s}' must be above {}", m.py_str())));
            }
            if let Some(m) = b.below
                && x >= m.f()
            {
                return Err(Error::config(format!("Option '{option}' in section '{s}' must be below {}", m.py_str())));
            }
        }
        // _get_wrapper returned (a limit error leaves no value)
        note(&v);
        Ok(v)
    }

    fn getter(&self, acc: Acc, option: &str) -> Get<'_> {
        Get {
            cw: self,
            acc,
            opt: option.to_string(),
            default: None,
            minval: None,
            maxval: None,
            above: None,
            below: None,
            note_valid: None,
            choices: Vec::new(),
            choices_dict: false,
            seps: None,
            sep: None,
            count: None,
            parser: None,
        }
    }
    /// `config.get(option, ...)`
    pub fn get(&self, option: &str) -> Get<'_> {
        self.getter(Acc::Get, option)
    }
    pub fn getint(&self, option: &str) -> Get<'_> {
        self.getter(Acc::GetInt, option)
    }
    pub fn getfloat(&self, option: &str) -> Get<'_> {
        self.getter(Acc::GetFloat, option)
    }
    pub fn getboolean(&self, option: &str) -> Get<'_> {
        self.getter(Acc::GetBoolean, option)
    }
    pub fn getchoice(&self, option: &str, choices: Choices) -> Get<'_> {
        let mut g = self.getter(Acc::GetChoice, option);
        match choices {
            Choices::List(l) => g.choices = l.into_iter().map(|k| (k.clone(), k)).collect(),
            Choices::Dict(d) => {
                g.choices = d;
                g.choices_dict = true;
            }
        }
        g
    }
    pub fn getlists(&self, option: &str) -> Get<'_> {
        self.getter(Acc::GetLists, option)
    }
    pub fn getlist(&self, option: &str) -> Get<'_> {
        self.getter(Acc::GetList, option)
    }
    pub fn getintlist(&self, option: &str) -> Get<'_> {
        self.getter(Acc::GetIntList, option)
    }
    pub fn getfloatlist(&self, option: &str) -> Get<'_> {
        self.getter(Acc::GetFloatList, option)
    }

    /// ConfigWrapper.getsection
    pub fn getsection(&self, section: &str) -> ConfigWrapper {
        ConfigWrapper { section: section.to_string(), ..self.clone() }
    }

    /// Where a section's header is (kiln-config only, refusal texts)
    pub fn origin(&self, section: &str) -> Option<String> {
        self.fileconfig.origin(section).map(str::to_string)
    }

    /// ConfigWrapper.has_section
    pub fn has_section(&self, section: &str) -> bool {
        let v = self.fileconfig.has_section(section);
        self.shared.rec("has_section", vec![("sec", json!(section)), ("val", json!(v)), ("main", json!(self.main))]);
        v
    }

    /// ConfigWrapper.get_prefix_sections
    pub fn get_prefix_sections(&self, prefix: &str) -> Vec<ConfigWrapper> {
        let v: Vec<ConfigWrapper> = self
            .fileconfig
            .sections()
            .into_iter()
            .filter(|s| s.starts_with(prefix))
            .map(|s| self.getsection(&s))
            .collect();
        self.shared.rec(
            "prefix_sections",
            vec![
                ("prefix", json!(prefix)),
                ("val", json!(v.iter().map(|c| c.section.clone()).collect::<Vec<_>>())),
                ("main", json!(self.main)),
            ],
        );
        v
    }

    /// ConfigWrapper.get_prefix_options
    pub fn get_prefix_options(&self, prefix: &str) -> Result<Vec<String>> {
        let v: Vec<String> = self.fileconfig.options(&self.section)?.into_iter().filter(|o| o.starts_with(prefix)).collect();
        self.shared.rec(
            "prefix_options",
            vec![("sec", json!(self.section)), ("prefix", json!(prefix)), ("val", json!(v)), ("main", json!(self.main))],
        );
        Ok(v)
    }

    /// ConfigWrapper.deprecate
    pub fn deprecate(&self, option: &str, value: Option<&PyVal>) {
        let file = self.fileconfig.has_option(&self.section, option);
        self.shared.rec(
            "deprecate",
            vec![
                ("sec", json!(self.section)),
                ("opt", json!(option)),
                ("value", value.map(|v| v.to_json()).unwrap_or(Json::Null)),
                ("file", json!(file)),
            ],
        );
        if !file {
            return;
        }
        self.shared.deprecate(&self.section, option, value, None);
    }

    /// An option's text as in the file (no tracking, no trace): for code
    /// that reads `config.fileconfig` directly.
    pub fn raw(&self, option: &str) -> Option<String> {
        self.fileconfig.get(&self.section, option).ok()
    }
}

// ----------------------------------------------------------------------
// Config file parsing (with include file support)
// ----------------------------------------------------------------------

/// ConfigFileReader.read_config_file
pub fn read_config_file(filename: &str) -> Result<String> {
    match std::fs::read_to_string(filename) {
        Ok(d) => Ok(d.replace("\r\n", "\n")),
        Err(_) => Err(Error::config(format!("Unable to open config file {filename}"))),
    }
}

/// ConfigFileReader.build_config_string
pub fn build_config_string(fc: &RawConfigParser) -> String {
    py::strip(&fc.write()).to_string()
}

/// Strip '#' comments from every line (configfile's "Strip trailing
/// comments").
fn strip_hash(data: &str) -> String {
    data.split('\n').map(|l| match l.find('#') { Some(p) => &l[..p], None => l }).collect::<Vec<_>>().join("\n")
}

/// ConfigFileReader.append_fileconfig
pub fn append_fileconfig(fc: &mut RawConfigParser, data: &str, filename: &str) -> Result<()> {
    if data.is_empty() {
        return Ok(());
    }
    fc.read_string(&strip_hash(data), filename)?;
    Ok(())
}

/// ConfigFileReader.build_fileconfig
pub fn build_fileconfig(data: &str, filename: &str) -> Result<RawConfigParser> {
    let mut fc = RawConfigParser::new();
    append_fileconfig(&mut fc, data, filename)?;
    Ok(fc)
}

// ConfigFileReader._resolve_include
fn resolve_include(source_filename: &str, include_spec: &str, fc: &mut RawConfigParser, visited: &mut Vec<String>, chain: &mut Vec<String>) -> Result<Vec<String>> {
    let dirname = pyos::dirname(source_filename);
    let include_spec = py::strip(include_spec);
    let include_glob = pyos::join(&dirname, include_spec);
    let mut include_filenames = pyos::glob(&include_glob);
    if include_filenames.is_empty() && !pyos::has_magic(&include_glob) {
        return Err(Error::config(format!("Include file '{include_glob}' does not exist")));
    }
    kiln_py::sort(&mut include_filenames);
    for f in &include_filenames {
        let data = read_config_file(f)?;
        parse_config(&data, f, fc, visited, chain)?;
    }
    Ok(include_filenames)
}

// ConfigFileReader._parse_config
// (chain: the include lines that led here, innermost last: kiln-config's
// section origins)
fn parse_config(data: &str, filename: &str, fc: &mut RawConfigParser, visited: &mut Vec<String>, chain: &mut Vec<String>) -> Result<()> {
    let path = pyos::abspath(filename);
    if visited.contains(&path) {
        return Err(Error::config(format!("Recursive include of config file '{filename}'")));
    }
    visited.push(path.clone());
    let mut buf: Vec<&str> = Vec::new();
    for (lineno, line) in data.split('\n').enumerate() {
        let line = match line.find('#') {
            Some(p) => &line[..p],
            None => line,
        };
        // RawConfigParser.SECTCRE.match(line): from the line's start
        let header = if line.starts_with('[') {
            line.rfind(']').filter(|&e| e >= 2).map(|e| &line[1..e])
        } else {
            None
        };
        if let Some(h) = header
            && let Some(spec) = h.strip_prefix("include ")
        {
            append_fileconfig(fc, &buf.join("\n"), filename)?;
            buf.clear();
            let spec = py::strip(spec).to_string();
            chain.push(format!("{filename}:{}", lineno + 1));
            let r = resolve_include(filename, &spec, fc, visited, chain);
            chain.pop();
            r?;
        } else {
            if let Some(h) = header
                && fc.origin(h).is_none()
            {
                let mut o = format!("{filename}:{}", lineno + 1);
                if !chain.is_empty() {
                    let from: Vec<&str> = chain.iter().rev().map(String::as_str).collect();
                    o = format!("{o} (included from {})", from.join(", "));
                }
                fc.origins.push((h.to_string(), o));
            }
            buf.push(line);
        }
    }
    append_fileconfig(fc, &buf.join("\n"), filename)?;
    visited.retain(|p| p != &path);
    Ok(())
}

/// ConfigFileReader.build_fileconfig_with_includes
pub fn build_fileconfig_with_includes(data: &str, filename: &str) -> Result<RawConfigParser> {
    let mut fc = RawConfigParser::new();
    parse_config(data, filename, &mut fc, &mut Vec::new(), &mut Vec::new())?;
    Ok(fc)
}

// ----------------------------------------------------------------------
// Config auto save helper
// ----------------------------------------------------------------------

pub const AUTOSAVE_HEADER: &str = "\n#*# <---------------------- SAVE_CONFIG ---------------------->\n#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n#*#\n";

/// ConfigAutoSave (without the SAVE_CONFIG command, which belongs to the
/// G-code layer: `save_config_data` builds the new file text for it)
#[derive(Default)]
pub struct ConfigAutoSave {
    pub fileconfig: RawConfigParser,
    pub status_save_pending: OrderedMap<Option<OrderedMap<String>>>,
    pub save_config_pending: bool,
}

impl ConfigAutoSave {
    // ConfigAutoSave._find_autosave_data: (regular, autosave); a corrupt
    // block logs a warning and is left in the regular part
    pub fn find_autosave_data(data: &str, shared: Option<&Shared>) -> (String, String) {
        let mut regular = data;
        let mut autosave = "";
        if let Some(pos) = data.find(AUTOSAVE_HEADER) {
            regular = &data[..pos];
            autosave = py::strip(&data[pos + AUTOSAVE_HEADER.len()..]);
        }
        if regular.contains("\n#*# ") || autosave.contains(AUTOSAVE_HEADER) {
            if let Some(s) = shared {
                s.log_warning("Can't read autosave from config file - autosave state corrupted");
            }
            return (data.to_string(), String::new());
        }
        let mut out = vec![String::new()];
        for line in autosave.split('\n') {
            let bad = !line.starts_with("#*#") || (line.chars().count() >= 4 && !line.starts_with("#*# "));
            if bad && !autosave.is_empty() {
                if let Some(s) = shared {
                    s.log_warning("Can't read autosave from config file - modifications after header");
                }
                return (data.to_string(), String::new());
            }
            out.push(line.chars().skip(4).collect());
        }
        out.push(String::new());
        (regular.to_string(), out.join("\n"))
    }

    // ConfigAutoSave._strip_duplicates
    pub fn strip_duplicates(data: &str, fc: &RawConfigParser) -> String {
        let mut lines: Vec<String> = data.split('\n').map(str::to_string).collect();
        let mut section: Option<String> = None;
        let mut is_dup_field = false;
        for line in lines.iter_mut() {
            // comment_r '[#;].*$'
            let pruned = match line.find(['#', ';']) {
                Some(p) => &line[..p],
                None => line.as_str(),
            };
            let pruned = py::rstrip(pruned).to_string();
            let Some(first) = pruned.chars().next() else { continue };
            if py::isspace(first) {
                if is_dup_field {
                    *line = format!("#{line}");
                }
                continue;
            }
            is_dup_field = false;
            if first == '[' {
                let inner: String = {
                    let mut c = pruned.chars();
                    c.next();
                    c.next_back();
                    c.collect()
                };
                section = Some(py::strip(&inner).to_string());
                continue;
            }
            // value_r '[^A-Za-z0-9_].*$'
            let field: String = pruned.chars().take_while(|c| c.is_ascii_alphanumeric() || *c == '_').collect();
            if fc.has_option(section.as_deref().unwrap_or(""), &field) {
                is_dup_field = true;
                *line = format!("#{line}");
            }
        }
        lines.join("\n")
    }

    // ConfigAutoSave.load_main_config: (regular+autosave, autosave)
    pub fn load_main_config(&mut self, filename: &str, shared: &Shared) -> Result<(RawConfigParser, ())> {
        let data = read_config_file(filename)?;
        let (regular_data, autosave_data) = Self::find_autosave_data(&data, Some(shared));
        let mut regular = build_fileconfig_with_includes(&regular_data, filename)?;
        let autosave_data = Self::strip_duplicates(&autosave_data, &regular);
        self.fileconfig = build_fileconfig(&autosave_data, filename)?;
        append_fileconfig(&mut regular, &autosave_data, "*AUTOSAVE*")?;
        Ok((regular, ()))
    }

    /// ConfigAutoSave.set
    pub fn set(&mut self, section: &str, option: &str, value: &str) {
        if !self.fileconfig.has_section(section) {
            let _ = self.fileconfig.add_section(section);
        }
        let _ = self.fileconfig.set(section, option, value);
        let mut entry = match self.status_save_pending.get(section) {
            Some(Some(m)) => m.clone(),
            _ => OrderedMap::new(),
        };
        entry.insert(option, value.to_string());
        self.status_save_pending.insert(section, Some(entry));
        self.save_config_pending = true;
    }

    /// ConfigAutoSave.remove_section
    pub fn remove_section(&mut self, section: &str) {
        if self.fileconfig.has_section(section) {
            self.fileconfig.remove_section(section);
            self.status_save_pending.insert(section, None);
            self.save_config_pending = true;
        } else if matches!(self.status_save_pending.get(section), Some(Some(_))) {
            self.status_save_pending.remove(section);
            self.save_config_pending = true;
        }
    }

    // ConfigAutoSave._disallow_include_conflicts
    fn disallow_include_conflicts(&self, regular: &RawConfigParser) -> Result<()> {
        for section in self.fileconfig.sections() {
            for option in self.fileconfig.options(&section)? {
                if regular.has_option(&section, &option) {
                    return Err(Error::command(format!(
                        "SAVE_CONFIG section '{section}' option '{option}' conflicts with included value"
                    )));
                }
            }
        }
        Ok(())
    }

    /// The checks and new file text of cmd_SAVE_CONFIG (None: nothing to
    /// save). The caller writes it, keeps the backup and restarts.
    pub fn save_config_data(&self, cfgname: &str) -> Result<Option<String>> {
        if self.fileconfig.sections().is_empty() {
            return Ok(None);
        }
        let autosave_data = build_config_string(&self.fileconfig);
        let mut lines: Vec<String> = autosave_data.split('\n').map(|l| py::strip(&format!("#*# {l}")).to_string()).collect();
        lines.insert(0, format!("\n{}", py::rstrip(AUTOSAVE_HEADER)));
        lines.push(String::new());
        let autosave_data = lines.join("\n");
        let data = read_config_file(cfgname).map_err(|_| Error::command("Unable to read existing config on SAVE_CONFIG"))?;
        let (regular_data, _) = Self::find_autosave_data(&data, None);
        let regular_data = Self::strip_duplicates(&regular_data, &self.fileconfig);
        let data = format!("{}{}", py::rstrip(&regular_data), autosave_data);
        let (new_regular, new_autosave) = Self::find_autosave_data(&data, None);
        if new_autosave.is_empty() {
            return Err(Error::command("Existing config autosave is corrupted. Can't complete SAVE_CONFIG"));
        }
        let regular = build_fileconfig_with_includes(&new_regular, cfgname)
            .map_err(|_| Error::command("Unable to parse existing config on SAVE_CONFIG"))?;
        self.disallow_include_conflicts(&regular)?;
        Ok(Some(data))
    }
}

// ----------------------------------------------------------------------
// Config validation (check for undefined options)
// ----------------------------------------------------------------------

/// ConfigValidate
#[derive(Default)]
pub struct ConfigValidate {
    pub access_tracking: Rc<RefCell<Tracking>>,
    autosave_options: HashSet<String>,
    /// get_status()['settings']: section -> option -> value
    pub status_settings: OrderedMap<OrderedMap<PyVal>>,
}

impl ConfigValidate {
    // ConfigValidate.start_access_tracking
    pub fn start_access_tracking(&mut self, autosave: &RawConfigParser) -> Rc<RefCell<Tracking>> {
        self.autosave_options.clear();
        for s in autosave.sections() {
            for o in autosave.options(&s).unwrap_or_default() {
                self.autosave_options.insert(tkey(&s, &o));
            }
        }
        self.access_tracking = Rc::new(RefCell::new(Tracking::new()));
        self.access_tracking.clone()
    }

    // ConfigValidate.check_unused: object names are lookup_objects()'s
    pub fn check_unused(&mut self, fc: &RawConfigParser, object_names: &[String]) -> Result<()> {
        let tracking = self.access_tracking.borrow();
        let tracked = |k: &str| tracking.contains(k) || self.autosave_options.contains(k);
        let mut valid: HashSet<String> = object_names.iter().cloned().collect();
        for k in tracking.keys().chain(self.autosave_options.iter()) {
            valid.insert(k.split('\u{0}').next().unwrap().to_string());
        }
        for section_name in fc.sections() {
            let section = py::lower(&section_name);
            if !valid.contains(&section) {
                return Err(Error::config(format!("Section '{section}' is not a valid config section")));
            }
            for option in fc.options(&section_name)? {
                let option = py::lower(&option);
                if !tracked(&tkey(&section, &option)) {
                    return Err(Error::config(format!("Option '{option}' is not valid in section '{section}'")));
                }
            }
        }
        // _build_status_settings
        let mut st: OrderedMap<OrderedMap<PyVal>> = OrderedMap::new();
        for (k, v) in tracking.iter() {
            let (s, o) = k.split_once('\u{0}').unwrap();
            if st.get(s).is_none() {
                st.insert(s, OrderedMap::new());
            }
            st.get_mut(s).unwrap().insert(o, v.clone());
        }
        drop(tracking);
        self.status_settings = st;
        self.access_tracking.borrow_mut().clear();
        self.autosave_options.clear();
        Ok(())
    }
}

impl<V> OrderedMap<V> {
    pub fn clear(&mut self) {
        *self = OrderedMap::new();
    }
}

// ----------------------------------------------------------------------
// Main printer config tracking
// ----------------------------------------------------------------------

/// PrinterConfig (the "configfile" printer object)
pub struct PrinterConfig {
    pub shared: Rc<Shared>,
    pub autosave: ConfigAutoSave,
    pub validate: ConfigValidate,
    /// get_status()['config']
    pub status_raw_config: OrderedMap<OrderedMap<String>>,
}

impl PrinterConfig {
    pub fn new(shared: Rc<Shared>) -> PrinterConfig {
        PrinterConfig { shared, autosave: ConfigAutoSave::default(), validate: ConfigValidate::default(), status_raw_config: OrderedMap::new() }
    }

    /// PrinterConfig.read_config: another file, untracked (display.cfg,
    /// temperature_sensors.cfg)
    pub fn read_config(&self, filename: &str) -> Result<ConfigWrapper> {
        self.shared.rec("read_config", vec![("filename", json!(filename))]);
        let data = read_config_file(filename)?;
        let fc = build_fileconfig(&data, filename)?;
        Ok(ConfigWrapper::new(Rc::new(fc), Rc::new(RefCell::new(Tracking::new())), self.shared.clone(), "printer", false))
    }

    /// PrinterConfig.read_main_config. Kiln's patch first runs
    /// ad5x_plugins.before_config_read (writes plugins-active.cfg); here
    /// that file must already be written (S61klipper does it at boot).
    pub fn read_main_config(&mut self, filename: &str) -> Result<ConfigWrapper> {
        let (fileconfig, ()) = self.autosave.load_main_config(filename, &self.shared)?;
        let tracking = self.validate.start_access_tracking(&self.autosave.fileconfig);
        let fc = Rc::new(fileconfig);
        let config = ConfigWrapper::new(fc.clone(), tracking, self.shared.clone(), "printer", true);
        self.build_status_config(&config)?;
        // the trace's record of what was read (config_trace.py: after
        // _build_status_config)
        let mut opts = serde_json::Map::new();
        for s in fc.sections() {
            opts.insert(s.clone(), json!(fc.options(&s).unwrap_or_default()));
        }
        let mut auto = serde_json::Map::new();
        for s in self.autosave.fileconfig.sections() {
            auto.insert(s.clone(), json!(self.autosave.fileconfig.options(&s).unwrap_or_default()));
        }
        self.shared.rec(
            "main_config",
            vec![("sections", json!(fc.sections())), ("options", Json::Object(opts)), ("autosave", Json::Object(auto))],
        );
        Ok(config)
    }

    // PrinterConfig._build_status_config
    fn build_status_config(&mut self, config: &ConfigWrapper) -> Result<()> {
        self.status_raw_config.clear();
        for section in config.get_prefix_sections("") {
            let mut st = OrderedMap::new();
            for option in section.get_prefix_options("")? {
                let v = section.get(&option).nv().s()?;
                st.insert(&option, v);
            }
            self.status_raw_config.insert(section.get_name(), st);
        }
        Ok(())
    }

    /// PrinterConfig.check_unused_options
    pub fn check_unused_options(&mut self, config: &ConfigWrapper, object_names: &[String]) -> Result<()> {
        self.shared.rec("check_unused", vec![]);
        self.validate.check_unused(&config.fileconfig, object_names)
    }

    /// PrinterConfig.set (autosave)
    pub fn set(&mut self, section: &str, option: &str, value: &str) {
        self.autosave.set(section, option, value)
    }

    pub fn remove_section(&mut self, section: &str) {
        self.autosave.remove_section(section)
    }

    /// PrinterConfig.get_status: config, settings, warnings,
    /// save_config_pending, save_config_pending_items
    pub fn get_status(&self) -> Json {
        let mut config = serde_json::Map::new();
        for (s, opts) in self.status_raw_config.iter() {
            config.insert(s.clone(), Json::Object(opts.iter().map(|(k, v)| (k.clone(), json!(v))).collect()));
        }
        let mut settings = serde_json::Map::new();
        for (s, opts) in self.validate.status_settings.iter() {
            settings.insert(s.clone(), Json::Object(opts.iter().map(|(k, v)| (k.clone(), v.to_json())).collect()));
        }
        let mut pending = serde_json::Map::new();
        for (s, opts) in self.autosave.status_save_pending.iter() {
            pending.insert(
                s.clone(),
                match opts {
                    None => Json::Null,
                    Some(o) => Json::Object(o.iter().map(|(k, v)| (k.clone(), json!(v))).collect()),
                },
            );
        }
        json!({
            "config": config,
            "warnings": self.shared.warnings.borrow().status,
            "save_config_pending": self.autosave.save_config_pending,
            "save_config_pending_items": pending,
            "settings": settings,
        })
    }

    /// get_status()['settings'][section][option] as get_status gives it,
    /// without building the whole status (a module's per-round lookup)
    pub fn setting_json(&self, section: &str, option: &str) -> Option<Json> {
        self.validate.status_settings.get(section)?.get(option).map(|v| v.to_json())
    }

    /// status warnings' messages
    pub fn warnings(&self) -> Vec<String> {
        self.shared.warnings.borrow().status.iter().map(|w| w["message"].as_str().unwrap_or("").to_string()).collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn wrap(text: &str, section: &str) -> ConfigWrapper {
        let fc = build_fileconfig(text, "t.cfg").unwrap();
        ConfigWrapper::new(Rc::new(fc), Rc::new(RefCell::new(Tracking::new())), Rc::new(Shared::default()), section, true)
    }

    #[test]
    fn getters_and_messages() {
        let c = wrap("[s]\nf: 1.5\ni: 7\nb: Yes\nl: 1, 2,3\nll: 1,2\n  3,4\nbad: x\nc: two\n", "s");
        assert_eq!(c.getfloat("f").f().unwrap(), 1.5);
        assert_eq!(c.getint("i").minval(0).i().unwrap(), 7);
        assert!(c.getboolean("b").b().unwrap());
        assert_eq!(c.getfloat("missing").d(2).val().unwrap(), PyVal::Int(2));
        assert_eq!(c.getfloat("f").above(1.5).val().unwrap_err().msg, "Option 'f' in section 's' must be above 1.5");
        assert_eq!(c.getint("i").maxval(5).val().unwrap_err().msg, "Option 'i' in section 's' must have maximum of 5");
        assert_eq!(c.getfloat("i").below(7.).val().unwrap_err().msg, "Option 'i' in section 's' must be below 7.0");
        assert_eq!(c.getint("f").val().unwrap_err().msg, "Unable to parse option 'f' in section 's'");
        // a Python big int: accepted, above any minval (klippy accepts it)
        let big = wrap("[s]\nn: 123456789012345678901234567890\n", "s");
        assert_eq!(big.getint("n").minval(1).i().unwrap(), i64::MAX);
        assert_eq!(big.getint("n").maxval(10).val().unwrap_err().msg, "Option 'n' in section 's' must have maximum of 10");
        assert_eq!(c.get("nope").val().unwrap_err().msg, "Option 'nope' in section 's' must be specified");
        assert_eq!(c.getintlist("l").val().unwrap(), PyVal::Tuple(vec![1.into(), 2.into(), 3.into()]));
        assert_eq!(c.getintlist("l").count(2).val().unwrap_err().msg, "Option 'l' in section 's' must have 2 elements");
        assert_eq!(
            c.getlists("ll").seps(&[",", "\n"]).parser(ListParser::Int).val().unwrap(),
            PyVal::Tuple(vec![PyVal::Tuple(vec![1.into(), 2.into()]), PyVal::Tuple(vec![3.into(), 4.into()])])
        );
        assert_eq!(c.getintlist("bad").val().unwrap_err().msg, "Unable to parse option 'bad' in section 's'");
        assert_eq!(c.getchoice("c", Choices::list(&["one", "two"])).val().unwrap(), PyVal::from("two"));
        assert_eq!(
            c.getchoice("c", Choices::list(&["one"])).val().unwrap_err().msg,
            "Choice 'two' for option 'c' in section 's' is not a valid choice"
        );
        assert_eq!(c.getchoice("x", Choices::dict(&[(1, "a"), (2, "b")])).d(2).val().unwrap(), PyVal::from("b"));
    }

    #[test]
    fn autosave_split() {
        let data = format!("[a]\nx: 1\n{AUTOSAVE_HEADER}#*# [b]\n#*# y = 2\n#*#\n");
        let (r, a) = ConfigAutoSave::find_autosave_data(&data, None);
        assert_eq!(r, "[a]\nx: 1\n");
        assert_eq!(a, "\n[b]\ny = 2\n\n");
        let bad = format!("[a]\n{AUTOSAVE_HEADER}#*# [b]\njunk\n");
        let (r, a) = ConfigAutoSave::find_autosave_data(&bad, None);
        assert_eq!((r.as_str(), a.as_str()), (bad.as_str(), ""));
    }

    #[test]
    fn save_config_text() {
        // expected text from Python klippy's cmd_SAVE_CONFIG steps
        let dir = std::env::temp_dir().join(format!("kiln-config-save-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let cfg = dir.join("printer.cfg");
        std::fs::write(&cfg, format!("[include extra.cfg]\n[stepper_x]\nstep_pin: PA1\n{AUTOSAVE_HEADER}#*# [probe]\n#*# z_offset = 1.0\n")).unwrap();
        std::fs::write(dir.join("extra.cfg"), "[extruder]\npid_kp: 1\n").unwrap();
        let shared = Shared::default();
        let mut a = ConfigAutoSave::default();
        a.load_main_config(cfg.to_str().unwrap(), &shared).unwrap();
        a.set("bed_mesh default", "points", "\n1, 2\n3, 4");
        a.set("probe", "z_offset", "2.5");
        let text = a.save_config_data(cfg.to_str().unwrap()).unwrap().unwrap();
        assert_eq!(text, "[include extra.cfg]\n[stepper_x]\nstep_pin: PA1\n\n#*# <---------------------- SAVE_CONFIG ---------------------->\n#*# DO NOT EDIT THIS BLOCK OR BELOW. The contents are auto-generated.\n#*#\n#*# [probe]\n#*# z_offset = 2.5\n#*#\n#*# [bed_mesh default]\n#*# points =\n#*# \t1, 2\n#*# \t3, 4\n");
        a.set("extruder", "pid_kp", "2");
        let e = a.save_config_data(cfg.to_str().unwrap()).unwrap_err();
        assert_eq!(e.msg, "SAVE_CONFIG section 'extruder' option 'pid_kp' conflicts with included value");
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// How long SAVE_CONFIG holds the reactor: the checks and the new text,
    /// then the write and the two renames. KILN_SAVE_BENCH=printer.cfg, a
    /// scratch copy (it is written back unchanged but for a new profile)
    #[test]
    #[ignore = "a measurement (KILN_SAVE_BENCH)"]
    fn bench_save_config() {
        let Ok(cfg) = std::env::var("KILN_SAVE_BENCH") else { return };
        let shared = Shared::default();
        let mut a = ConfigAutoSave::default();
        a.load_main_config(&cfg, &shared).unwrap();
        a.set("bed_mesh bench", "points", "\n1, 2\n3, 4");
        for _ in 0..5 {
            let t0 = std::time::Instant::now();
            let text = a.save_config_data(&cfg).unwrap().unwrap();
            let t1 = t0.elapsed();
            let tmp = format!("{cfg}_autosave");
            std::fs::write(&tmp, text).unwrap();
            std::fs::rename(&cfg, format!("{cfg}-old")).unwrap();
            std::fs::rename(&tmp, &cfg).unwrap();
            println!("bench_save_config: text {:.2} ms, all {:.2} ms", t1.as_secs_f64() * 1e3, t0.elapsed().as_secs_f64() * 1e3);
        }
    }

    #[test]
    fn strip_dups() {
        let fc = build_fileconfig("[b]\ny: 1\n", "t").unwrap();
        let out = ConfigAutoSave::strip_duplicates("\n[b]\ny = 2\n  cont\nz = 3\n", &fc);
        assert_eq!(out, "\n[b]\n#y = 2\n#  cont\nz = 3\n");
    }
}
