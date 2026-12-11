//! Python values as klippy's G-code modules see them: `ast.literal_eval`
//! (save_variables), `repr()`, `json.dumps` (sorted for status objects and
//! EXCLUDE_OBJECT_DEFINE JSON=1, compact for webhooks: `separators=(',',
//! ':')`), `json.loads` (CENTER/POLYGON, webhooks requests from bytes),
//! Python's `==`/`!=` with the identity shortcut of containers, and
//! configparser's read/write of save_variables' file.
//!
//! JSON is CPython 3.14's json module (Modules/_json.c, json/decoder.py):
//! ensure_ascii (\u007f and surrogate pairs too), NaN/Infinity, the key
//! conversion of int/float/bool/None keys, TypeError texts and 3.14's
//! notes, json.detect_encoding (UTF-8 with or without BOM, UTF-16/32),
//! surrogatepass, every JSONDecodeError message and position, duplicate
//! keys (the last value, the first place), ints of any size (BigInt
//! beyond i128) up to the 4300-digit limit. tests/gen_json.py writes the
//! CPython vectors the tests replay.
//!
//! Limits: ints are i128 (Python's are unbounded; json.loads keeps bigger
//! ones as BigInt digits, literal_eval refuses them), no complex numbers
//! (literal_eval takes them; kiln-host reports them as not supported).
//! Sets: repr() in CPython's order for sets of ints and bools (64-bit
//! CPython's set table, as the oracle's Python); other sets' repr is not
//! ported (`repr_exact`). A lone surrogate (from \ud800 or surrogatepass
//! bytes) can't be a Rust String: json.loads reports it as
//! `PyExc::unsupported` (when the rest of the document is valid). JSON
//! nesting deeper than JSON_MAX_DEPTH (1000) is unsupported (CPython's
//! limit is its C stack).

use kiln_motion::py;

#[derive(Clone, Debug)]
pub enum PyVal {
    None,
    Bool(bool),
    Int(i128),
    /// an int beyond i128 (json.loads): its decimal digits, as str(int)
    BigInt(String),
    Float(f64),
    Str(String),
    Bytes(Vec<u8>),
    List(Vec<PyVal>),
    Tuple(Vec<PyVal>),
    /// insertion order, as a Python dict
    Dict(Vec<(PyVal, PyVal)>),
    /// a set: its elements in insertion order (the first of equal ones)
    Set(Vec<PyVal>),
}

impl PyVal {
    pub fn str(s: &str) -> PyVal {
        PyVal::Str(s.to_string())
    }
    pub fn opt_str(s: &Option<String>) -> PyVal {
        match s {
            Some(s) => PyVal::Str(s.clone()),
            None => PyVal::None,
        }
    }
    pub fn floats(v: &[f64]) -> PyVal {
        PyVal::List(v.iter().map(|&x| PyVal::Float(x)).collect())
    }
    pub fn dict(items: Vec<(&str, PyVal)>) -> PyVal {
        PyVal::Dict(items.into_iter().map(|(k, v)| (PyVal::str(k), v)).collect())
    }
    /// Python `==` (1 == 1.0 == True; containers compare their items
    /// with PyObject_RichCompareBool: an item is equal to itself)
    pub fn py_eq(&self, o: &PyVal) -> bool {
        use PyVal::*;
        // The same object: equal, its items by identity, except a float
        // NaN (`x == x` is False only for that). A status returned again
        // compares in O(1) (stage 14).
        if std::ptr::eq(self, o) {
            return !matches!(self, Float(f) if f.is_nan());
        }
        if let Some(eq) = num_eq(self, o) {
            return eq;
        }
        match (self, o) {
            (None, None) => true,
            (Str(a), Str(b)) => a == b,
            (Bytes(a), Bytes(b)) => a == b,
            (List(a), List(b)) | (Tuple(a), Tuple(b)) => {
                a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.py_eq_bool(y))
            }
            (Set(a), Set(b)) => a.len() == b.len() && a.iter().all(|x| b.iter().any(|y| x.py_eq_bool(y))),
            (Dict(a), Dict(b)) => {
                // dict_equal: each key looked up in b, then the values;
                // b's entry at the same place first (keys are unique, so
                // the same entry a search would find)
                a.len() == b.len()
                    && a.iter().enumerate().all(|(i, (k, v))| {
                        let found = match b.get(i) {
                            Some((k2, v2)) if k.py_eq_bool(k2) => Some(v2),
                            _ => b.iter().find(|(k2, _)| k.py_eq_bool(k2)).map(|(_, v2)| v2),
                        };
                        match found {
                            Some(v2) => v.py_eq_bool(v2),
                            Option::None => false,
                        }
                    })
            }
            _ => false,
        }
    }
    /// PyObject_RichCompareBool(a, b, Py_EQ): the identity shortcut (the
    /// same object is equal, even a NaN), then `==`. Identity is the same
    /// memory: a value shared through an `Rc` (a status object returned
    /// again) is the same object, a copy is not.
    pub fn py_eq_bool(&self, o: &PyVal) -> bool {
        std::ptr::eq(self, o) || self.py_eq(o)
    }
    /// Python `a != b` (`not ==` for these types; no identity shortcut
    /// at the top: `nan != nan` is True even for the same object)
    pub fn py_ne(&self, o: &PyVal) -> bool {
        !self.py_eq(o)
    }
    /// The number as f64 for a compare as Python's (an int beyond f64
    /// is ±inf here, so only a compare with an equal huge value could
    /// differ); None for a non-number
    pub fn num_for_cmp(&self) -> Option<f64> {
        self.num()
    }
    fn num(&self) -> Option<f64> {
        match *self {
            PyVal::Bool(b) => Some(b as i32 as f64),
            PyVal::Int(i) => Some(i as f64),
            PyVal::BigInt(ref d) => Some(big_to_f64(d)),
            PyVal::Float(f) => Some(f),
            _ => None,
        }
    }
    /// hash(v) works (no list, dict or set inside)
    pub fn is_hashable(&self) -> bool {
        self.hashable()
    }
    fn hashable(&self) -> bool {
        match self {
            PyVal::List(_) | PyVal::Dict(_) | PyVal::Set(_) => false,
            PyVal::Tuple(v) => v.iter().all(|x| x.hashable()),
            _ => true,
        }
    }
}

/// Python's `==` between numbers (bool, int, float), exact as Python
/// compares an int with a float; None if either is not a number
fn num_eq(a: &PyVal, b: &PyVal) -> Option<bool> {
    use PyVal::*;
    enum N<'a> {
        I(i128),
        B(&'a str),
        F(f64),
    }
    fn n(v: &PyVal) -> Option<N<'_>> {
        Some(match v {
            Bool(b) => N::I(*b as i128),
            Int(i) => N::I(*i),
            BigInt(d) => N::B(d),
            Float(f) => N::F(*f),
            _ => return Option::None,
        })
    }
    // an integral float as its exact decimal digits
    let f_digits = |f: f64| -> Option<String> {
        (f.is_finite() && f.fract() == 0.).then(|| format!("{:.0}", f).replace("-0", "0"))
    };
    Some(match (n(a)?, n(b)?) {
        (N::I(x), N::I(y)) => x == y,
        (N::B(x), N::B(y)) => x == y,
        (N::I(_), N::B(_)) | (N::B(_), N::I(_)) => false,
        (N::F(x), N::F(y)) => x == y,
        (N::I(i), N::F(f)) | (N::F(f), N::I(i)) => {
            f.is_finite() && f.fract() == 0. && f.abs() < 1.7e38 && f as i128 == i
        }
        (N::B(d), N::F(f)) | (N::F(f), N::B(d)) => f_digits(f).as_deref() == Some(d),
    })
}

/// float(int) of an int's decimal digits (correctly rounded, as
/// PyLong_AsDouble; inf beyond the f64 range, where Python raises
/// OverflowError: see `int_to_float`)
fn big_to_f64(d: &str) -> f64 {
    py::parse_float(d).unwrap_or(f64::NAN)
}

/// Python `float(int)` for an int value: OverflowError "int too large to
/// convert to float" beyond the f64 range
pub fn int_to_float(v: &PyVal) -> Option<Result<f64, PyExc>> {
    match v {
        PyVal::Bool(b) => Some(Ok(*b as i32 as f64)),
        PyVal::Int(i) => Some(Ok(*i as f64)),
        PyVal::BigInt(d) => {
            let f = big_to_f64(d);
            Some(if f.is_finite() {
                Ok(f)
            } else {
                Err(PyExc::new("OverflowError", "int too large to convert to float"))
            })
        }
        _ => None,
    }
}

/// A Python exception as klippy's log shows it: the type as a traceback
/// names it (`json.decoder.JSONDecodeError`, `TypeError`), str(e), and
/// the notes Python 3.14 adds (json.dumps' "when serializing ...")
#[derive(Clone, Debug, PartialEq)]
pub struct PyExc {
    pub ty: &'static str,
    pub msg: String,
    pub notes: Vec<String>,
}

impl PyExc {
    pub fn new(ty: &'static str, msg: impl Into<String>) -> PyExc {
        PyExc { ty, msg: msg.into(), notes: Vec::new() }
    }
    /// something kiln-host does not model (a lone surrogate, nesting
    /// deeper than kiln-host's limit)
    pub fn unsupported(msg: impl Into<String>) -> PyExc {
        PyExc::new(UNSUPPORTED, msg)
    }
    pub fn is_unsupported(&self) -> bool {
        self.ty == UNSUPPORTED
    }
    /// traceback's last line: "TYPE: MSG"
    pub fn text(&self) -> String {
        if self.msg.is_empty() { self.ty.to_string() } else { format!("{}: {}", self.ty, self.msg) }
    }
}

pub const UNSUPPORTED: &str = "kiln_host.Unsupported";

// ---- repr() ----

/// Python `repr(str)` (kiln-py's)
pub use kiln_py::repr_str;
use kiln_py::repr_bytes;

/// Python `repr(value)`
pub fn repr(v: &PyVal) -> String {
    match v {
        PyVal::None => "None".into(),
        PyVal::Bool(b) => if *b { "True" } else { "False" }.into(),
        PyVal::Int(i) => i.to_string(),
        PyVal::BigInt(d) => d.clone(),
        PyVal::Float(f) => py::repr(*f),
        PyVal::Str(s) => repr_str(s),
        PyVal::Bytes(b) => repr_bytes(b),
        PyVal::List(l) => format!("[{}]", l.iter().map(repr).collect::<Vec<_>>().join(", ")),
        PyVal::Tuple(t) => {
            if t.len() == 1 {
                format!("({},)", repr(&t[0]))
            } else {
                format!("({})", t.iter().map(repr).collect::<Vec<_>>().join(", "))
            }
        }
        PyVal::Dict(d) => format!(
            "{{{}}}",
            d.iter().map(|(k, v)| format!("{}: {}", repr(k), repr(v))).collect::<Vec<_>>().join(", ")
        ),
        PyVal::Set(items) => {
            if items.is_empty() {
                return "set()".into();
            }
            // CPython's order where known, else insertion order (repr_exact
            // tells which)
            let order = set_order(items).unwrap_or_else(|| (0..items.len()).collect());
            format!("{{{}}}", order.iter().map(|&i| repr(&items[i])).collect::<Vec<_>>().join(", "))
        }
    }
}

/// Python `str(v)` (`%s`): a str itself, anything else its repr
pub fn str_of(v: &PyVal) -> String {
    match v {
        PyVal::Str(s) => s.clone(),
        v => repr(v),
    }
}

/// repr(v) is CPython's (false for a set whose iteration order isn't
/// modelled: elements other than ints and bools)
pub fn repr_exact(v: &PyVal) -> bool {
    match v {
        PyVal::Set(items) => set_order(items).is_some(),
        PyVal::List(l) | PyVal::Tuple(l) => l.iter().all(repr_exact),
        PyVal::Dict(d) => d.iter().all(|(k, x)| repr_exact(k) && repr_exact(x)),
        _ => true,
    }
}

/// hash(int) of 64-bit CPython (modulus 2**61 - 1, -1 is -2)
fn int_hash(i: i128) -> u64 {
    const P: i128 = (1 << 61) - 1;
    let mut h = (i.unsigned_abs() % P as u128) as i64;
    if i < 0 {
        h = -h;
    }
    if h == -1 {
        h = -2;
    }
    h as u64
}

/// setobject.c's table for `set(iterable)` of distinct ints/bools
/// (set_add_entry, set_table_resize, set_insert_clean): the iteration
/// order as indices into `items`. None for other elements.
fn set_order(items: &[PyVal]) -> Option<Vec<usize>> {
    const LINEAR_PROBES: u64 = 9;
    const PERTURB_SHIFT: u32 = 5;
    let mut hashes = Vec::with_capacity(items.len());
    for v in items {
        hashes.push(match v {
            PyVal::Int(i) => int_hash(*i),
            PyVal::Bool(b) => *b as u64,
            _ => return None,
        });
    }
    // set_insert_clean: a table without dummies or equal keys
    fn insert_clean(table: &mut [Option<(u64, usize)>], mask: u64, h: u64, k: usize) {
        let mut perturb = h;
        let mut i = h & mask;
        loop {
            if table[i as usize].is_none() {
                table[i as usize] = Some((h, k));
                return;
            }
            if i + LINEAR_PROBES <= mask {
                for j in 1..=LINEAR_PROBES {
                    if table[(i + j) as usize].is_none() {
                        table[(i + j) as usize] = Some((h, k));
                        return;
                    }
                }
            }
            perturb >>= PERTURB_SHIFT;
            i = (i.wrapping_mul(5).wrapping_add(1).wrapping_add(perturb)) & mask;
        }
    }
    let mut mask: u64 = 7;
    let mut table: Vec<Option<(u64, usize)>> = vec![None; 8];
    let mut used = 0u64;
    for (k, &h) in hashes.iter().enumerate() {
        // set_add_entry (the keys are distinct: only empty slots end it)
        let mut perturb = h;
        let mut i = h & mask;
        'probe: loop {
            let probes = if i + LINEAR_PROBES <= mask { LINEAR_PROBES } else { 0 };
            for j in 0..=probes {
                if table[(i + j) as usize].is_none() {
                    table[(i + j) as usize] = Some((h, k));
                    break 'probe;
                }
            }
            perturb >>= PERTURB_SHIFT;
            i = (i.wrapping_mul(5).wrapping_add(1).wrapping_add(perturb)) & mask;
        }
        used += 1;
        // fill == used: no dummies
        if used * 5 >= mask * 3 {
            let minused = if used > 50000 { used * 2 } else { used * 4 };
            let mut newsize = 8u64;
            while newsize <= minused {
                newsize <<= 1;
            }
            let mut nt: Vec<Option<(u64, usize)>> = vec![None; newsize as usize];
            for (hh, kk) in table.iter().flatten() {
                insert_clean(&mut nt, newsize - 1, *hh, *kk);
            }
            table = nt;
            mask = newsize - 1;
        }
    }
    Some(table.iter().flatten().map(|&(_, k)| k).collect())
}

// ---- json.dumps (CPython 3.14's C encoder, Modules/_json.c) ----

/// The json.dumps options klippy uses
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JsonFmt {
    pub sort_keys: bool,
    pub item_sep: &'static str,
    pub key_sep: &'static str,
}

/// `json.dumps(v)`
pub const JSON_DEFAULT: JsonFmt = JsonFmt { sort_keys: false, item_sep: ", ", key_sep: ": " };
/// `json.dumps(v, sort_keys=True)`
pub const JSON_SORTED: JsonFmt = JsonFmt { sort_keys: true, item_sep: ", ", key_sep: ": " };
/// webhooks.py's json_dumps: `json.dumps(obj, separators=(',', ':'))`
pub const JSON_COMPACT: JsonFmt = JsonFmt { sort_keys: false, item_sep: ",", key_sep: ":" };

/// Nesting kiln-host decodes and encodes (CPython's limit is its C stack,
/// about 20000 levels or more; deeper input is kiln-host's limit)
pub const JSON_MAX_DEPTH: usize = 1000;

/// type(v).__name__
pub fn type_name(v: &PyVal) -> &'static str {
    match v {
        PyVal::None => "NoneType",
        PyVal::Bool(_) => "bool",
        PyVal::Int(_) | PyVal::BigInt(_) => "int",
        PyVal::Float(_) => "float",
        PyVal::Str(_) => "str",
        PyVal::Bytes(_) => "bytes",
        PyVal::List(_) => "list",
        PyVal::Tuple(_) => "tuple",
        PyVal::Dict(_) => "dict",
        PyVal::Set(_) => "set",
    }
}

/// _json.c's escape_unicode with ensure_ascii (ascii_escape_unichar):
/// `"`, `\`, \b \f \n \r \t, other chars below ' ' and from 0x7f on as
/// \uXXXX (lower-case hex, surrogate pairs above the BMP)
pub fn json_str(s: &str, out: &mut String) {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{8}' => out.push_str("\\b"),
            '\u{c}' => out.push_str("\\f"),
            c if (c as u32) < 0x20 || (c as u32) > 0x7e => {
                let mut buf = [0u16; 2];
                for &u in c.encode_utf16(&mut buf).iter() {
                    out.push_str("\\u");
                    for sh in [12, 8, 4, 0] {
                        out.push(HEX[((u >> sh) & 0xf) as usize] as char);
                    }
                }
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

/// encoder_encode_float (allow_nan): NaN, Infinity, -Infinity, else
/// float.__repr__
fn json_float(f: f64, out: &mut String) {
    if f.is_nan() {
        out.push_str("NaN");
    } else if f.is_infinite() {
        out.push_str(if f > 0. { "Infinity" } else { "-Infinity" });
    } else {
        out.push_str(&py::repr(f));
    }
}

/// encoder_encode_key_value's key conversion: str, float, bool, None,
/// int; anything else a TypeError
fn json_key(k: &PyVal, out: &mut String) -> Result<(), PyExc> {
    match k {
        PyVal::Str(s) => json_str(s, out),
        _ => {
            let mut t = String::new();
            match k {
                PyVal::Float(f) => json_float(*f, &mut t),
                PyVal::Bool(b) => t.push_str(if *b { "true" } else { "false" }),
                PyVal::None => t.push_str("null"),
                PyVal::Int(i) => t.push_str(&i.to_string()),
                PyVal::BigInt(d) => t.push_str(d),
                _ => {
                    return Err(PyExc::new(
                        "TypeError",
                        format!("keys must be str, int, float, bool or None, not {}", type_name(k)),
                    ));
                }
            }
            json_str(&t, out);
        }
    }
    Ok(())
}

/// Python's `a < b` for dict keys (sort_keys sorts the (key, value)
/// tuples; keys of a dict are never equal, so the keys decide)
fn key_lt(a: &PyVal, b: &PyVal) -> Result<bool, PyExc> {
    match (a, b) {
        (PyVal::Str(x), PyVal::Str(y)) => Ok(x < y),
        _ => match (a.num(), b.num()) {
            (Some(x), Some(y)) => Ok(x < y),
            _ => Err(PyExc::new(
                "TypeError",
                format!("'<' not supported between instances of '{}' and '{}'", type_name(a), type_name(b)),
            )),
        },
    }
}

/// `sorted(d.items())` for sort_keys: list.sort (listobject.c, 3.14) on
/// the (key, value) tuples for n < 64: count_run, then binarysort, with
/// the same compares in the same order (so a NaN key lands where CPython
/// puts it, and a TypeError names the first pair CPython compares). For
/// 64 items or more the merges are not modelled (the same order unless
/// keys are NaN or of mixed types).
fn sorted_items(d: &[(PyVal, PyVal)]) -> Result<Vec<&(PyVal, PyVal)>, PyExc> {
    let mut v: Vec<&(PyVal, PyVal)> = d.iter().collect();
    let n_all = v.len();
    if n_all < 2 {
        return Ok(v);
    }
    let lt = |a: &(PyVal, PyVal), b: &(PyVal, PyVal)| key_lt(&a.0, &b.0);
    // count_run
    let mut n = 1;
    while n < n_all {
        if lt(v[n], v[n - 1])? {
            break;
        }
        n += 1;
    }
    if n < n_all {
        let mut done = false;
        if n > 1 {
            if lt(v[0], v[n - 1])? {
                done = true;
            } else {
                v[..n].reverse();
            }
        }
        if !done {
            n += 1;
            let mut neq = 0;
            while n < n_all {
                if lt(v[n], v[n - 1])? {
                    if neq > 0 {
                        v[n - neq - 1..n].reverse();
                        neq = 0;
                    }
                } else if lt(v[n - 1], v[n])? {
                    break;
                } else {
                    neq += 1;
                }
                n += 1;
            }
            if neq > 0 {
                v[n - neq - 1..n].reverse();
            }
            v[..n].reverse();
            while n < n_all {
                if lt(v[n], v[n - 1])? {
                    break;
                }
                n += 1;
            }
        }
    }
    // binarysort of the rest
    for start in n..n_all {
        let pivot = v[start];
        let (mut l, mut r) = (0, start);
        while l < r {
            let p = l + ((r - l) >> 1);
            if lt(pivot, v[p])? {
                r = p;
            } else {
                l = p + 1;
            }
        }
        v.remove(start);
        v.insert(l, pivot);
    }
    Ok(v)
}

/// encoder_listencode_obj
fn json_enc(v: &PyVal, f: JsonFmt, out: &mut String, depth: usize) -> Result<(), PyExc> {
    if depth > JSON_MAX_DEPTH {
        return Err(PyExc::unsupported("json.dumps nesting deeper than kiln-host's limit"));
    }
    match v {
        PyVal::None => out.push_str("null"),
        PyVal::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        PyVal::Int(i) => out.push_str(&i.to_string()),
        PyVal::BigInt(d) => out.push_str(d),
        PyVal::Float(x) => json_float(*x, out),
        PyVal::Str(s) => json_str(s, out),
        PyVal::Bytes(_) | PyVal::Set(_) => {
            // JSONEncoder.default
            return Err(PyExc::new(
                "TypeError",
                format!("Object of type {} is not JSON serializable", type_name(v)),
            ));
        }
        PyVal::List(l) | PyVal::Tuple(l) => {
            out.push('[');
            for (i, x) in l.iter().enumerate() {
                if i > 0 {
                    out.push_str(f.item_sep);
                }
                json_enc(x, f, out, depth + 1).map_err(|mut e| {
                    e.notes.push(format!("when serializing {} item {}", type_name(v), i));
                    e
                })?;
            }
            out.push(']');
        }
        PyVal::Dict(d) => {
            out.push('{');
            let items: Vec<&(PyVal, PyVal)> = if f.sort_keys { sorted_items(d)? } else { d.iter().collect() };
            for (i, (k, x)) in items.into_iter().enumerate() {
                if i > 0 {
                    out.push_str(f.item_sep);
                }
                json_key(k, out)?;
                out.push_str(f.key_sep);
                json_enc(x, f, out, depth + 1).map_err(|mut e| {
                    e.notes.push(format!("when serializing dict item {}", repr(k)));
                    e
                })?;
            }
            out.push('}');
        }
    }
    Ok(())
}

/// `json.dumps(v, ...)` with the given options, appended to `out`; Err is
/// Python's TypeError (str(e) in `msg`, 3.14's notes in `notes`)
pub fn json_encode(v: &PyVal, f: JsonFmt, out: &mut String) -> Result<(), PyExc> {
    json_enc(v, f, out, 0)
}

/// `json.dumps(v, sort_keys=True)`
pub fn json_dumps_sorted(v: &PyVal) -> Result<String, String> {
    let mut s = String::new();
    json_encode(v, JSON_SORTED, &mut s).map_err(|e| e.msg)?;
    Ok(s)
}

/// `json.dumps(v)` (insertion order)
pub fn json_dumps(v: &PyVal) -> Result<String, String> {
    let mut s = String::new();
    json_encode(v, JSON_DEFAULT, &mut s).map_err(|e| e.msg)?;
    Ok(s)
}

/// webhooks.py's `json_dumps(obj)`: `json.dumps(obj, separators=(',',
/// ':')).encode()` (ASCII, so the String's bytes are the bytes)
pub fn json_dumps_compact(v: &PyVal) -> Result<String, PyExc> {
    let mut s = String::new();
    #[allow(unused_mut)]
    let mut fmt = JSON_COMPACT;
    #[cfg(feature = "wrong-api")]
    {
        if wrong_api("sort") {
            fmt.sort_keys = true;
        }
        if wrong_api("sep") {
            fmt = JsonFmt { sort_keys: false, ..JSON_DEFAULT };
        }
    }
    json_encode(v, fmt, &mut s)?;
    Ok(s)
}

/// The test of the tests (feature wrong-api): KILN_WRONG_API=MODE
#[cfg(feature = "wrong-api")]
pub fn wrong_api(mode: &str) -> bool {
    std::env::var("KILN_WRONG_API").is_ok_and(|m| m == mode)
}

// ---- json.loads (json/__init__.py, json/decoder.py, Modules/_json.c) ----

/// `json.loads(s)` of a str; Err is str(e) of json's exception (see
/// `json_loads_str` for the exception)
pub fn json_loads(s: &str) -> Result<PyVal, String> {
    json_loads_str(s).map_err(|e| e.msg)
}

/// `json.loads(s)` of a str: a leading U+FEFF is "Unexpected UTF-8 BOM"
pub fn json_loads_str(s: &str) -> Result<PyVal, PyExc> {
    if s.starts_with('\u{feff}') {
        return Err(decode_error("Unexpected UTF-8 BOM (decode using utf-8-sig)", s, 0));
    }
    json_decode(s, false)
}

/// `json.loads(b)` of bytes: json.detect_encoding, `b.decode(encoding,
/// 'surrogatepass')`, then the decoder. A lone surrogate (from the bytes
/// or a \u escape) is kiln-host's limit: `PyExc::unsupported`, when the
/// document is otherwise valid (a decode or syntax error comes first, as
/// in Python).
pub fn json_loads_bytes(b: &[u8]) -> Result<PyVal, PyExc> {
    let (s, lone) = decode_detected(b)?;
    json_decode(&s, lone)
}

/// json.detect_encoding
fn detect_encoding(b: &[u8]) -> &'static str {
    if b.starts_with(&[0, 0, 0xfe, 0xff]) || b.starts_with(&[0xff, 0xfe, 0, 0]) {
        return "utf-32";
    }
    if b.starts_with(&[0xfe, 0xff]) || b.starts_with(&[0xff, 0xfe]) {
        return "utf-16";
    }
    if b.starts_with(&[0xef, 0xbb, 0xbf]) {
        return "utf-8-sig";
    }
    if b.len() >= 4 {
        if b[0] == 0 {
            return if b[1] != 0 { "utf-16-be" } else { "utf-32-be" };
        }
        if b[1] == 0 {
            return if b[2] != 0 || b[3] != 0 { "utf-16-le" } else { "utf-32-le" };
        }
    } else if b.len() == 2 {
        if b[0] == 0 {
            return "utf-16-be";
        }
        if b[1] == 0 {
            return "utf-16-le";
        }
    }
    "utf-8"
}

/// UnicodeDecodeError's str()
fn unicode_error(codec: &str, obj: &[u8], start: usize, end: usize, reason: &str) -> PyExc {
    let msg = if end == start + 1 {
        format!("'{codec}' codec can't decode byte 0x{:02x} in position {start}: {reason}", obj[start])
    } else {
        format!("'{codec}' codec can't decode bytes in position {start}-{}: {reason}", end - 1)
    };
    PyExc::new("UnicodeDecodeError", msg)
}

/// The placeholder for a lone surrogate (one char, as in Python's str)
const LONE: char = '\u{fffd}';

/// bytes.decode(detect_encoding(b), 'surrogatepass'): the text and
/// whether it has a lone surrogate (each one is a U+FFFD placeholder)
fn decode_detected(b: &[u8]) -> Result<(String, bool), PyExc> {
    match detect_encoding(b) {
        // utf_8_sig.decode: utf_8_decode of the bytes after the BOM
        "utf-8-sig" => decode_utf8(&b[3..]),
        "utf-8" => decode_utf8(b),
        // the codec named in an error is the BOM's (utf_16_decode)
        "utf-16" => {
            let le = b[0] == 0xff;
            decode_utf16(b, 2, le, if le { "utf-16-le" } else { "utf-16-be" })
        }
        "utf-16-le" => decode_utf16(b, 0, true, "utf-16-le"),
        "utf-16-be" => decode_utf16(b, 0, false, "utf-16-be"),
        "utf-32" => {
            let le = b[0] == 0xff;
            decode_utf32(b, 4, le, if le { "utf-32-le" } else { "utf-32-be" })
        }
        "utf-32-le" => decode_utf32(b, 0, true, "utf-32-le"),
        _ => decode_utf32(b, 0, false, "utf-32-be"),
    }
}

/// utf-8 with surrogatepass (an encoded surrogate ED A0..BF 80..BF passes)
fn decode_utf8(b: &[u8]) -> Result<(String, bool), PyExc> {
    let mut out = String::with_capacity(b.len());
    let mut lone = false;
    let mut i = 0;
    while i < b.len() {
        match std::str::from_utf8(&b[i..]) {
            Ok(s) => {
                out.push_str(s);
                break;
            }
            Err(e) => {
                let good = e.valid_up_to();
                out.push_str(std::str::from_utf8(&b[i..i + good]).unwrap());
                let p = i + good;
                if b.len() - p >= 3 && b[p] == 0xed && (0xa0..=0xbf).contains(&b[p + 1]) && b[p + 2] & 0xc0 == 0x80 {
                    // PyCodec_SurrogatePassErrors
                    lone = true;
                    out.push(LONE);
                    i = p + 3;
                    continue;
                }
                return Err(match e.error_len() {
                    None => unicode_error("utf-8", b, p, b.len(), "unexpected end of data"),
                    Some(n) => {
                        let lead = b[p];
                        let reason = if n == 1 && (lead < 0xc2 || lead > 0xf4) {
                            "invalid start byte"
                        } else {
                            "invalid continuation byte"
                        };
                        unicode_error("utf-8", b, p, p + n, reason)
                    }
                });
            }
        }
    }
    Ok((out, lone))
}

/// utf-16 from byte `start` (after a BOM), surrogatepass
fn decode_utf16(b: &[u8], start: usize, le: bool, codec: &str) -> Result<(String, bool), PyExc> {
    let unit = |p: usize| -> u32 {
        if le { b[p] as u32 | (b[p + 1] as u32) << 8 } else { (b[p] as u32) << 8 | b[p + 1] as u32 }
    };
    let mut out = String::with_capacity(b.len() / 2);
    let mut lone = false;
    let mut p = start;
    while p < b.len() {
        if b.len() - p < 2 {
            return Err(unicode_error(codec, b, p, b.len(), "truncated data"));
        }
        let u = unit(p);
        if !(0xd800..0xe000).contains(&u) {
            out.push(char::from_u32(u).unwrap());
            p += 2;
            continue;
        }
        if u < 0xdc00 && b.len() - p >= 4 {
            let u2 = unit(p + 2);
            if (0xdc00..0xe000).contains(&u2) {
                out.push(char::from_u32(0x10000 + ((u - 0xd800) << 10) + (u2 - 0xdc00)).unwrap());
                p += 4;
                continue;
            }
        }
        if u < 0xdc00 && b.len() - p == 3 {
            // a high surrogate and one byte: "unexpected end of data"
            // over both, which surrogatepass decodes as the surrogate
            // and then the odd byte is "truncated data"
            lone = true;
            out.push(LONE);
            p += 2;
            continue;
        }
        // surrogatepass: the lone surrogate
        lone = true;
        out.push(LONE);
        p += 2;
    }
    Ok((out, lone))
}

/// utf-32 from byte `start` (after a BOM), surrogatepass
fn decode_utf32(b: &[u8], start: usize, le: bool, codec: &str) -> Result<(String, bool), PyExc> {
    let mut out = String::with_capacity(b.len() / 4);
    let mut lone = false;
    let mut p = start;
    while p < b.len() {
        if b.len() - p < 4 {
            return Err(unicode_error(codec, b, p, b.len(), "truncated data"));
        }
        let q = [b[p], b[p + 1], b[p + 2], b[p + 3]];
        let c = if le { u32::from_le_bytes(q) } else { u32::from_be_bytes(q) };
        if c > 0x10ffff {
            return Err(unicode_error(codec, b, p, p + 4, "code point not in range(0x110000)"));
        }
        match char::from_u32(c) {
            Some(ch) => out.push(ch),
            None => {
                lone = true;
                out.push(LONE);
            }
        }
        p += 4;
    }
    Ok((out, lone))
}

/// JSONDecodeError(msg, doc, pos): "MSG: line L column C (char P)", pos a
/// byte index into `doc`, counted in chars as Python does
fn decode_error(msg: &str, doc: &str, pos: usize) -> PyExc {
    let before = &doc[..pos];
    let cpos = before.chars().count();
    let lineno = before.bytes().filter(|&c| c == b'\n').count() + 1;
    let colno = match before.rfind('\n') {
        Some(j) => cpos - doc[..j].chars().count(),
        None => cpos + 1,
    };
    PyExc::new("json.decoder.JSONDecodeError", format!("{msg}: line {lineno} column {colno} (char {cpos})"))
}

/// JSONDecoder.decode: whitespace, one value, whitespace, the end
fn json_decode(s: &str, lone_in: bool) -> Result<PyVal, PyExc> {
    let mut p = JsonP { s, b: s.as_bytes(), lone: lone_in };
    let i = p.ws(0);
    let (v, end) = match p.value(i, 0) {
        Ok(r) => r,
        Err(Fail::Stop(at)) => return Err(decode_error("Expecting value", s, at)),
        Err(Fail::Exc(e)) => return Err(e),
    };
    let end = p.ws(end);
    if end != s.len() {
        return Err(decode_error("Extra data", s, end));
    }
    if p.lone {
        return Err(PyExc::unsupported("a lone surrogate in a JSON string"));
    }
    Ok(v)
}

/// scan_once's failures: StopIteration(idx) (raw_decode turns it into
/// "Expecting value" at idx) or an exception
enum Fail {
    Stop(usize),
    Exc(PyExc),
}

impl From<PyExc> for Fail {
    fn from(e: PyExc) -> Fail {
        Fail::Exc(e)
    }
}

/// _json.c's scanner over the decoded text (byte indices; errors count
/// chars)
struct JsonP<'a> {
    s: &'a str,
    b: &'a [u8],
    lone: bool,
}

fn is_ws(c: u8) -> bool {
    matches!(c, b' ' | b'\t' | b'\n' | b'\r')
}

impl JsonP<'_> {
    fn ws(&self, mut i: usize) -> usize {
        while i < self.b.len() && is_ws(self.b[i]) {
            i += 1;
        }
        i
    }
    fn at(&self, i: usize) -> Option<u8> {
        self.b.get(i).copied()
    }
    fn err(&self, msg: &str, pos: usize) -> Fail {
        Fail::Exc(decode_error(msg, self.s, pos))
    }
    /// scan_once_unicode
    fn value(&mut self, i: usize, depth: usize) -> Result<(PyVal, usize), Fail> {
        let Some(c) = self.at(i) else { return Err(Fail::Stop(i)) };
        let rest = &self.b[i..];
        match c {
            b'"' => {
                let (s, end) = self.string(i + 1)?;
                Ok((PyVal::Str(s), end))
            }
            b'{' | b'[' => {
                if depth >= JSON_MAX_DEPTH {
                    return Err(PyExc::unsupported("JSON nesting deeper than kiln-host's limit").into());
                }
                if c == b'{' { self.object(i + 1, depth + 1) } else { self.array(i + 1, depth + 1) }
            }
            b'n' if rest.starts_with(b"null") => Ok((PyVal::None, i + 4)),
            b't' if rest.starts_with(b"true") => Ok((PyVal::Bool(true), i + 4)),
            b'f' if rest.starts_with(b"false") => Ok((PyVal::Bool(false), i + 5)),
            b'N' if rest.starts_with(b"NaN") => Ok((PyVal::Float(f64::NAN), i + 3)),
            b'I' if rest.starts_with(b"Infinity") => Ok((PyVal::Float(f64::INFINITY), i + 8)),
            b'-' if rest.starts_with(b"-Infinity") => Ok((PyVal::Float(f64::NEG_INFINITY), i + 9)),
            _ => self.number(i),
        }
    }
    /// _match_number_unicode
    fn number(&mut self, start: usize) -> Result<(PyVal, usize), Fail> {
        let digit = |p: &Self, i: usize| p.at(i).is_some_and(|c| c.is_ascii_digit());
        let mut i = start;
        if self.at(i) == Some(b'-') {
            i += 1;
            if i >= self.b.len() {
                return Err(Fail::Stop(start));
            }
        }
        match self.at(i) {
            Some(b'1'..=b'9') => {
                i += 1;
                while digit(self, i) {
                    i += 1;
                }
            }
            Some(b'0') => i += 1,
            _ => return Err(Fail::Stop(start)),
        }
        let mut is_float = false;
        if self.at(i) == Some(b'.') && digit(self, i + 1) {
            is_float = true;
            i += 2;
            while digit(self, i) {
                i += 1;
            }
        }
        if i + 1 < self.b.len() && matches!(self.b[i], b'e' | b'E') {
            let e_start = i;
            i += 1;
            if i + 1 < self.b.len() && matches!(self.b[i], b'-' | b'+') {
                i += 1;
            }
            while digit(self, i) {
                i += 1;
            }
            if self.b[i - 1].is_ascii_digit() {
                is_float = true;
            } else {
                i = e_start;
            }
        }
        let t = &self.s[start..i];
        if is_float {
            // PyFloat_FromString
            let f = py::parse_float(t).map_err(|_| Fail::Stop(start))?;
            return Ok((PyVal::Float(f), i));
        }
        Ok((parse_json_int(t)?, i))
    }
    /// scanstring_unicode (strict): from just after the opening quote
    fn string(&mut self, start: usize) -> Result<(String, usize), Fail> {
        let begin = start - 1;
        let mut out = String::new();
        let mut i = start;
        loop {
            // the chunk up to the next quote or backslash
            let chunk = i;
            let mut c = 0u8;
            while i < self.b.len() {
                c = self.b[i];
                if c == b'"' || c == b'\\' {
                    break;
                }
                if c <= 0x1f {
                    return Err(self.err("Invalid control character at", i));
                }
                i += 1;
            }
            if i >= self.b.len() || !(c == b'"' || c == b'\\') {
                return Err(self.err("Unterminated string starting at", begin));
            }
            out.push_str(&self.s[chunk..i]);
            i += 1;
            if c == b'"' {
                return Ok((out, i));
            }
            if i == self.b.len() {
                return Err(self.err("Unterminated string starting at", begin));
            }
            let e = self.b[i];
            if e != b'u' {
                let ch = match e {
                    b'"' => '"',
                    b'\\' => '\\',
                    b'/' => '/',
                    b'b' => '\u{8}',
                    b'f' => '\u{c}',
                    b'n' => '\n',
                    b'r' => '\r',
                    b't' => '\t',
                    _ => return Err(self.err("Invalid \\escape", i - 1)),
                };
                out.push(ch);
                i += 1;
                continue;
            }
            // \uXXXX: 4 hex digits
            let u_at = i;
            let next = i + 1;
            if next + 4 > self.b.len() {
                return Err(self.err("Invalid \\uXXXX escape", u_at));
            }
            let c1 = self.hex4(next).ok_or_else(|| self.err("Invalid \\uXXXX escape", u_at))?;
            let mut end = next + 4;
            let mut cp = c1;
            if (0xd800..0xdc00).contains(&c1)
                && end + 6 <= self.b.len()
                && self.b[end] == b'\\'
                && self.b[end + 1] == b'u'
            {
                let c2 = self.hex4(end + 2).ok_or_else(|| self.err("Invalid \\uXXXX escape", end + 1))?;
                if (0xdc00..0xe000).contains(&c2) {
                    cp = 0x10000 + ((c1 - 0xd800) << 10) + (c2 - 0xdc00);
                    end += 6;
                }
            }
            match char::from_u32(cp) {
                Some(ch) => out.push(ch),
                None => {
                    self.lone = true;
                    out.push(LONE);
                }
            }
            i = end;
        }
    }
    fn hex4(&self, i: usize) -> Option<u32> {
        let mut v = 0u32;
        for k in 0..4 {
            let d = (self.b[i + k] as char).to_digit(16)?;
            v = v << 4 | d;
        }
        Some(v)
    }
    /// _parse_object_unicode, from just after '{'
    fn object(&mut self, start: usize, depth: usize) -> Result<(PyVal, usize), Fail> {
        let mut d: Vec<(PyVal, PyVal)> = Vec::new();
        let mut i = self.ws(start);
        if self.at(i) != Some(b'}') {
            loop {
                if self.at(i) != Some(b'"') {
                    return Err(self.err("Expecting property name enclosed in double quotes", i));
                }
                let (k, next) = self.string(i + 1)?;
                i = self.ws(next);
                if self.at(i) != Some(b':') {
                    return Err(self.err("Expecting ':' delimiter", i));
                }
                i = self.ws(i + 1);
                let (v, next) = self.value(i, depth)?;
                // dict assignment: the last value, the first position
                match d.iter_mut().find(|(kk, _)| matches!(kk, PyVal::Str(s) if *s == k)) {
                    Some(e) => e.1 = v,
                    None => d.push((PyVal::Str(k), v)),
                }
                i = self.ws(next);
                if self.at(i) == Some(b'}') {
                    break;
                }
                if self.at(i) != Some(b',') {
                    return Err(self.err("Expecting ',' delimiter", i));
                }
                let comma = i;
                i = self.ws(i + 1);
                if self.at(i) == Some(b'}') {
                    return Err(self.err("Illegal trailing comma before end of object", comma));
                }
            }
        }
        Ok((PyVal::Dict(d), i + 1))
    }
    /// _parse_array_unicode, from just after '['
    fn array(&mut self, start: usize, depth: usize) -> Result<(PyVal, usize), Fail> {
        let mut l = Vec::new();
        let mut i = self.ws(start);
        if self.at(i) != Some(b']') {
            loop {
                let (v, next) = self.value(i, depth)?;
                l.push(v);
                i = self.ws(next);
                if self.at(i) == Some(b']') {
                    break;
                }
                if self.at(i) != Some(b',') {
                    return Err(self.err("Expecting ',' delimiter", i));
                }
                let comma = i;
                i = self.ws(i + 1);
                if self.at(i) == Some(b']') {
                    return Err(self.err("Illegal trailing comma before end of array", comma));
                }
            }
        }
        Ok((PyVal::List(l), i + 1))
    }
}

/// PyLong_FromString of the scanner's digits: i128, else the digits
/// (BigInt); over 4300 digits Python's ValueError
fn parse_json_int(t: &str) -> Result<PyVal, PyExc> {
    if let Ok(i) = t.parse::<i128>() {
        return Ok(PyVal::Int(i));
    }
    let digits = t.trim_start_matches('-').len();
    if digits > 4300 {
        return Err(PyExc::new(
            "ValueError",
            format!(
                "Exceeds the limit (4300 digits) for integer string conversion: value has {digits} digits; use sys.set_int_max_str_digits() to increase the limit"
            ),
        ));
    }
    Ok(PyVal::BigInt(t.to_string()))
}

// ---- ast.literal_eval ----

/// How ast.literal_eval failed: SyntaxError (not a Python expression) or
/// ValueError (an expression, but not a literal)
#[derive(Debug, PartialEq)]
pub enum LitErr {
    Syntax(String),
    Value(String),
    /// a literal kiln-host does not model (complex, set, huge int)
    Unsupported(String),
}

#[derive(Clone, Debug, PartialEq)]
enum Tok {
    Name(String),
    Num(String),
    Str(Vec<u8>, bool), // bytes (as UTF-8 for str), is_bytes
    Op(String),
    End,
}

/// A small Python expression parser: enough of the grammar to tell a
/// literal from another expression (ValueError) and from bad syntax
/// (SyntaxError), as literal_eval does.
#[derive(Debug)]
enum Node {
    Const(PyVal),
    Name(String),
    Tuple(Vec<Node>),
    List(Vec<Node>),
    Set(Vec<Node>),
    Dict(Vec<(Node, Node)>),
    Unary(String, Box<Node>),
    Bin(String, Box<Node>, Box<Node>),
    /// anything else valid: calls, subscripts, attributes, comparisons...
    Other,
}

fn tokenize(s: &str) -> Result<Vec<Tok>, LitErr> {
    let c: Vec<char> = s.chars().collect();
    let mut i = 0;
    let mut toks = Vec::new();
    let syn = |m: &str| LitErr::Syntax(m.to_string());
    let mut depth = 0i32;
    while i < c.len() {
        let ch = c[i];
        if ch == ' ' || ch == '\t' || ch == '\x0c' {
            i += 1;
            continue;
        }
        if ch == '\\' && c.get(i + 1) == Some(&'\n') {
            i += 2;
            continue;
        }
        if ch == '\n' || ch == '\r' {
            if depth > 0 {
                i += 1;
                continue;
            }
            // a newline ends the expression; only blank lines may follow
            if c[i..].iter().all(|x| x.is_whitespace()) {
                break;
            }
            return Err(syn("invalid syntax"));
        }
        if ch == '#' {
            while i < c.len() && c[i] != '\n' {
                i += 1;
            }
            continue;
        }
        // string prefixes
        if ch.is_alphabetic() || ch == '_' {
            let st = i;
            while i < c.len() && (c[i].is_alphanumeric() || c[i] == '_') {
                i += 1;
            }
            let word: String = c[st..i].iter().collect();
            let lw = word.to_lowercase();
            if i < c.len() && (c[i] == '\'' || c[i] == '"')
                && matches!(lw.as_str(), "r" | "u" | "b" | "br" | "rb" | "f" | "fr" | "rf")
            {
                if lw.contains('f') {
                    return Err(LitErr::Value("f-string".into()));
                }
                let (v, ni) = lex_string(&c, i, lw.contains('r'), lw.contains('b'))?;
                i = ni;
                toks.push(Tok::Str(v, lw.contains('b')));
                continue;
            }
            toks.push(Tok::Name(word));
            continue;
        }
        if ch == '\'' || ch == '"' {
            let (v, ni) = lex_string(&c, i, false, false)?;
            i = ni;
            toks.push(Tok::Str(v, false));
            continue;
        }
        if ch.is_ascii_digit() || (ch == '.' && c.get(i + 1).is_some_and(|d| d.is_ascii_digit())) {
            let st = i;
            if ch == '0' && matches!(c.get(i + 1), Some('x' | 'X' | 'o' | 'O' | 'b' | 'B')) {
                i += 2;
                while i < c.len() && (c[i].is_ascii_alphanumeric() || c[i] == '_') {
                    i += 1;
                }
            } else {
                while i < c.len() && (c[i].is_ascii_digit() || c[i] == '_') {
                    i += 1;
                }
                if i < c.len() && c[i] == '.' {
                    i += 1;
                    while i < c.len() && (c[i].is_ascii_digit() || c[i] == '_') {
                        i += 1;
                    }
                }
                if i < c.len() && (c[i] == 'e' || c[i] == 'E') {
                    let mut j = i + 1;
                    if j < c.len() && (c[j] == '+' || c[j] == '-') {
                        j += 1;
                    }
                    if j < c.len() && c[j].is_ascii_digit() {
                        i = j;
                        while i < c.len() && (c[i].is_ascii_digit() || c[i] == '_') {
                            i += 1;
                        }
                    }
                }
                if i < c.len() && (c[i] == 'j' || c[i] == 'J') {
                    i += 1;
                }
            }
            if i < c.len() && (c[i].is_alphanumeric() || c[i] == '_') {
                return Err(syn("invalid decimal literal"));
            }
            toks.push(Tok::Num(c[st..i].iter().collect()));
            continue;
        }
        let three: String = c[i..(i + 3).min(c.len())].iter().collect();
        let two: String = c[i..(i + 2).min(c.len())].iter().collect();
        let op = if ["**=", "//=", ">>=", "<<=", "..."].contains(&three.as_str()) {
            three
        } else if ["**", "//", "<<", ">>", "<=", ">=", "==", "!=", "->", ":=", "+=", "-=", "*=", "/=", "%=",
            "&=", "|=", "^=", "@="]
            .contains(&two.as_str())
        {
            two
        } else if "+-*/%@&|^~<>()[]{},:.;=".contains(ch) {
            ch.to_string()
        } else {
            return Err(syn("invalid character"));
        };
        match op.as_str() {
            "(" | "[" | "{" => depth += 1,
            ")" | "]" | "}" => depth -= 1,
            _ => {}
        }
        i += op.chars().count();
        toks.push(Tok::Op(op));
    }
    toks.push(Tok::End);
    Ok(toks)
}

fn lex_string(c: &[char], mut i: usize, raw: bool, bytes: bool) -> Result<(Vec<u8>, usize), LitErr> {
    let q = c[i];
    let triple = c.get(i + 1) == Some(&q) && c.get(i + 2) == Some(&q);
    i += if triple { 3 } else { 1 };
    let mut out: Vec<u8> = Vec::new();
    let push = |out: &mut Vec<u8>, ch: char| {
        let mut b = [0u8; 4];
        out.extend_from_slice(ch.encode_utf8(&mut b).as_bytes());
    };
    loop {
        let Some(&ch) = c.get(i) else {
            return Err(LitErr::Syntax("unterminated string literal".into()));
        };
        if ch == q && (!triple || (c.get(i + 1) == Some(&q) && c.get(i + 2) == Some(&q))) {
            i += if triple { 3 } else { 1 };
            return Ok((out, i));
        }
        if ch == '\n' && !triple {
            return Err(LitErr::Syntax("unterminated string literal".into()));
        }
        if bytes && (ch as u32) > 0x7f {
            return Err(LitErr::Syntax("bytes can only contain ASCII literal characters".into()));
        }
        if ch == '\\' {
            let Some(&e) = c.get(i + 1) else {
                return Err(LitErr::Syntax("unterminated string literal".into()));
            };
            if raw {
                push(&mut out, '\\');
                push(&mut out, e);
                i += 2;
                continue;
            }
            i += 2;
            match e {
                '\n' => {}
                '\\' => out.push(b'\\'),
                '\'' => out.push(b'\''),
                '"' => out.push(b'"'),
                'a' => out.push(7),
                'b' => out.push(8),
                'f' => out.push(12),
                'n' => out.push(b'\n'),
                'r' => out.push(b'\r'),
                't' => out.push(b'\t'),
                'v' => out.push(11),
                '0'..='7' => {
                    let mut v = e.to_digit(8).unwrap();
                    for _ in 0..2 {
                        match c.get(i).and_then(|d| d.to_digit(8)) {
                            Some(d) => {
                                v = v * 8 + d;
                                i += 1;
                            }
                            None => break,
                        }
                    }
                    if bytes {
                        out.push((v & 0xff) as u8);
                    } else {
                        push(&mut out, char::from_u32(v).unwrap());
                    }
                }
                'x' | 'u' | 'U' if !(bytes && e != 'x') => {
                    let n = match e {
                        'x' => 2,
                        'u' => 4,
                        _ => 8,
                    };
                    let hex: String = c.get(i..i + n).unwrap_or(&[]).iter().collect();
                    let v = if hex.chars().count() == n { u32::from_str_radix(&hex, 16).ok() } else { None };
                    let Some(v) = v else {
                        return Err(LitErr::Syntax("truncated \\xXX escape".into()));
                    };
                    i += n;
                    if bytes {
                        out.push(v as u8);
                    } else {
                        let Some(ch) = char::from_u32(v) else {
                            return Err(LitErr::Syntax("illegal Unicode character".into()));
                        };
                        push(&mut out, ch);
                    }
                }
                'N' if !bytes => return Err(LitErr::Unsupported("\\N{...} escape".into())),
                other => {
                    // unknown escapes stay as they are
                    out.push(b'\\');
                    push(&mut out, other);
                }
            }
            continue;
        }
        push(&mut out, ch);
        i += 1;
    }
}

struct Parser {
    t: Vec<Tok>,
    i: usize,
}

impl Parser {
    fn peek(&self) -> &Tok {
        &self.t[self.i]
    }
    fn is_op(&self, o: &str) -> bool {
        matches!(self.peek(), Tok::Op(x) if x == o)
    }
    fn is_name(&self, n: &str) -> bool {
        matches!(self.peek(), Tok::Name(x) if x == n)
    }
    fn eat(&mut self, o: &str) -> bool {
        if self.is_op(o) {
            self.i += 1;
            return true;
        }
        false
    }
    fn syn<T>(&self) -> Result<T, LitErr> {
        Err(LitErr::Syntax("invalid syntax".into()))
    }
    /// expression list at the top (a bare `1, 2` is a tuple)
    fn top(&mut self) -> Result<Node, LitErr> {
        let first = self.test()?;
        if !self.is_op(",") {
            return Ok(first);
        }
        let mut items = vec![first];
        while self.eat(",") {
            if matches!(self.peek(), Tok::End) {
                break;
            }
            items.push(self.test()?);
        }
        Ok(Node::Tuple(items))
    }
    fn test(&mut self) -> Result<Node, LitErr> {
        if self.is_name("lambda") {
            // skip to the end: valid but not a literal
            while !matches!(self.peek(), Tok::End) && !self.is_op(",") && !self.is_op(")") {
                self.i += 1;
            }
            return Ok(Node::Other);
        }
        let n = self.or_test()?;
        if self.is_name("if") {
            self.i += 1;
            self.or_test()?;
            if !self.is_name("else") {
                return self.syn();
            }
            self.i += 1;
            self.test()?;
            return Ok(Node::Other);
        }
        Ok(n)
    }
    fn or_test(&mut self) -> Result<Node, LitErr> {
        let mut n = self.and_test()?;
        while self.is_name("or") {
            self.i += 1;
            self.and_test()?;
            n = Node::Other;
        }
        Ok(n)
    }
    fn and_test(&mut self) -> Result<Node, LitErr> {
        let mut n = self.not_test()?;
        while self.is_name("and") {
            self.i += 1;
            self.not_test()?;
            n = Node::Other;
        }
        Ok(n)
    }
    fn not_test(&mut self) -> Result<Node, LitErr> {
        if self.is_name("not") {
            self.i += 1;
            self.not_test()?;
            return Ok(Node::Other);
        }
        self.comparison()
    }
    fn comparison(&mut self) -> Result<Node, LitErr> {
        let mut n = self.binop(0)?;
        loop {
            let cmp = ["<", ">", "==", ">=", "<=", "!="].iter().any(|o| self.is_op(o));
            if cmp {
                self.i += 1;
            } else if self.is_name("in") || self.is_name("is") {
                self.i += 1;
                if self.is_name("not") {
                    self.i += 1;
                }
            } else if self.is_name("not") && matches!(&self.t[self.i + 1], Tok::Name(x) if x == "in") {
                self.i += 2;
            } else {
                break;
            }
            self.binop(0)?;
            n = Node::Other;
        }
        Ok(n)
    }
    fn binop(&mut self, level: usize) -> Result<Node, LitErr> {
        const LEVELS: [&[&str]; 6] = [&["|"], &["^"], &["&"], &["<<", ">>"], &["+", "-"], &["*", "/", "//", "%", "@"]];
        if level == LEVELS.len() {
            return self.factor();
        }
        let mut n = self.binop(level + 1)?;
        loop {
            let Tok::Op(o) = self.peek().clone() else { break };
            if !LEVELS[level].contains(&o.as_str()) {
                break;
            }
            self.i += 1;
            let r = self.binop(level + 1)?;
            n = Node::Bin(o, Box::new(n), Box::new(r));
        }
        Ok(n)
    }
    fn factor(&mut self) -> Result<Node, LitErr> {
        if let Tok::Op(o) = self.peek().clone()
            && (o == "+" || o == "-" || o == "~")
        {
            self.i += 1;
            let n = self.factor()?;
            return Ok(Node::Unary(o, Box::new(n)));
        }
        self.power()
    }
    fn power(&mut self) -> Result<Node, LitErr> {
        let n = self.atom_expr()?;
        if self.eat("**") {
            self.factor()?;
            return Ok(Node::Other);
        }
        Ok(n)
    }
    fn atom_expr(&mut self) -> Result<Node, LitErr> {
        let mut n = self.atom()?;
        loop {
            if self.eat("(") {
                self.args(")")?;
                n = Node::Other;
            } else if self.eat("[") {
                self.args("]")?;
                n = Node::Other;
            } else if self.eat(".") {
                if !matches!(self.peek(), Tok::Name(_)) {
                    return self.syn();
                }
                self.i += 1;
                n = Node::Other;
            } else {
                break;
            }
        }
        Ok(n)
    }
    /// call arguments or a subscript, up to `close` (contents not kept)
    fn args(&mut self, close: &str) -> Result<(), LitErr> {
        while !self.eat(close) {
            if matches!(self.peek(), Tok::End) {
                return self.syn();
            }
            if self.eat("*") || self.eat("**") {
                self.test()?;
            } else if self.eat(":") {
            } else {
                self.test()?;
                if self.eat("=") || self.eat(":") {
                    if !self.is_op(close) && !self.is_op(",") {
                        self.test()?;
                    }
                }
            }
            if !self.eat(",") && !self.is_op(close) {
                return self.syn();
            }
        }
        Ok(())
    }
    fn atom(&mut self) -> Result<Node, LitErr> {
        let t = self.peek().clone();
        match t {
            Tok::Name(n) => {
                self.i += 1;
                Ok(match n.as_str() {
                    "True" => Node::Const(PyVal::Bool(true)),
                    "False" => Node::Const(PyVal::Bool(false)),
                    "None" => Node::Const(PyVal::None),
                    "if" | "else" | "for" | "in" | "is" | "and" | "or" | "not" | "lambda" | "def" | "class"
                    | "return" | "import" | "from" | "while" | "with" | "pass" | "yield" | "del" | "global"
                    | "assert" | "raise" | "try" | "except" | "finally" | "break" | "continue" | "async"
                    | "await" | "nonlocal" | "elif" | "as" => return self.syn(),
                    _ => Node::Name(n),
                })
            }
            Tok::Num(s) => {
                self.i += 1;
                Ok(Node::Const(parse_number(&s)?))
            }
            Tok::Str(..) => {
                // adjacent strings concatenate
                let mut acc: Vec<u8> = Vec::new();
                let mut kind: Option<bool> = None;
                while let Tok::Str(v, b) = self.peek().clone() {
                    if kind.is_some_and(|k| k != b) {
                        return Err(LitErr::Syntax("cannot mix bytes and nonbytes literals".into()));
                    }
                    kind = Some(b);
                    acc.extend(v);
                    self.i += 1;
                }
                Ok(Node::Const(if kind == Some(true) {
                    PyVal::Bytes(acc)
                } else {
                    PyVal::Str(String::from_utf8_lossy(&acc).into_owned())
                }))
            }
            Tok::Op(o) if o == "(" => {
                self.i += 1;
                if self.eat(")") {
                    return Ok(Node::Tuple(Vec::new()));
                }
                let first = self.test()?;
                if self.is_name("for") {
                    return self.comprehension(")");
                }
                if self.eat(")") {
                    return Ok(first);
                }
                let mut items = vec![first];
                while self.eat(",") {
                    if self.is_op(")") {
                        break;
                    }
                    items.push(self.test()?);
                }
                if !self.eat(")") {
                    return self.syn();
                }
                Ok(Node::Tuple(items))
            }
            Tok::Op(o) if o == "[" => {
                self.i += 1;
                let mut items = Vec::new();
                if self.eat("]") {
                    return Ok(Node::List(items));
                }
                items.push(self.test()?);
                if self.is_name("for") {
                    return self.comprehension("]");
                }
                while self.eat(",") {
                    if self.is_op("]") {
                        break;
                    }
                    items.push(self.test()?);
                }
                if !self.eat("]") {
                    return self.syn();
                }
                Ok(Node::List(items))
            }
            Tok::Op(o) if o == "{" => {
                self.i += 1;
                if self.eat("}") {
                    return Ok(Node::Dict(Vec::new()));
                }
                let k = self.test()?;
                if self.eat(":") {
                    let v = self.test()?;
                    if self.is_name("for") {
                        return self.comprehension("}");
                    }
                    let mut items = vec![(k, v)];
                    while self.eat(",") {
                        if self.is_op("}") {
                            break;
                        }
                        let k = self.test()?;
                        if !self.eat(":") {
                            return self.syn();
                        }
                        items.push((k, self.test()?));
                    }
                    if !self.eat("}") {
                        return self.syn();
                    }
                    return Ok(Node::Dict(items));
                }
                if self.is_name("for") {
                    return self.comprehension("}");
                }
                let mut items = vec![k];
                while self.eat(",") {
                    if self.is_op("}") {
                        break;
                    }
                    items.push(self.test()?);
                }
                if !self.eat("}") {
                    return self.syn();
                }
                Ok(Node::Set(items))
            }
            Tok::Op(o) if o == "..." => {
                self.i += 1;
                Ok(Node::Other)
            }
            _ => self.syn(),
        }
    }
    fn comprehension(&mut self, close: &str) -> Result<Node, LitErr> {
        let mut depth = 1;
        while depth > 0 {
            match self.peek() {
                Tok::End => return self.syn(),
                Tok::Op(o) if o == "(" || o == "[" || o == "{" => depth += 1,
                Tok::Op(o) if o == ")" || o == "]" || o == "}" => depth -= 1,
                _ => {}
            }
            self.i += 1;
        }
        let _ = close;
        Ok(Node::Other)
    }
}

fn parse_number(s: &str) -> Result<PyVal, LitErr> {
    let bad = || LitErr::Syntax("invalid literal".into());
    let l = s.to_ascii_lowercase();
    if l.ends_with('j') {
        return Err(LitErr::Unsupported("complex numbers".into()));
    }
    let clean = |t: &str| -> Result<String, LitErr> {
        if t.starts_with('_') || t.ends_with('_') || t.contains("__") {
            return Err(bad());
        }
        Ok(t.replace('_', ""))
    };
    for (p, radix) in [("0x", 16), ("0o", 8), ("0b", 2)] {
        if let Some(d) = l.strip_prefix(p) {
            let d = clean(d.trim_start_matches('_'))?;
            if d.is_empty() {
                return Err(bad());
            }
            return i128::from_str_radix(&d, radix)
                .map(PyVal::Int)
                .map_err(|_| LitErr::Unsupported("int beyond i128".into()));
        }
    }
    if l.contains('.') || l.contains('e') {
        let t = clean(&l)?;
        return py::parse_float(&t).map(PyVal::Float).map_err(|_| bad());
    }
    let t = clean(&l)?;
    if t.len() > 1 && t.starts_with('0') && t.chars().any(|c| c != '0') {
        return Err(LitErr::Syntax("leading zeros in decimal integer literals are not permitted".into()));
    }
    t.parse::<i128>().map(PyVal::Int).map_err(|_| LitErr::Unsupported("int beyond i128".into()))
}

fn malformed(n: &Node) -> LitErr {
    let what = match n {
        Node::Name(x) => format!("<ast.Name object> ({x})"),
        _ => "node".into(),
    };
    LitErr::Value(format!("malformed node or string: {what}"))
}

fn eval(n: &Node) -> Result<PyVal, LitErr> {
    match n {
        Node::Const(v) => Ok(v.clone()),
        Node::Tuple(items) => Ok(PyVal::Tuple(items.iter().map(eval).collect::<Result<_, _>>()?)),
        Node::List(items) => Ok(PyVal::List(items.iter().map(eval).collect::<Result<_, _>>()?)),
        Node::Set(items) => {
            // set(map(_convert, node.elts))
            let mut s: Vec<PyVal> = Vec::new();
            for i in items {
                let v = eval(i)?;
                if !v.hashable() {
                    return Err(LitErr::Value("unhashable type".into()));
                }
                if !s.iter().any(|x| x.py_eq(&v)) {
                    s.push(v);
                }
            }
            Ok(PyVal::Set(s))
        }
        Node::Dict(items) => {
            let mut d: Vec<(PyVal, PyVal)> = Vec::new();
            for (k, v) in items {
                let k = eval(k)?;
                let v = eval(v)?;
                if !k.hashable() {
                    return Err(LitErr::Value("unhashable type".into()));
                }
                if let Some(e) = d.iter_mut().find(|(kk, _)| kk.py_eq(&k)) {
                    e.1 = v;
                } else {
                    d.push((k, v));
                }
            }
            Ok(PyVal::Dict(d))
        }
        Node::Unary(op, x) if op == "+" || op == "-" => match &**x {
            // literal_eval: UnaryOp(UAdd/USub) on an int/float constant only
            Node::Const(PyVal::Int(i)) => Ok(PyVal::Int(if op == "-" { -i } else { *i })),
            Node::Const(PyVal::Float(f)) => Ok(PyVal::Float(if op == "-" { -f } else { *f })),
            Node::Unary(..) | Node::Const(_) | Node::Name(_) | Node::Bin(..) => Err(malformed(x)),
            other => Err(malformed(other)),
        },
        // BinOp is allowed only as number +/- complex
        other => Err(malformed(other)),
    }
}

/// `ast.literal_eval(s)` for a str argument
pub fn literal_eval(s: &str) -> Result<PyVal, LitErr> {
    let s = s.trim_start_matches([' ', '\t']);
    let toks = tokenize(s)?;
    if toks.len() == 1 {
        return Err(LitErr::Syntax("invalid syntax".into()));
    }
    let mut p = Parser { t: toks, i: 0 };
    let n = p.top()?;
    if !matches!(p.peek(), Tok::End) {
        return Err(LitErr::Syntax("invalid syntax".into()));
    }
    eval(&n)
}

// ---- configparser (save_variables' file) ----

/// configparser.ConfigParser() read of one file, the parts save_variables
/// uses: sections, `key = value` / `key: value` (keys lower case), values
/// continued on indented lines, `#` and `;` comment lines. Err is any
/// configparser error (the caller reports "Unable to parse existing
/// variable file").
pub fn configparser_read(text: &str) -> Result<Vec<(String, Vec<(String, String)>)>, String> {
    let mut sections: Vec<(String, Vec<(String, String)>)> = Vec::new();
    // (section index, key, value lines) of the option being read
    let mut cur: Option<usize> = None;
    let mut last_key: Option<(usize, usize)> = None;
    let mut indent_level = 0usize;
    for (lineno, raw) in text.split_inclusive('\n').enumerate() {
        let line = raw.trim_end_matches(['\n', '\r']);
        let stripped = py::strip(line);
        let is_comment = stripped.starts_with('#') || stripped.starts_with(';');
        if is_comment {
            continue;
        }
        let cur_indent = line.len() - line.trim_start_matches(py::is_space).len();
        if stripped.is_empty() {
            // empty lines inside a value are kept (as '') then stripped at
            // the end; configparser's empty_lines_in_values=True
            if let Some((s, k)) = last_key {
                sections[s].1[k].1.push('\n');
            }
            continue;
        }
        if let Some((s, k)) = last_key
            && cur_indent > indent_level
        {
            let v = &mut sections[s].1[k].1;
            v.push('\n');
            v.push_str(stripped);
            continue;
        }
        indent_level = cur_indent;
        if stripped.starts_with('[') {
            let Some(end) = stripped.find(']') else {
                return Err(format!("File contains parsing errors: line {}", lineno + 1));
            };
            let name = &stripped[1..end];
            if sections.iter().any(|(n, _)| n == name) {
                return Err(format!("While reading: section {name:?} already exists"));
            }
            sections.push((name.to_string(), Vec::new()));
            cur = Some(sections.len() - 1);
            last_key = None;
            continue;
        }
        let Some(s) = cur else {
            return Err(format!("File contains no section headers. line {}", lineno + 1));
        };
        let pos = stripped.find(['=', ':']);
        let Some(pos) = pos else {
            return Err(format!("Source contains parsing errors: line {}", lineno + 1));
        };
        let key = py::strip(&stripped[..pos]).to_lowercase();
        let val = py::strip(&stripped[pos + 1..]).to_string();
        if key.is_empty() {
            return Err(format!("Source contains parsing errors: line {}", lineno + 1));
        }
        if sections[s].1.iter().any(|(k, _)| *k == key) {
            return Err(format!("While reading: option {key:?} in section already exists"));
        }
        sections[s].1.push((key, val));
        last_key = Some((s, sections[s].1.len() - 1));
    }
    for (_, opts) in sections.iter_mut() {
        for (_, v) in opts.iter_mut() {
            *v = v.trim_end_matches(['\n', ' ', '\t']).to_string();
        }
    }
    Ok(sections)
}

/// BasicInterpolation.before_get for one option of a section
pub fn interpolate(opts: &[(String, String)], value: &str, depth: usize) -> Result<String, String> {
    if depth > 10 {
        return Err("InterpolationDepthError".into());
    }
    let mut out = String::new();
    let mut rest = value;
    while let Some(p) = rest.find('%') {
        out.push_str(&rest[..p]);
        rest = &rest[p..];
        let c = rest[1..].chars().next();
        match c {
            Some('%') => {
                out.push('%');
                rest = &rest[2..];
            }
            Some('(') => {
                let Some(end) = rest.find(")s") else {
                    return Err("InterpolationSyntaxError: bad interpolation variable reference".into());
                };
                let name = rest[2..end].to_lowercase();
                let Some((_, v)) = opts.iter().find(|(k, _)| *k == name) else {
                    return Err("InterpolationMissingOptionError".into());
                };
                if v.contains('%') {
                    out.push_str(&interpolate(opts, v, depth + 1)?);
                } else {
                    out.push_str(v);
                }
                rest = &rest[end + 2..];
            }
            _ => return Err("InterpolationSyntaxError: '%' must be followed by '%' or '('".into()),
        }
    }
    out.push_str(rest);
    Ok(out)
}

/// BasicInterpolation.before_set: Err is configparser's ValueError text
pub fn check_set(value: &str) -> Result<(), String> {
    let tmp = value.replace("%%", "");
    // _interpvar_re: %\(([^)]+)\)s
    let mut t = String::new();
    let mut rest = tmp.as_str();
    while let Some(p) = rest.find("%(") {
        t.push_str(&rest[..p]);
        let after = &rest[p + 2..];
        match after.find(')') {
            Some(q) if q > 0 && after[q + 1..].starts_with('s') => rest = &after[q + 2..],
            _ => {
                t.push_str(&rest[p..p + 2]);
                rest = after;
            }
        }
    }
    t.push_str(rest);
    if let Some(p) = t.find('%') {
        return Err(format!("invalid interpolation syntax in {} at position {}", repr_str(value), p));
    }
    Ok(())
}

/// ConfigParser.write for one section
pub fn configparser_write(section: &str, opts: &[(String, String)]) -> String {
    let mut s = format!("[{section}]\n");
    for (k, v) in opts {
        s.push_str(&format!("{} = {}\n", k, v.replace('\n', "\n\t")));
    }
    s.push('\n');
    s
}

#[cfg(test)]
mod tests {
    // Python's == (CPython 3.14): the same object is equal to itself, a
    // float NaN is not (`x = float('nan'); x == x` is False, `[x] == [x]`
    // True); dicts compare by key, whatever their order; the place hint
    // of dict_equal finds the same entry as a search
    #[test]
    fn py_eq_identity_and_dict_order() {
        use super::PyVal;
        let nan = PyVal::Float(f64::NAN);
        assert!(!nan.py_eq(&nan));
        assert!(nan.py_ne(&nan));
        let l = PyVal::List(vec![PyVal::Float(f64::NAN), PyVal::Int(1)]);
        assert!(l.py_eq(&l));
        assert!(!l.py_eq(&l.clone()));
        let d = PyVal::dict(vec![("a", PyVal::Int(1)), ("b", PyVal::Float(2.0)), ("c", PyVal::str("x"))]);
        assert!(d.py_eq(&d));
        let e = PyVal::dict(vec![("c", PyVal::str("x")), ("a", PyVal::Float(1.0)), ("b", PyVal::Int(2))]);
        assert!(d.py_eq(&e) && e.py_eq(&d));
        let f = PyVal::dict(vec![("a", PyVal::Int(1)), ("c", PyVal::Float(2.0)), ("b", PyVal::str("x"))]);
        assert!(!d.py_eq(&f));
        let g = PyVal::dict(vec![("a", PyVal::Int(1)), ("b", PyVal::Float(2.0)), ("d", PyVal::str("x"))]);
        assert!(!d.py_eq(&g));
        let i = PyVal::Int(7);
        assert!(i.py_eq(&i) && !i.py_ne(&i));
    }

    #[test]
    fn set_repr_cpython() {
        // repr(ast.literal_eval(s)) printed by CPython 3.14 (x86-64)
        let cases: &[(&str, &str)] = &[
            ("{1, 2}", "{1, 2}"),
            ("{2, 1}", "{1, 2}"),
            ("{8, 0, 16}", "{8, 0, 16}"),
            ("{-1, -2, 7}", "{7, -1, -2}"),
            ("{100, 3, 1000000, -5, 9, 17, 25, 33, 41}", "{1000000, 33, 3, 100, 9, 41, 17, 25, -5}"),
            ("{True, 1, 0, False}", "{0, True}"),
            ("{0, 37, 74, 10, 47, 84, 20, 57, 94, 30, 67, 3, 40, 77, 13, 50, 87, 23, 60, 97, 33, 70, 6, 43, 80, 16, 53, 90, 26, 63, 100, 36, 73, 9, 46, 83, 19, 56, 93, 29}", "{0, 3, 6, 9, 10, 13, 16, 19, 20, 23, 26, 29, 30, 33, 36, 37, 40, 43, 46, 47, 50, 53, 56, 57, 60, 63, 67, 70, 73, 74, 77, 80, 83, 84, 87, 90, 93, 94, 97, 100}"),
            ("{2305843009213693952, 2305843009213693951, 4611686018427387904, -2305843009213693952}", "{2305843009213693951, 2305843009213693952, 4611686018427387904, -2305843009213693952}"),
            ("{5, 13, 21, 29, 37, 45}", "{37, 5, 13, 45, 21, 29}"),
            ("{1, 9, 17, 25, 33, 41, 49, 57, 65, 73, 81}", "{1, 33, 65, 9, 41, 73, 17, 49, 81, 25, 57}"),
            ("{-1}", "{-1}"),
            ("{-50000, -42081, -34162, -26243, -18324, -10405, -2486, 5433, 13352, 21271, 29190, 37109, 45028, -47056, -39137, -31218, -23299, -15380, -7461, 458, 8377, 16296, 24215, 32134, 40053, 47972, -44112, -36193, -28274, -20355, -12436, -4517, 3402, 11321, 19240, 27159, 35078, 42997, -49087, -41168, -33249, -25330, -17411, -9492, -1573, 6346, 14265, 22184, 30103, 38022, 45941, -46143, -38224, -30305, -22386, -14467, -6548, 1371, 9290, 17209, 25128, 33047, 40966, 48885, -43199, -35280, -27361, -19442, -11523, -3604, 4315, 12234, 20153, 28072, 35991, 43910, -48174, -40255, -32336, -24417, -16498, -8579, -660, 7259, 15178, 23097, 31016, 38935, 46854, -45230, -37311, -29392, -21473, -13554, -5635, 2284, 10203, 18122, 26041, 33960, 41879, 49798, -42286, -34367, -26448, -18529, -10610, -2691, 5228, 13147, 21066, 28985, 36904, 44823, -47261, -39342, -31423, -23504, -15585, -7666, 253, 8172, 16091, 24010, 31929, 39848, 47767, -44317, -36398, -28479, -20560, -12641, -4722, 3197, 11116, 19035, 26954, 34873, 42792, -49292, -41373, -33454, -25535, -17616, -9697, -1778, 6141, 14060, 21979, 29898, 37817, 45736, -46348, -38429, -30510, -22591, -14672, -6753, 1166, 9085, 17004, 24923, 32842, 40761, 48680, -43404, -35485, -27566, -19647, -11728, -3809, 4110, 12029, 19948, 27867, 35786, 43705, -48379, -40460, -32541, -24622, -16703, -8784, -865, 7054, 14973, 22892, 30811, 38730, 46649, -45435, -37516, -29597, -21678, -13759, -5840, 2079, 9998, 17917, 25836, 33755, 41674, 49593, -42491, -34572, -26653, -18734, -10815, -2896, 5023, 12942, 20861, 28780, 36699, 44618, -47466, -39547, -31628, -23709, -15790, -7871, 48, 7967, 15886, 23805, 31724, 39643, 47562, -44522, -36603, -28684, -20765, -12846, -4927, 2992, 10911, 18830, 26749, 34668, 42587, -49497, -41578, -33659, -25740, -17821, -9902, -1983, 5936, 13855, 21774, 29693, 37612, 45531, -46553, -38634, -30715, -22796, -14877, -6958, 961, 8880, 16799, 24718, 32637, 40556, 48475, -43609, -35690, -27771, -19852, -11933, -4014, 3905, 11824, 19743, 27662, 35581, 43500, -48584, -40665, -32746, -24827, -16908, -8989, -1070, 6849, 14768, 22687, 30606, 38525, 46444, -45640, -37721, -29802, -21883, -13964, -6045, 1874, 9793, 17712}", "{-42491, 29190, 40966, -30715, -31218, -19442, -7666, 4110, 15886, 27662, -44522, 27159, 38935, -32746, -33249, -21473, -9697, 2079, 17917, 13855, -46553, 13352, 25128, 36904, 48680, -47056, -35280, -23504, -11728, 48, 11824, -48584, 11321, 23097, 34873, 46649, -49087, -37311, -25535, -13759, -1983, 9793, -2486, 9290, 21066, 32842, 44618, -39342, -27566, -15790, -4014, -4517, 7259, 19035, 30811, 42587, -41373, -29597, -17821, -6045, -18324, -6548, 5228, 17004, 28780, 40556, -43404, 40053, -31628, -19852, -20355, -8579, 3197, 14973, 26749, 38525, -45435, 38022, 49798, -33659, -21883, -34162, -22386, -10610, 1166, 12942, 24718, -47466, 24215, 35991, 47767, -35690, -36193, -24417, -12641, -865, 10911, 22687, -49497, 22184, 33960, 45736, -37721, -50000, -38224, -26448, 6141, -14672, -2896, 8880, 8377, 20153, 31929, 43705, -40255, -28479, -16703, -4927, 6849, 6346, 18122, 29898, 41674, -42286, -30510, -18734, -6958, -7461, 4315, 16091, 27867, 39643, -44317, -32541, -20765, -8989, -9492, 2284, 14060, 25836, 37612, -46348, 37109, 48885, -34572, -22796, -11523, -23299, 253, 12029, 23805, 35581, -48379, 35078, 46854, -36603, -24827, -25330, -13554, -1778, 9998, 21774, -38634, 21271, 33047, 44823, -39137, -27361, -15585, -3809, 7967, 19743, -40665, 19240, 31016, 42792, -41168, -29392, -17616, -5840, 5936, 17712, 5433, 17209, 28985, 40761, -43199, -5635, -31423, -19647, -7871, 3905, 3402, 15178, 26954, 38730, -45230, -33454, -21678, -9902, 1874, -10405, 1371, 13147, 24923, 36699, 48475, -47261, 47972, -35485, -23709, -11933, -12436, -660, 11116, 22892, 34668, 46444, -49292, 45941, -37516, -25740, -13964, -14467, -26243, -2691, 9085, 20861, 32637, -39547, 32134, 43910, -27771, -28274, -16498, -4722, 7054, 18830, 29693, 30606, -41578, 30103, 41879, -29802, -42081, -30305, -18529, -6753, 5023, 16799, -43609, 16296, 28072, 39848, -44112, -32336, -20560, -8784, 2992, 14768, -45640, 14265, 26041, 37817, 49593, -46143, -34367, -22591, -10815, 961, 458, 12234, 24010, 35786, 47562, -48174, -36398, -24622, -12846, -1070, -1573, 10203, 21979, 33755, 45531, -38429, 45028, -26653, -14877, -15380, -3604, 8172, 19948, 31724, 43500, -40460, 42997, -28684, -16908, -17411}"),
        ];
        for (src, want) in cases {
            let v = literal_eval(src).unwrap_or_else(|e| panic!("{src}: {e:?}"));
            assert!(repr_exact(&v));
            assert_eq!(repr(&v), *want, "{src}");
        }
        let v = literal_eval("{'a', 1}").unwrap();
        assert!(!repr_exact(&v));
        assert!(json_dumps_sorted(&v).unwrap_err().contains("set is not JSON serializable"));
    }

    use super::*;

    fn le(s: &str) -> String {
        match literal_eval(s) {
            Ok(v) => repr(&v),
            Err(LitErr::Syntax(_)) => "SyntaxError".into(),
            Err(LitErr::Value(_)) => "ValueError".into(),
            Err(LitErr::Unsupported(m)) => format!("unsupported {m}"),
        }
    }

    #[test]
    fn literals() {
        assert_eq!(le("42"), "42");
        assert_eq!(le("-7"), "-7");
        assert_eq!(le("0.1"), "0.1");
        assert_eq!(le("1e20"), "1e+20");
        assert_eq!(le("1.5e-7"), "1.5e-07");
        assert_eq!(le("0x1F"), "31");
        assert_eq!(le("1_000"), "1000");
        assert_eq!(le("'hello world'"), "'hello world'");
        assert_eq!(le("\"it's\""), "\"it's\"");
        assert_eq!(le("'a\"b\\'c'"), "'a\"b\\'c'");
        assert_eq!(le("'tab\\there\\nnl \\x41 \\u00e9'"), "'tab\\there\\nnl A é'");
        assert_eq!(le("[1, 2.5, 'x', None, True]"), "[1, 2.5, 'x', None, True]");
        assert_eq!(le("{'z': 0.25, 'b': [1, {'c': False}], 3: 'three'}"), "{'z': 0.25, 'b': [1, {'c': False}], 3: 'three'}");
        assert_eq!(le("(5,)"), "(5,)");
        assert_eq!(le("()"), "()");
        assert_eq!(le(" [ 1 ,2 ] "), "[1, 2]");
        assert_eq!(le("-0.0"), "-0.0");
        assert_eq!(le("abc"), "ValueError");
        assert_eq!(le("1+2"), "ValueError");
        assert_eq!(le("f(1)"), "ValueError");
        assert_eq!(le("1 +"), "SyntaxError");
        assert_eq!(le("[1,"), "SyntaxError");
        assert_eq!(le("abc def"), "SyntaxError");
        assert_eq!(le(""), "SyntaxError");
        assert_eq!(le("1e400"), "inf");
        assert_eq!(le("--1"), "ValueError");
        assert_eq!(le("b'x\\x00'"), "b'x\\x00'");
        assert_eq!(le("1, 2"), "(1, 2)");
        assert_eq!(le("{1: 2, 1.0: 3}"), "{1: 3}");
    }

    #[test]
    fn json() {
        let v = literal_eval("{'b': [1, 2.0, None], 'a': 'é\"', 'c': (True,)}").unwrap();
        assert_eq!(json_dumps_sorted(&v).unwrap(), "{\"a\": \"\\u00e9\\\"\", \"b\": [1, 2.0, null], \"c\": [true]}");
        let v = json_loads("[[40,40],[60.5,40e0]]").unwrap();
        assert_eq!(repr(&v), "[[40, 40], [60.5, 40.0]]");
    }

    fn unhex(s: &str) -> Vec<u8> {
        if s == "-" {
            return Vec::new();
        }
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    fn unhex_str(s: &str) -> String {
        String::from_utf8(unhex(s)).unwrap()
    }

    /// '__nan__' strings (keys and values) as NaN floats
    fn nan_marker(v: PyVal) -> PyVal {
        match v {
            PyVal::Str(s) if s == "__nan__" => PyVal::Float(f64::NAN),
            PyVal::List(l) => PyVal::List(l.into_iter().map(nan_marker).collect()),
            PyVal::Tuple(l) => PyVal::Tuple(l.into_iter().map(nan_marker).collect()),
            PyVal::Set(l) => PyVal::Set(l.into_iter().map(nan_marker).collect()),
            PyVal::Dict(d) => PyVal::Dict(d.into_iter().map(|(k, x)| (nan_marker(k), nan_marker(x))).collect()),
            v => v,
        }
    }

    /// tests/json_vectors.txt (tests/gen_json.py: CPython's json.loads of
    /// bytes and str, json.dumps with three formats)
    #[test]
    fn json_cpython_vectors() {
        let text = include_str!("../tests/json_vectors.txt");
        let (mut n, mut bad) = (0, Vec::new());
        for line in text.lines().filter(|l| !l.starts_with('#')) {
            let f: Vec<&str> = line.split('\t').collect();
            n += 1;
            let got = match f[0] {
                "L" | "S" => {
                    let r = if f[0] == "L" {
                        json_loads_bytes(&unhex(f[1]))
                    } else {
                        json_loads_str(&unhex_str(f[1]))
                    };
                    match r {
                        Ok(v) => format!("ok\t{}", hex(json_dumps_compact(&v).unwrap().as_bytes())),
                        Err(e) if e.is_unsupported() => "unsupported".to_string(),
                        Err(e) => format!("err\t{}\t{}", e.ty, hex(e.msg.as_bytes())),
                    }
                }
                "D" => {
                    let v = nan_marker(literal_eval(&unhex_str(f[2])).unwrap());
                    let fmt = match f[1] {
                        "default" => JSON_DEFAULT,
                        "sorted" => JSON_SORTED,
                        _ => JSON_COMPACT,
                    };
                    let mut s = String::new();
                    match json_encode(&v, fmt, &mut s) {
                        Ok(()) => format!("ok\t{}", hex(s.as_bytes())),
                        Err(e) => format!("err\t{}\t{}\t{}", e.ty, hex(e.msg.as_bytes()), hex(e.notes.join("\x1f").as_bytes())),
                    }
                }
                k => panic!("vector kind {k}"),
            };
            let want = if f[0] == "D" { f[3..].join("\t") } else { f[2..].join("\t") };
            if got != want {
                bad.push(format!("{line}\n  got {got}"));
            }
        }
        assert!(n > 2000, "{n} vectors");
        assert!(bad.is_empty(), "{} of {n} differ:\n{}", bad.len(), bad.iter().take(20).cloned().collect::<Vec<_>>().join("\n"));
    }

    fn hex(b: &[u8]) -> String {
        if b.is_empty() {
            return "-".into();
        }
        b.iter().map(|c| format!("{c:02x}")).collect()
    }

    #[test]
    fn configparser() {
        let s = configparser_read("[Variables]\na = 1\nB: 'x'\nc = [1,\n  2]\n\n").unwrap();
        assert_eq!(s[0].1, vec![("a".into(), "1".into()), ("b".into(), "'x'".into()), ("c".into(), "[1,\n2]".into())]);
        assert_eq!(interpolate(&[], "'100%%'", 0).unwrap(), "'100%'");
        assert!(check_set("'100%'").is_err());
        assert!(check_set("'100%%'").is_ok());
    }
}
