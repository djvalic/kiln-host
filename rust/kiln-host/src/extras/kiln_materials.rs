//! Kiln's klipper/extras/kiln_materials.py (Kiln PR #125, creator5-port-125
//! db243972): the material helpers ifs.py imports since then (the parsers,
//! the type -> temperature table, load_material, update_material,
//! material_status, spool_text), moved here from ifs/model.rs; ifs/model.rs
//! re-exports them. The [kiln_materials] section itself (each tool's
//! material on a printer with several hotends, [kiln_tools], the Creator 5)
//! is not ported: kiln-host refuses it at load (kiln-host --unported), as
//! it does the other multi-tool modules.

use crate::pyval::{self, PyVal};

/// kiln_materials.MATERIAL_TEMPS (the config shapes have the table with
/// temp_<type>: [ifs]'s material_temps)
pub const MATERIAL_TEMPS: [(&str, f64); 7] =
    [("PLA", 220.), ("PLA-CF", 220.), ("SILK", 230.), ("TPU", 230.), ("ABS", 250.), ("PETG", 250.), ("PETG-CF", 250.)];

/// kiln_materials.SPOOL_FIELDS, SPOOL_TEXT_MAX, SPOOL_TEXT_BAD,
/// BED_TEMP_MAX (the default bed_max), SPOOL_ID_MAX
pub const SPOOL_FIELDS: [&str; 5] = ["spool_id", "vendor", "name", "filament_id", "bed_temp"];
pub const SPOOL_TEXT_MAX: usize = 64;
pub const SPOOL_TEXT_BAD: [char; 5] = ['"', '\'', '\\', ';', '%'];
pub const BED_TEMP_MAX: i64 = 130;
pub const SPOOL_ID_MAX: i64 = (1 << 31) - 1;

#[optimize(size)]
pub fn is_hex(c: char) -> bool {
    c.is_ascii_hexdigit()
}

// kiln_materials.parse_color: '#RRGGBB', 'RRGGBB', '#RGB' or 'RGB' -> (r, g, b), or
// None. re.match(r"^#?([0-9a-fA-F]{3}|[0-9a-fA-F]{6})$", text.strip()):
// after strip() no final "\n" is left for the `$`
#[optimize(size)]
pub fn parse_color(text: &str) -> Option<(i64, i64, i64)> {
    let t = kiln_py::strip(text);
    let digits = t.strip_prefix('#').unwrap_or(t);
    let n = digits.chars().count();
    if !(n == 3 || n == 6) || !digits.chars().all(is_hex) {
        return None;
    }
    let digits: String = if n == 3 { digits.chars().flat_map(|c| [c, c]).collect() } else { digits.to_string() };
    let v = i64::from_str_radix(&digits, 16).ok()?;
    Some((v >> 16 & 0xff, v >> 8 & 0xff, v & 0xff))
}

// kiln_materials.format_color: '#RRGGBB', or None for an empty or invalid colour
#[optimize(size)]
pub fn format_color(text: &str) -> Option<String> {
    parse_color(text).map(|(r, g, b)| format!("#{r:02X}{g:02X}{b:02X}"))
}

// kiln_materials.parse_material: the material name (upper case) or None; Err for
// an unusable one (ValueError)
#[optimize(size)]
pub fn parse_material(text: &str) -> Result<Option<String>, ()> {
    let t = kiln_py::strip(text);
    if t.is_empty() || t == "?" {
        return Ok(None);
    }
    // r"^[A-Za-z0-9+_.-]{1,16}$" (no "\n" left after strip)
    let n = t.chars().count();
    if n > 16 || !t.chars().all(|c| c.is_ascii_alphanumeric() || "+_.-".contains(c)) {
        return Err(());
    }
    Ok(Some(t.to_ascii_uppercase()))
}

/// A slot's or tool's entry (kiln_materials.empty_material: type, color, temp, then
/// SPOOL_FIELDS, the dict's order)
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Material {
    pub mtype: Option<String>,
    pub color: Option<String>,
    pub temp: Option<f64>,
    pub spool_id: Option<i64>,
    pub vendor: Option<String>,
    pub name: Option<String>,
    pub filament_id: Option<String>,
    pub bed_temp: Option<i64>,
}

#[optimize(size)]
fn opt_str(v: &Option<String>) -> PyVal {
    v.as_ref().map_or(PyVal::None, |s| PyVal::str(s))
}

#[optimize(size)]
fn opt_int(v: Option<i64>) -> PyVal {
    v.map_or(PyVal::None, |i| PyVal::Int(i as i128))
}

impl Material {
    /// The spool fields as Python values, SPOOL_FIELDS' order
    #[optimize(size)]
    pub fn spool_items(&self) -> [(&'static str, PyVal); 5] {
        [
            ("spool_id", opt_int(self.spool_id)),
            ("vendor", opt_str(&self.vendor)),
            ("name", opt_str(&self.name)),
            ("filament_id", opt_str(&self.filament_id)),
            ("bed_temp", opt_int(self.bed_temp)),
        ]
    }
    /// dict(m): the saved form (ifs_materials)
    #[optimize(size)]
    pub fn to_py(&self) -> PyVal {
        let mut d = vec![
            ("type", opt_str(&self.mtype)),
            ("color", opt_str(&self.color)),
            ("temp", self.temp.map_or(PyVal::None, PyVal::Float)),
        ];
        d.extend(self.spool_items());
        PyVal::dict(d)
    }
    /// any(m.values()): a value set that is true in Python
    #[optimize(size)]
    pub fn any_set(&self) -> bool {
        let s = |v: &Option<String>| v.as_ref().is_some_and(|t| !t.is_empty());
        let i = |v: Option<i64>| v.is_some_and(|x| x != 0);
        s(&self.mtype) || s(&self.color) || self.temp.is_some_and(|t| t != 0.) || i(self.spool_id) || s(&self.vendor) || s(&self.name) || s(&self.filament_id) || i(self.bed_temp)
    }
    #[optimize(size)]
    fn clear_spool(&mut self) {
        self.spool_id = None;
        self.vendor = None;
        self.name = None;
        self.filament_id = None;
        self.bed_temp = None;
    }
}

// kiln_materials.set_material_type: another type is another spool (its details
// cleared); the same type keeps them
#[optimize(size)]
pub fn set_material_type(m: &mut Material, mtype: Option<String>) {
    if mtype != m.mtype {
        m.clear_spool();
    }
    m.mtype = mtype;
}

/// `"" if text is None else str(text)` of a value (a command's text, or a
/// saved variable)
#[optimize(size)]
fn text_of(v: &PyVal) -> String {
    match v {
        PyVal::None => String::new(),
        _ => crate::pyval::str_of(v),
    }
}

// kiln_materials.parse_slot_text: VENDOR=, NAME=, FILAMENT_ID=: the text as sent
// (spaces around dropped), None for empty; Err if it can't be kept
#[optimize(size)]
pub fn parse_slot_text(v: &PyVal) -> Result<Option<String>, ()> {
    let s = text_of(v);
    let t = kiln_py::strip(&s);
    if t.is_empty() {
        return Ok(None);
    }
    if t.chars().count() > SPOOL_TEXT_MAX || !t.chars().all(kiln_py::isprintable) || t.chars().any(|c| SPOOL_TEXT_BAD.contains(&c)) {
        return Err(());
    }
    Ok(Some(t.to_string()))
}

// kiln_materials.parse_spool_id: SPOOL_ID=: whole number from 1, None for empty; Err
// otherwise (a bool too)
#[optimize(size)]
pub fn parse_spool_id(v: &PyVal) -> Result<Option<i64>, ()> {
    if matches!(v, PyVal::Bool(_)) {
        return Err(());
    }
    let s = text_of(v);
    let t = kiln_py::strip(&s);
    if t.is_empty() {
        return Ok(None);
    }
    // r"^[1-9][0-9]{0,9}$" (no "\n" left after strip)
    let b = t.as_bytes();
    if b.len() > 10 || !(b'1'..=b'9').contains(&b[0]) || !b.iter().all(u8::is_ascii_digit) {
        return Err(());
    }
    let n: i64 = t.parse().map_err(|_| ())?;
    if n > SPOOL_ID_MAX {
        return Err(());
    }
    Ok(Some(n))
}

// kiln_materials.parse_bed_temp: BED_TEMP=: 0..bed_max, whole or a plain
// decimal (rounded half to even); None for empty or 0; Err otherwise
#[optimize(size)]
pub fn parse_bed_temp(v: &PyVal, bed_max: i64) -> Result<Option<i64>, ()> {
    if matches!(v, PyVal::Bool(_)) {
        return Err(());
    }
    let s = text_of(v);
    let t = kiln_py::strip(&s);
    if t.is_empty() {
        return Ok(None);
    }
    // r"^[0-9]{1,3}(\.[0-9]{1,3})?$"
    let (whole, frac) = match t.split_once('.') {
        Some((w, f)) => (w, Some(f)),
        None => (t, None),
    };
    let digits = |s: &str, n: usize| (1..=n).contains(&s.len()) && s.bytes().all(|b| b.is_ascii_digit());
    if !digits(whole, 3) || frac.is_some_and(|f| !digits(f, 3)) {
        return Err(());
    }
    let x = kiln_py::parse_float(t).map_err(|_| ())?;
    if x > bed_max as f64 {
        return Err(());
    }
    // int(round(t))
    let deg = x.round_ties_even() as i64;
    if x > 0. && deg == 0 {
        return Err(());
    }
    Ok(if deg == 0 { None } else { Some(deg) })
}

/// `(text or "")` of a saved value for parse_color/parse_material: Err
/// for a truthy value that isn't a str (Python's AttributeError on .strip())
#[optimize(size)]
pub fn saved_text(v: Option<&PyVal>) -> Result<String, String> {
    match v {
        None | Some(PyVal::None) => Ok(String::new()),
        Some(PyVal::Str(s)) => Ok(s.clone()),
        Some(v) if !truthy(v) => Ok(String::new()),
        Some(v) => Err(format!("AttributeError: '{}' object has no attribute 'strip'", pyval::type_name(v))),
    }
}

/// Python's truth value of a saved value
#[optimize(size)]
pub fn truthy(v: &PyVal) -> bool {
    match v {
        PyVal::None => false,
        PyVal::Bool(b) => *b,
        PyVal::Int(i) => *i != 0,
        PyVal::Float(f) => *f != 0.,
        PyVal::Str(s) => !s.is_empty(),
        PyVal::List(l) | PyVal::Tuple(l) | PyVal::Set(l) => !l.is_empty(),
        PyVal::Dict(d) => !d.is_empty(),
        PyVal::Bytes(b) => !b.is_empty(),
        PyVal::BigInt(_) => true,
    }
}

#[optimize(size)]
pub fn dict_get<'a>(d: &'a [(PyVal, PyVal)], key: &str) -> Option<&'a PyVal> {
    d.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == key)).map(|(_, v)| v)
}

// kiln_materials.load_material: a saved entry (a dict from save_variables)
// as an entry, a field that can't be used left empty; Err: the Python's
// exception (a type or color that is neither text nor empty)
#[optimize(size)]
pub fn load_material(m: &[(PyVal, PyVal)], bed_max: i64) -> Result<Material, String> {
    let mut out = Material::default();
    if let Ok(t) = parse_material(&saved_text(dict_get(m, "type"))?) {
        out.mtype = t;
    }
    out.color = format_color(&saved_text(dict_get(m, "color"))?);
    // float(t) if isinstance(t, (int, float)) and t > 0 (True is 1.0)
    out.temp = match dict_get(m, "temp") {
        Some(PyVal::Int(i)) if *i > 0 => Some(*i as f64),
        Some(PyVal::Bool(true)) => Some(1.),
        Some(PyVal::Float(f)) if *f > 0. => Some(*f),
        _ => None,
    };
    // Spool details (1.12); one that can't be used is dropped
    let none = PyVal::None;
    let text = |f: &str| match dict_get(m, f) {
        Some(v @ PyVal::Str(_)) => v.clone(),
        _ => PyVal::None,
    };
    out.spool_id = parse_spool_id(dict_get(m, "spool_id").unwrap_or(&none)).unwrap_or(None);
    out.vendor = parse_slot_text(&text("vendor")).unwrap_or(None);
    out.name = parse_slot_text(&text("name")).unwrap_or(None);
    out.filament_id = parse_slot_text(&text("filament_id")).unwrap_or(None);
    out.bed_temp = parse_bed_temp(dict_get(m, "bed_temp").unwrap_or(&none), bed_max).unwrap_or(None);
    Ok(out)
}

/// kiln_materials.material_args: TYPE=, COLOR=, TEMP= and the spool fields
/// (SPOOL_FIELDS' order) as sent; None: absent
#[derive(Clone, Debug, Default)]
pub struct MaterialArgs {
    pub mtype: Option<String>,
    pub color: Option<String>,
    pub temp: Option<String>,
    pub spool: [Option<String>; 5],
}

// kiln_materials.material_args (get: gcmd.get(name, None))
#[optimize(size)]
pub fn material_args(get: impl Fn(&str) -> Option<String>) -> MaterialArgs {
    MaterialArgs {
        mtype: get("TYPE"),
        color: get("COLOR"),
        temp: get("TEMP"),
        spool: SPOOL_FIELDS.map(|f| get(&f.to_uppercase())),
    }
}

const TEXT_RULE: &str = "must be at most 64 printable characters, without \" ' \\ ; or % (text with spaces or # goes in double quotes)";

// kiln_materials.update_material: m with vals applied, as a new entry:
// absent keeps, empty clears, a new type clears the spool's details; Err
// the MaterialError's text (naming cmd) when a value can't be used or
// none is given
#[optimize(size)]
pub fn update_material(m: &Material, vals: &MaterialArgs, cmd: &str, bed_max: i64) -> Result<Material, String> {
    if vals.mtype.is_none() && vals.color.is_none() && vals.temp.is_none() && vals.spool.iter().all(Option::is_none) {
        return Err(format!("{cmd} needs TYPE=, COLOR=, TEMP=, SPOOL_ID=, VENDOR=, NAME=, FILAMENT_ID= or BED_TEMP="));
    }
    let mut m = m.clone();
    if let Some(t) = &vals.mtype {
        match parse_material(t) {
            Ok(p) => set_material_type(&mut m, p),
            Err(()) => return Err(format!("{cmd}: bad TYPE '{t}'")),
        }
    }
    if let Some(c) = &vals.color {
        if !kiln_py::strip(c).is_empty() && parse_color(c).is_none() {
            return Err(format!("{cmd}: COLOR must be RRGGBB or RGB hex"));
        }
        m.color = format_color(c);
    }
    if let Some(t) = &vals.temp {
        let v = if kiln_py::strip(t).is_empty() {
            0.
        } else {
            kiln_py::parse_float(t).map_err(|_| format!("{cmd}: bad TEMP '{t}'"))?
        };
        if v != 0. && !(150. <= v && v <= 350.) {
            return Err(format!("{cmd}: TEMP must be 150-350"));
        }
        m.temp = if v != 0. { Some(v) } else { None };
    }
    // The spool's details (1.12): stored as sent, empty = clear; with a
    // new TYPE, set after the type change cleared them
    for (i, f) in SPOOL_FIELDS.iter().enumerate() {
        let Some(v) = &vals.spool[i] else { continue };
        let pv = PyVal::str(v);
        let bad = |what: String| format!("{cmd}: {} {what}", f.to_uppercase());
        match *f {
            "spool_id" => m.spool_id = parse_spool_id(&pv).map_err(|_| bad("must be a whole number from 1, no leading zeros".into()))?,
            "bed_temp" => {
                m.bed_temp = parse_bed_temp(&pv, bed_max)
                    .map_err(|_| bad(format!("must be 0-{bed_max} (whole degrees or a plain decimal, 0 clears)")))?
            }
            _ => {
                let t = parse_slot_text(&pv).map_err(|_| bad(TEXT_RULE.into()))?;
                match *f {
                    "vendor" => m.vendor = t,
                    "name" => m.name = t,
                    _ => m.filament_id = t,
                }
            }
        }
    }
    Ok(m)
}

// kiln_materials.material_temp: the entry's handling temperature, its
// own, else its type's (temps: the type's from the section's table)
#[optimize(size)]
pub fn material_temp(m: &Material, temps: impl Fn(&str) -> Option<f64>) -> Option<f64> {
    if let Some(t) = m.temp.filter(|t| *t != 0.) {
        return Some(t);
    }
    m.mtype.as_deref().and_then(temps)
}

// kiln_materials.material_status: type, color, temp (material_temp's),
// the spool fields
#[optimize(size)]
pub fn material_status(m: &Material, temp: Option<f64>) -> PyVal {
    let mut d = vec![
        ("type", m.mtype.as_ref().map_or(PyVal::None, |t| PyVal::str(t))),
        ("color", m.color.as_ref().map_or(PyVal::None, |t| PyVal::str(t))),
        ("temp", temp.map_or(PyVal::None, PyVal::Float)),
    ];
    d.extend(m.spool_items());
    PyVal::dict(d)
}

// kiln_materials.spool_text: the spool details of an entry for a reply,
// "" none
#[optimize(size)]
pub fn spool_text(m: &Material) -> String {
    let mut parts: Vec<String> = Vec::new();
    if let Some(id) = m.spool_id {
        parts.push(format!("spool {id}"));
    }
    for t in [&m.vendor, &m.name].into_iter().flatten() {
        if !t.is_empty() {
            parts.push(t.clone());
        }
    }
    if let Some(f) = m.filament_id.as_ref().filter(|f| !f.is_empty()) {
        parts.push(format!("[{f}]"));
    }
    if let Some(b) = m.bed_temp.filter(|b| *b != 0) {
        parts.push(format!("bed {b}C"));
    }
    if parts.is_empty() { String::new() } else { format!(" {}", parts.join(" ")) }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Values from CPython running klipper/extras/kiln_materials.py
    // (update_material with cmd KILN_SET_MATERIAL, load_material and
    // spool_text, another bed_max than the AD5X's)
    #[test]
    #[optimize(size)]
    fn update_and_load_as_python() {
        let args = |pairs: &[(&str, &str)]| {
            material_args(|n| pairs.iter().find(|(k, _)| *k == n).map(|(_, v)| v.to_string()))
        };
        let cmd = "KILN_SET_MATERIAL";
        let m = Material::default();
        let err = |pairs: &[(&str, &str)], bm: i64| update_material(&m, &args(pairs), cmd, bm).unwrap_err();
        assert_eq!(err(&[], 130), "KILN_SET_MATERIAL needs TYPE=, COLOR=, TEMP=, SPOOL_ID=, VENDOR=, NAME=, FILAMENT_ID= or BED_TEMP=");
        let ok = update_material(
            &m,
            &args(&[("TYPE", "pla"), ("COLOR", "abc"), ("TEMP", "215"), ("SPOOL_ID", "7"), ("VENDOR", " Jayo "), ("BED_TEMP", "135")]),
            cmd,
            140,
        )
        .unwrap();
        assert_eq!(
            pyval::repr(&ok.to_py()),
            "{'type': 'PLA', 'color': '#AABBCC', 'temp': 215.0, 'spool_id': 7, 'vendor': 'Jayo', 'name': None, 'filament_id': None, 'bed_temp': 135}"
        );
        assert_eq!(err(&[("BED_TEMP", "135")], 130), "KILN_SET_MATERIAL: BED_TEMP must be 0-130 (whole degrees or a plain decimal, 0 clears)");
        assert_eq!(err(&[("TEMP", "100")], 130), "KILN_SET_MATERIAL: TEMP must be 150-350");
        assert_eq!(err(&[("TYPE", "a b")], 130), "KILN_SET_MATERIAL: bad TYPE 'a b'");
        assert_eq!(err(&[("COLOR", "xyz")], 130), "KILN_SET_MATERIAL: COLOR must be RRGGBB or RGB hex");
        assert_eq!(err(&[("SPOOL_ID", "012")], 130), "KILN_SET_MATERIAL: SPOOL_ID must be a whole number from 1, no leading zeros");
        assert_eq!(
            err(&[("NAME", "a;b")], 130),
            "KILN_SET_MATERIAL: NAME must be at most 64 printable characters, without \" ' \\ ; or % (text with spaces or # goes in double quotes)"
        );
        assert_eq!(err(&[("TEMP", "x")], 130), "KILN_SET_MATERIAL: bad TEMP 'x'");
        let s = PyVal::str;
        let saved = vec![
            (s("type"), s("petg")),
            (s("color"), s("#0f0")),
            (s("temp"), PyVal::Bool(true)),
            (s("spool_id"), PyVal::Int(5)),
            (s("vendor"), PyVal::Int(3)),
            (s("name"), s("n")),
            (s("bed_temp"), s("135")),
        ];
        assert_eq!(
            pyval::repr(&load_material(&saved, 140).unwrap().to_py()),
            "{'type': 'PETG', 'color': '#00FF00', 'temp': 1.0, 'spool_id': 5, 'vendor': None, 'name': 'n', 'filament_id': None, 'bed_temp': 135}"
        );
        let m = Material { spool_id: Some(5), vendor: Some("V".into()), name: Some("N".into()), filament_id: Some("F".into()), bed_temp: Some(60), ..Default::default() };
        assert_eq!(spool_text(&m), " spool 5 V N [F] bed 60C");
        assert_eq!(material_temp(&Material { mtype: Some("PLA".into()), ..Default::default() }, |t| (t == "PLA").then_some(220.)), Some(220.));
    }
}
