//! klipper/extras/ifs.py's constants and pure functions (Kiln
//! v1.0.1-next c783e3df): the activity decode, the slot text parsers, the
//! flush volume formula with the stock colour quirk, the status reply
//! parsers. Python's float maths as CPython does it: libm cos/sin/pow,
//! math.hypot as CPython's vector_norm (gcode_arcs.rs), colorsys in plain
//! f64 operations in the Python's order, no fusing.

use std::hint::black_box;

use crate::pyval::PyVal;

unsafe extern "C" {
    fn cos(x: f64) -> f64;
    fn sin(x: f64) -> f64;
}

/// ifs.UNIT_CHANNELS: the channels of one IFS unit; MAX_CHANNELS: a
/// splitter's four units as channels 1-16 (channel c on unit (c - 1) // 4
/// as channel (c - 1) % 4 + 1, F13's masks merged 4 bits per unit,
/// "channel_count: n" added to F13)
pub const UNIT_CHANNELS: i64 = 4;
pub const MAX_CHANNELS: i64 = 16;
/// A per-slot list's size (MAX_CHANNELS)
pub const MAX_SLOTS: usize = MAX_CHANNELS as usize;
/// F13 replies in a row that must report a lower channel count before it
/// is used (a splitter's reply without channel_count reads as 4); never
/// in a print
pub const SHRINK_REPLIES: i64 = 2;

/// ifs.STATE_READY, STATE_FAULT, STATE_HOMING
pub const STATE_READY: i64 = 5;
pub const STATE_FAULT: i64 = 0x7f;
pub const STATE_HOMING: i64 = 0x7e;

/// ifs.REFUSALS
pub const REFUSALS: [&str; 5] = ["not ready", "not exist", "no channel selected", "no chan", "error"];

/// ifs.BAUDS (the keys; the termios constants are dev::tty's)
pub const BAUDS: [i64; 4] = [9600, 57600, 115200, 230400];

/// ifs.ACTIVITY_STRIDE, WHOLE_BOARD_ACTIVITY, CHANNEL_ACTIVITY (dict order)
pub const ACTIVITY_STRIDE: i64 = 11;
pub const WHOLE_BOARD_ACTIVITY: [(i64, &str); 5] =
    [(1, "selecting"), (3, "polling"), (STATE_READY, "ready"), (STATE_HOMING, "homing"), (STATE_FAULT, "driver_error")];
pub const CHANNEL_ACTIVITY: [(i64, &str); 6] =
    [(7, "clamped"), (10, "loading"), (11, "loading"), (12, "unclamping"), (14, "unloading"), (15, "unloading")];

/// ifs.OPERATIONS, PHASES
pub const OPERATIONS: [&str; 10] = ["load", "unload", "swap", "eject", "prefeed", "refill", "tune", "select", "feed", "retract"];
pub const PHASES: [&str; 9] = ["heating", "cutting", "unloading", "homing", "selecting", "feeding", "purging", "priming", "homing_printer"];

/// ifs.MATERIAL_TEMPS (the config shape has the table with temp_<type>)
pub const MATERIAL_TEMPS: [(&str, f64); 7] =
    [("PLA", 220.), ("PLA-CF", 220.), ("SILK", 230.), ("TPU", 230.), ("ABS", 250.), ("PETG", 250.), ("PETG-CF", 250.)];

/// ifs.REFILL_MATCHES, MAP_MODES
pub const REFILL_MATCHES: [&str; 3] = ["exact", "similar", "any"];
pub const MAP_MODES: [&str; 2] = ["fixed", "loaded"];

/// ifs.FILAMENT_SCAN_BYTES, PRINT_END_STATES
pub const FILAMENT_SCAN_BYTES: u64 = 128 * 1024;
pub const PRINT_END_STATES: [&str; 4] = ["complete", "cancelled", "error", "standby"];

/// ifs.PRIME_AT_PRINT_MARGIN, RECONNECT_INTERVAL, MCU_FEED_STEP_TIME,
/// RUNOUT_SETTLE_TIME, PURGE_OUT_MARGIN
pub const PRIME_AT_PRINT_MARGIN: f64 = 5.;
pub const RECONNECT_INTERVAL: f64 = 10.;
pub const MCU_FEED_STEP_TIME: f64 = 0.5;
pub const RUNOUT_SETTLE_TIME: f64 = 2.;
/// ifs.PURGE_OUT_MARGIN: how much more than the slot's tube (its tuned
/// load distance, else load_length) _purge_out may push out
pub const PURGE_OUT_MARGIN: f64 = 100.;

/// ifs.LED_RED, LED_GREEN, LED_INTERVAL
pub const LED_RED: &str = "output_pin _ifs_led_red";
pub const LED_GREEN: &str = "output_pin _ifs_led_green";
pub const LED_INTERVAL: f64 = 0.5;

/// ifs.FIND_STEP, FIND_RESULTS
pub const FIND_STEP: f64 = 5.;
pub const FIND_RESULTS: [&str; 5] = ["found", "pick", "tube", "none", "error"];

/// ifs.TUNE_SPEEDS, TUNE_TUBE_STEPS, TUNE_VARS
pub const TUNE_SPEEDS: [f64; 10] = [300., 600., 900., 1200., 1500., 1800., 2100., 2400., 2700., 3000.];
pub const TUNE_TUBE_STEPS: [f64; 4] = [70., 50., 35., 25.];
pub const TUNE_VARS: [&str; 4] = ["ifs_speed", "ifs_unload_dist", "ifs_tube_unload", "ifs_flush"];

// ifs.load_dist_var: the save variable of a channel's tuned load distance
#[optimize(size)]
pub fn load_dist_var(chan: i64) -> String {
    format!("ifs_load_dist_{chan}")
}

/// ifs.LOADED_SOURCES, SAVED_SOURCES
pub const LOADED_SOURCES: [&str; 3] = ["kiln", "user", "adopted"];
pub const SAVED_SOURCES: [&str; 2] = ["user", "adopted"];

/// ifs.SPOOL_FIELDS, SPOOL_TEXT_MAX, SPOOL_TEXT_BAD, BED_TEMP_MAX,
/// SPOOL_ID_MAX
pub const SPOOL_FIELDS: [&str; 5] = ["spool_id", "vendor", "name", "filament_id", "bed_temp"];
pub const SPOOL_TEXT_MAX: usize = 64;
pub const SPOOL_TEXT_BAD: [char; 5] = ['"', '\'', '\\', ';', '%'];
pub const BED_TEMP_MAX: i64 = 130;
pub const SPOOL_ID_MAX: i64 = (1 << 31) - 1;

/// ifs.IfsError (and SlotEmpty, HeadNotClear by their text): `fault` as
/// the Python's; `not_ported` marks a path kiln-host stops at (a later
/// package's)
#[derive(Clone, Debug, PartialEq)]
pub struct IfsError {
    pub msg: String,
    pub fault: bool,
    pub not_ported: bool,
}

impl IfsError {
    #[optimize(size)]
    pub fn new(msg: impl Into<String>, fault: bool) -> IfsError {
        IfsError { msg: msg.into(), fault, not_ported: false }
    }
    /// kiln-host doesn't run this part yet: "kiln-host: WHAT is not ported yet"
    #[optimize(size)]
    pub fn not_ported(what: &str) -> IfsError {
        IfsError { msg: format!("kiln-host: {what} is not ported yet"), fault: false, not_ported: true }
    }
}

// ifs.decode_activity: FFS_state -> (activity name, channel or 0);
// (None, None) if unknown. count: the channels in use; active: F13's chan
// (0 none): a splitter passes the active unit's state on, so a channel
// state is put on the unit of the active channel
#[optimize(size)]
pub fn decode_activity(state: Option<i64>, count: i64, active: i64) -> (Option<String>, Option<i64>) {
    let Some(state) = state else { return (None, None) };
    if let Some((_, name)) = WHOLE_BOARD_ACTIVITY.iter().find(|(k, _)| *k == state) {
        return (Some(name.to_string()), Some(0));
    }
    for (base, name) in CHANNEL_ACTIVITY {
        let off = state - base;
        // Python's // and % on ints (off >= 0 here)
        if off >= 0 && off % ACTIVITY_STRIDE == 0 && off / ACTIVITY_STRIDE < count {
            let mut chan = off / ACTIVITY_STRIDE + 1;
            if active != 0 && active <= count {
                // Python's // and % (chan >= 1; active may be negative)
                chan = ((chan - 1) % UNIT_CHANNELS + 1) + (active - 1).div_euclid(UNIT_CHANNELS) * UNIT_CHANNELS;
            }
            return (Some(name.to_string()), Some(chan));
        }
    }
    (Some(format!("unknown({state})")), Some(0))
}

// IFS._fmt_move's number: "%g" (IFS._fmt), or on a splitter (whole)
// "%d" % (max(1, int(round(v))),): round() halves to even
#[optimize(size)]
pub fn fmt_move(v: f64, whole: bool) -> String {
    if !whole {
        return kiln_template::pyfmt::fmt_g(v, 6, false, false);
    }
    let r = v.round_ties_even();
    if r < 1. { "1".to_string() } else { kiln_py::fmt_f(r, 0) }
}

// IFS._set_channel_count's tool map: the tools it has keep their slot,
// new tools their own slot, a tool aimed at a slot that is gone its own
#[optimize(size)]
pub fn remap_tool_map(old: &[i64], count: i64) -> Vec<i64> {
    (0..count as usize).map(|t| if t < old.len() && old[t] <= count { old[t] } else { t as i64 + 1 }).collect()
}

// IFS._update_channel_count's st.get('channel_count'): None when absent
// or not 1-16
#[optimize(size)]
pub fn reported_count(v: Option<i128>) -> Option<i64> {
    v.filter(|r| (1..=MAX_CHANNELS as i128).contains(r)).map(|r| r as i64)
}

// ifs.mask_channels: bitmask (bit 0 = channel 1) -> 1-based channels
// 1..=count
#[optimize(size)]
pub fn mask_channels(mask: Option<i64>, count: i64) -> Vec<i64> {
    let m = mask.unwrap_or(0);
    (1..=count).filter(|c| (m >> (c - 1)) & 1 != 0).collect()
}

#[optimize(size)]
fn is_hex(c: char) -> bool {
    c.is_ascii_hexdigit()
}

// ifs.parse_color: '#RRGGBB', 'RRGGBB', '#RGB' or 'RGB' -> (r, g, b), or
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

// ifs.format_color: '#RRGGBB', or None for an empty or invalid colour
#[optimize(size)]
pub fn format_color(text: &str) -> Option<String> {
    parse_color(text).map(|(r, g, b)| format!("#{r:02X}{g:02X}{b:02X}"))
}

// ifs.parse_material: the material name (upper case) or None; Err for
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

/// A slot's entry (ifs.empty_material: type, color, temp, then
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

// ifs.set_material_type: another type is another spool (its details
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

// ifs.parse_slot_text: VENDOR=, NAME=, FILAMENT_ID=: the text as sent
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

// ifs.parse_spool_id: SPOOL_ID=: whole number from 1, None for empty; Err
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

// ifs.parse_bed_temp: BED_TEMP=: 0..BED_TEMP_MAX, whole or a plain
// decimal (rounded half to even); None for empty or 0; Err otherwise
#[optimize(size)]
pub fn parse_bed_temp(v: &PyVal) -> Result<Option<i64>, ()> {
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
    if x > BED_TEMP_MAX as f64 {
        return Err(());
    }
    // int(round(t))
    let deg = x.round_ties_even() as i64;
    if x > 0. && deg == 0 {
        return Err(());
    }
    Ok(if deg == 0 { None } else { Some(deg) })
}

/// Python's float `a % b` (float_rem: fmod, the sign of b)
#[optimize(size)]
fn py_fmod(a: f64, b: f64) -> f64 {
    let m = a % b;
    if m != 0. {
        if (b < 0.) != (m < 0.) {
            return m + b;
        }
        m
    } else {
        0f64.copysign(b)
    }
}

/// Python `max(a, b, c)` / `min(a, b, c)` of floats (the first of equals)
#[optimize(size)]
fn max3(a: f64, b: f64, c: f64) -> f64 {
    kiln_motion::py::max2(kiln_motion::py::max2(a, b), c)
}
#[optimize(size)]
fn min3(a: f64, b: f64, c: f64) -> f64 {
    kiln_motion::py::min2(kiln_motion::py::min2(a, b), c)
}

// colorsys.rgb_to_hsv
#[optimize(size)]
pub fn rgb_to_hsv(r: f64, g: f64, b: f64) -> (f64, f64, f64) {
    let maxc = max3(r, g, b);
    let minc = min3(r, g, b);
    let rangec = maxc - minc;
    let v = maxc;
    if minc == maxc {
        return (0.0, 0.0, v);
    }
    let s = rangec / maxc;
    let rc = (maxc - r) / rangec;
    let gc = (maxc - g) / rangec;
    let bc = (maxc - b) / rangec;
    let h = if r == maxc {
        bc - gc
    } else if g == maxc {
        2.0 + rc - bc
    } else {
        4.0 + gc - rc
    };
    let h = py_fmod(h / 6.0, 1.0);
    (h, s, v)
}

// ifs.flush_volume's vol before the clamp (the Python's operations in
// order)
#[optimize(size)]
pub fn flush_volume_raw(old: (i64, i64, i64), new: (i64, i64, i64)) -> f64 {
    let hsv_xy = |rgb: [f64; 3]| {
        let (h, s, v) = rgb_to_hsv(rgb[0], rgb[1], rgb[2]);
        let a = h * 2. * std::f64::consts::PI;
        let (c, sn) = unsafe { (cos(black_box(a)), sin(black_box(a))) };
        (v, v * s * c, v * s * sn)
    };
    let lum = |rgb: [f64; 3]| rgb[0] * 0.3 + rgb[1] * 0.59 + rgb[2] * 0.11;
    let src = [old.0 as f64 / 255., old.1 as f64 / 255., old.2 as f64 / 255.];
    let dst = [new.0 as f64 / 255., new.1 as f64 / 255., new.2 as f64 / 255.];
    let (v1, x1, y1) = hsv_xy(src);
    let (v2, x2, y2) = hsv_xy(dst);
    let mut hs_dist = super::super::gcode_arcs::py_hypot(x1 - x2, y1 - y2);
    let (l1, l2) = (lum(src), lum(dst));
    let lumi_flush;
    if l2 >= l1 {
        lumi_flush = super::super::thermistor::py_pow(l2 - l1, 0.7) * 560.;
    } else {
        lumi_flush = (l1 - l2) * 80.;
        hs_dist = kiln_motion::py::min2(0.67 * v2 + 0.33 * v1, hs_dist);
    }
    let hs_flush = 230. * hs_dist;
    // Third side of a triangle with a 120 degree angle between the two terms
    (kiln_motion::py::pow2(hs_flush) + kiln_motion::py::pow2(lumi_flush) + hs_flush * lumi_flush).sqrt()
}

// ifs.flush_volume: purge volume for a colour change (60..800)
#[optimize(size)]
pub fn flush_volume(old: (i64, i64, i64), new: (i64, i64, i64)) -> i64 {
    let vol = flush_volume_raw(old, new);
    if vol < 60. { 60 } else { (vol as i64).min(800) }
}

// ifs.stock_color_quirk: the colour the stock app feeds the formula
#[optimize(size)]
pub fn stock_color_quirk(rgb: (i64, i64, i64)) -> (i64, i64, i64) {
    if rgb.0 == 0 {
        return (255, 255, 255);
    }
    (rgb.1, rgb.2, 255)
}

#[optimize(size)]
fn is_key_char(c: char) -> bool {
    c.is_ascii_alphabetic() || c == '_'
}

// ifs.parse_fields: 'key: value' pairs of a status reply into ints:
// re.findall(r"([A-Za-z_]+):\s*([0-9A-Fa-f]+)"), base 16 for *GCONF,
// a value that isn't a base 10 int is skipped; later keys replace
// earlier ones (dict order of the first)
#[optimize(size)]
pub fn parse_fields(reply: &str) -> Vec<(String, i128)> {
    let c: Vec<char> = reply.chars().collect();
    let mut out: Vec<(String, i128)> = Vec::new();
    let mut i = 0;
    while i < c.len() {
        // one match attempt at i (no other parse of the pattern exists:
        // the key class excludes ':', \s excludes the hex digits)
        let mut j = i;
        while j < c.len() && is_key_char(c[j]) {
            j += 1;
        }
        if j > i && j < c.len() && c[j] == ':' {
            let mut k = j + 1;
            while k < c.len() && kiln_py::text::is_re_space(c[k]) {
                k += 1;
            }
            let v0 = k;
            while k < c.len() && is_hex(c[k]) {
                k += 1;
            }
            if k > v0 {
                let key: String = c[i..j].iter().collect();
                let val: String = c[v0..k].iter().collect();
                let base = if key.ends_with("GCONF") { 16 } else { 10 };
                if let Ok(v) = i128::from_str_radix(&val, base) {
                    match out.iter_mut().find(|(k2, _)| *k2 == key) {
                        Some(e) => e.1 = v,
                        None => out.push((key, v)),
                    }
                }
                i = k;
                continue;
            }
        }
        i += 1;
    }
    out
}

// ifs.parse_counts: 'key: a b ...' (one number per channel):
// re.search(key + r":\s*" + r"\s+".join([r"(-?\d+)"] * count))
#[optimize(size)]
pub fn parse_counts(reply: &str, key: &str, count: Option<usize>) -> Option<Vec<i128>> {
    let count = count.unwrap_or(UNIT_CHANNELS as usize);
    let c: Vec<char> = reply.chars().collect();
    let k: Vec<char> = key.chars().collect();
    let num = |mut p: usize| -> Option<(i128, usize)> {
        let neg = p < c.len() && c[p] == '-';
        if neg {
            p += 1;
        }
        let s = p;
        let mut v: i128 = 0;
        while p < c.len() && kiln_py::text::is_re_digit(c[p]) {
            v = v.checked_mul(10)?.checked_add(kiln_py::text::re_digit_value(c[p])? as i128)?;
            p += 1;
        }
        if p == s {
            return None;
        }
        Some((if neg { -v } else { v }, p))
    };
    let spaces = |mut p: usize| {
        while p < c.len() && kiln_py::text::is_re_space(c[p]) {
            p += 1;
        }
        p
    };
    'start: for i in 0..c.len() {
        if c.len() - i < k.len() + 1 || c[i..i + k.len()] != k[..] || c[i + k.len()] != ':' {
            continue;
        }
        let mut p = spaces(i + k.len() + 1);
        let mut vals = Vec::new();
        for n in 0..count {
            if n > 0 {
                let q = spaces(p);
                if q == p {
                    continue 'start;
                }
                p = q;
            }
            match num(p) {
                Some((v, q)) => {
                    vals.push(v);
                    p = q;
                }
                None => continue 'start,
            }
        }
        return Some(vals);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    // Values from CPython 3.14 running klipper/extras/ifs.py
    // (flush_volume, stock_color_quirk, colorsys.rgb_to_hsv; vol's bits
    // from the function body without its clamp)
    const FLUSH: &[([i64; 3], [i64; 3], i64, i64)] = &[
        ([255, 0, 0], [0, 0, 255], 237, 661),
        ([0, 0, 0], [255, 255, 255], 559, 60),
        ([255, 255, 255], [0, 0, 0], 79, 60),
        ([18, 52, 86], [171, 205, 239], 391, 452),
        ([1, 1, 1], [1, 1, 2], 60, 60),
        ([200, 10, 10], [200, 10, 10], 60, 60),
        ([0, 255, 0], [255, 0, 255], 237, 242),
        ([128, 128, 128], [127, 129, 128], 60, 60),
        ([165, 77, 202], [24, 37, 48], 104, 143),
        ([187, 29, 109], [19, 44, 222], 194, 292),
        ([214, 35, 123], [46, 217, 30], 426, 230),
        ([63, 114, 31], [203, 25, 113], 156, 224),
        ([23, 68, 148], [214, 73, 60], 366, 97),
        ([157, 92, 52], [96, 190, 49], 252, 183),
        ([32, 30, 105], [254, 218, 160], 535, 383),
        ([238, 232, 185], [153, 127, 92], 60, 111),
        ([124, 41, 153], [253, 175, 229], 374, 337),
        ([147, 37, 60], [214, 84, 175], 238, 306),
        ([77, 250, 215], [20, 39, 160], 179, 212),
        ([174, 179, 254], [233, 35, 47], 231, 200),
        ([138, 242, 33], [31, 158, 228], 219, 434),
        ([145, 197, 177], [11, 236, 181], 159, 95),
        ([86, 59, 252], [30, 111, 147], 144, 130),
        ([66, 126, 203], [200, 254, 41], 504, 239),
        ([85, 229, 205], [142, 70, 220], 213, 169),
        ([142, 212, 183], [194, 118, 77], 164, 114),
        ([42, 90, 77], [118, 119, 6], 217, 104),
        ([248, 93, 134], [144, 2, 74], 60, 93),
        ([214, 189, 163], [64, 27, 233], 228, 196),
        ([200, 203, 204], [201, 53, 246], 188, 164),
        ([205, 31, 97], [34, 106, 225], 310, 354),
        ([83, 56, 174], [26, 52, 0], 89, 190),
        ([77, 51, 186], [13, 36, 106], 66, 78),
        ([192, 76, 129], [177, 186, 242], 317, 359),
        ([62, 59, 249], [238, 245, 247], 511, 312),
        ([159, 43, 73], [52, 175, 135], 347, 309),
        ([245, 82, 11], [105, 185, 75], 298, 276),
        ([13, 152, 46], [133, 187, 85], 258, 158),
        ([182, 114, 168], [114, 99, 122], 60, 60),
        ([205, 116, 102], [252, 182, 14], 268, 139),
        ([14, 143, 241], [132, 99, 176], 191, 71),
        ([228, 178, 186], [41, 112, 52], 123, 141),
        ([116, 240, 100], [172, 104, 247], 228, 344),
        ([0, 245, 176], [43, 61, 198], 208, 191),
        ([102, 244, 91], [222, 170, 44], 180, 81),
        ([202, 237, 205], [43, 81, 87], 74, 147),
        ([65, 14, 77], [238, 74, 242], 359, 409),
        ([179, 79, 67], [10, 7, 52], 102, 78),
    ];
    const HSV: &[([u8; 3], u64, u64, u64)] = &[
        ([255, 0, 0], 0x0000000000000000, 0x3ff0000000000000, 0x3ff0000000000000),
        ([0, 0, 0], 0x0000000000000000, 0x0000000000000000, 0x0000000000000000),
        ([255, 255, 255], 0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000),
        ([18, 52, 86], 0x3fe2aaaaaaaaaaab, 0x3fe94d653594d654, 0x3fd5959595959596),
        ([1, 1, 1], 0x0000000000000000, 0x0000000000000000, 0x3f70101010101010),
        ([200, 10, 10], 0x0000000000000000, 0x3fee666666666667, 0x3fe9191919191919),
        ([0, 255, 0], 0x3fd5555555555555, 0x3ff0000000000000, 0x3ff0000000000000),
        ([128, 128, 128], 0x0000000000000000, 0x0000000000000000, 0x3fe0101010101010),
        ([165, 77, 202], 0x3fe916872b020c49, 0x3fe3cd4e930288df, 0x3fe9595959595959),
        ([187, 29, 109], 0x3fed4cb125ce4fef, 0x3feb09953820db09, 0x3fe7777777777777),
        ([214, 35, 123], 0x3fed60c6510af6f1, 0x3feac42fd9b8396b, 0x3feadadadadadadb),
        ([63, 114, 31], 0x3fd1388bd2c35764, 0x3fe74c59d31674c5, 0x3fdc9c9c9c9c9c9d),
        ([23, 68, 148], 0x3fe369d0369d0369, 0x3feb06eb3e45306f, 0x3fe2929292929293),
        ([157, 92, 52], 0x3fb0410410410410, 0x3fe566b9e2a65188, 0x3fe3b3b3b3b3b3b4),
        ([32, 30, 105], 0x3fe579be02468acf, 0x3fe6db6db6db6db6, 0x3fda5a5a5a5a5a5a),
        ([238, 232, 185], 0x3fc2eb11b5efe63d, 0x3fcc81135c81135e, 0x3fedddddddddddde),
        ([124, 41, 153], 0x3fe9492492492493, 0x3fe76cc2176cc218, 0x3fe3333333333333),
        ([147, 37, 60], 0x3feee2856e2856e3, 0x3fe7f2116a3b35fc, 0x3fe2727272727272),
        ([77, 250, 215], 0x3fddd78d90862a6c, 0x3fe624dd2f1a9fbf, 0x3fef5f5f5f5f5f5f),
        ([174, 179, 254], 0x3fe5000000000000, 0x3fd42850a142850a, 0x3fefdfdfdfdfdfe0),
    ];
    const VOL: &[([i64; 3], [i64; 3], u64)] = &[
        ([255, 0, 0], [0, 0, 255], 0x406dbedc1859fc24),
        ([0, 0, 0], [255, 255, 255], 0x40817fffffffffff),
        ([255, 255, 255], [0, 0, 0], 0x4053ffffffffffff),
        ([18, 52, 86], [171, 205, 239], 0x40787a56c7cb3e5e),
        ([1, 1, 1], [1, 1, 2], 0x40082f1c782fb70a),
        ([200, 10, 10], [200, 10, 10], 0x0000000000000000),
        ([0, 255, 0], [255, 0, 255], 0x406db0e2160849dd),
        ([128, 128, 128], [127, 129, 128], 0x4017e87d715fced1),
        ([165, 77, 202], [24, 37, 48], 0x405a24ed7ac66e76),
        ([187, 29, 109], [19, 44, 222], 0x4068517c5fdd7774),
        ([214, 35, 123], [46, 217, 30], 0x407aa2c6ce2c369d),
        ([63, 114, 31], [203, 25, 113], 0x40639aef3291bfea),
        ([23, 68, 148], [214, 73, 60], 0x4076e67af9661ee8),
        ([157, 92, 52], [96, 190, 49], 0x406f92c4fa96e6d1),
        ([32, 30, 105], [254, 218, 160], 0x4080b97c6d28305e),
        ([238, 232, 185], [153, 127, 92], 0x404563487a3d75b8),
        ([124, 41, 153], [253, 175, 229], 0x4077685473de3fcf),
        ([147, 37, 60], [214, 84, 175], 0x406dd5cc008ecbe2),
        ([77, 250, 215], [20, 39, 160], 0x40666d235967ae7e),
        ([174, 179, 254], [233, 35, 47], 0x406cfa5d41599377),
        ([138, 242, 33], [31, 158, 228], 0x406b7bc88cdaf0cf),
        ([145, 197, 177], [11, 236, 181], 0x4063ec5c3695b692),
        ([86, 59, 252], [30, 111, 147], 0x40621f668d86fddf),
        ([66, 126, 203], [200, 254, 41], 0x407f8b0ab52dd33d),
        ([85, 229, 205], [142, 70, 220], 0x406abb7bf1fb3f88),
        ([142, 212, 183], [194, 118, 77], 0x40649c2199f2ea61),
        ([42, 90, 77], [118, 119, 6], 0x406b281a33e06f3b),
        ([248, 93, 134], [144, 2, 74], 0x404c04043f2f118d),
        ([214, 189, 163], [64, 27, 233], 0x406c870393b38253),
        ([200, 203, 204], [201, 53, 246], 0x4067952bf2cd21df),
        ([205, 31, 97], [34, 106, 225], 0x407362ce8742aaf8),
        ([83, 56, 174], [26, 52, 0], 0x4056788ee4f789aa),
        ([77, 51, 186], [13, 36, 106], 0x40508fb081d61bfc),
        ([192, 76, 129], [177, 186, 242], 0x4073de77e903358e),
        ([62, 59, 249], [238, 245, 247], 0x407ffcf1247dbe0b),
        ([159, 43, 73], [52, 175, 135], 0x4075b876831780c5),
        ([245, 82, 11], [105, 185, 75], 0x4072aaf1aea3daac),
        ([13, 152, 46], [133, 187, 85], 0x407028f074c82a3f),
        ([182, 114, 168], [114, 99, 122], 0x4049d3b99c936347),
        ([205, 116, 102], [252, 182, 14], 0x4070c0e0f7228f86),
        ([14, 143, 241], [132, 99, 176], 0x4067e98d5fc533d8),
        ([228, 178, 186], [41, 112, 52], 0x405ed28bd49f812b),
        ([116, 240, 100], [172, 104, 247], 0x406c8f4307bb3028),
        ([0, 245, 176], [43, 61, 198], 0x406a17e25c08afe6),
        ([102, 244, 91], [222, 170, 44], 0x40669fe20841d678),
        ([202, 237, 205], [43, 81, 87], 0x40529e5cabf8a02c),
        ([65, 14, 77], [238, 74, 242], 0x407679ceb216e2c2),
        ([179, 79, 67], [10, 7, 52], 0x4059b6e3046f8f69),
    ];

    #[optimize(size)]
    fn t3(a: [i64; 3]) -> (i64, i64, i64) {
        (a[0], a[1], a[2])
    }

    #[test]
    #[optimize(size)]
    fn flush_volume_red_blue_black_white() {
        // test_ifs.py "flush volume: red->blue 237, black->white 559"
        assert_eq!(flush_volume((255, 0, 0), (0, 0, 255)), 237);
        assert_eq!(flush_volume((0, 0, 0), (255, 255, 255)), 559);
        // "stock quirk: red->blue 2 rounds (661, as recorded)",
        // "stock quirk: black->white 1 round (60, as recorded)"
        assert_eq!(flush_volume(stock_color_quirk((255, 0, 0)), stock_color_quirk((0, 0, 255))), 661);
        assert_eq!(flush_volume(stock_color_quirk((0, 0, 0)), stock_color_quirk((255, 255, 255))), 60);
    }

    #[test]
    #[optimize(size)]
    fn flush_volume_against_cpython() {
        for (a, b, plain, quirk) in FLUSH {
            assert_eq!(flush_volume(t3(*a), t3(*b)), *plain, "{a:?} -> {b:?}");
            assert_eq!(flush_volume(stock_color_quirk(t3(*a)), stock_color_quirk(t3(*b))), *quirk, "quirk {a:?} -> {b:?}");
        }
        for (a, b, bits) in VOL {
            assert_eq!(flush_volume_raw(t3(*a), t3(*b)).to_bits(), *bits, "vol {a:?} -> {b:?}");
        }
    }

    #[test]
    #[optimize(size)]
    fn rgb_to_hsv_against_cpython() {
        for (rgb, h, s, v) in HSV {
            let (a, b, c) = rgb_to_hsv(rgb[0] as f64 / 255., rgb[1] as f64 / 255., rgb[2] as f64 / 255.);
            assert_eq!((a.to_bits(), b.to_bits(), c.to_bits()), (*h, *s, *v), "{rgb:?}");
        }
    }

    #[test]
    #[optimize(size)]
    fn activity_decode() {
        // test_ifs.py "activity decode: FX wire values and ours"
        let d = |s| decode_activity(Some(s), 4, 0);
        let n = |a: &str, c| (Some(a.to_string()), Some(c));
        assert_eq!(d(22), n("loading", 2));
        assert_eq!(d(10), n("loading", 1));
        assert_eq!(d(26), n("unloading", 2));
        assert_eq!(d(36), n("unloading", 3));
        assert_eq!(d(45), n("unclamping", 4));
        assert_eq!(d(18), n("clamped", 2));
        assert_eq!(d(127), n("driver_error", 0));
        assert_eq!(d(3), n("polling", 0));
        assert_eq!(d(5), n("ready", 0));
        assert_eq!(d(0x7e), n("homing", 0));
        assert_eq!(d(2), n("unknown(2)", 0));
        assert_eq!(d(51), n("unknown(51)", 0));
        assert_eq!(decode_activity(None, 4, 0), (None, None));
        // A splitter (PR #126): the state is the active unit's, put on the
        // unit of F13's chan; with 4 channels as before
        assert_eq!(decode_activity(Some(22), 8, 6), n("loading", 6));
        assert_eq!(decode_activity(Some(22), 8, 2), n("loading", 2));
        assert_eq!(decode_activity(Some(55), 8, 7), n("loading", 5));
        assert_eq!(decode_activity(Some(55), 8, 0), n("loading", 5));
        assert_eq!(decode_activity(Some(55), 4, 0), n("unknown(55)", 0));
        assert_eq!(decode_activity(Some(166), 16, 13), n("unclamping", 15));
        assert_eq!(decode_activity(Some(22), 16, 15), n("loading", 14));
        assert_eq!(decode_activity(Some(22), 4, 9), n("loading", 2));
        assert_eq!(decode_activity(Some(5), 16, 9), n("ready", 0));
    }

    // CPython on the PR's IFS._fmt_move, _set_channel_count and
    // _update_channel_count (values printed by the PR head's ifs.py)
    #[test]
    #[optimize(size)]
    fn splitter_counts() {
        let whole = |count: i64, board: Option<i64>| board.is_some() || count > UNIT_CHANNELS;
        for (count, board, v, want) in [
            (4, None, 12.5, "12.5"),
            (4, None, 0.4, "0.4"),
            (4, Some(8), 12.5, "12"),
            (8, None, 13.5, "14"),
            (8, None, 0.4, "1"),
            (8, None, 1000., "1000"),
            (4, Some(4), 600.4, "600"),
            (16, Some(16), 2.5, "2"),
            (5, None, 1e6, "1000000"),
            (8, None, 0.5, "1"),
            (8, None, 1.5, "2"),
        ] {
            assert_eq!(fmt_move(v, whole(count, board)), want, "{count} {board:?} {v}");
        }
        assert_eq!(remap_tool_map(&[1, 2, 3, 4, 5, 6, 7, 6], 4), vec![1, 2, 3, 4]);
        assert_eq!(remap_tool_map(&[2, 1, 4, 3], 8), vec![2, 1, 4, 3, 5, 6, 7, 8]);
        assert_eq!(remap_tool_map(&[8, 2, 3, 4, 5, 6, 7, 1], 4), vec![1, 2, 3, 4]);
        let rev: Vec<i64> = (1..=16).rev().collect();
        assert_eq!(remap_tool_map(&rev, 12), vec![1, 2, 3, 4, 12, 11, 10, 9, 8, 7, 6, 5]);
        assert_eq!(reported_count(Some(8)), Some(8));
        assert_eq!(reported_count(None), None);
        assert_eq!(reported_count(Some(17)), None);
        assert_eq!(reported_count(Some(0)), None);
        assert_eq!(reported_count(Some(16)), Some(16));
        assert_eq!(reported_count(Some(-3)), None);
    }

    #[test]
    #[optimize(size)]
    fn masks() {
        assert_eq!(mask_channels(Some(5), 4), vec![1, 3]);
        assert_eq!(mask_channels(Some(15), 4), vec![1, 2, 3, 4]);
        assert_eq!(mask_channels(Some(16), 4), Vec::<i64>::new());
        assert_eq!(mask_channels(None, 4), Vec::<i64>::new());
        assert_eq!(mask_channels(Some(16), 8), vec![5]);
        assert_eq!(mask_channels(Some(0xffff), 16), (1..=16).collect::<Vec<i64>>());
        assert_eq!(mask_channels(Some(0x1_8001), 16), vec![1, 16]);
        assert_eq!(mask_channels(Some(-1), 2), vec![1, 2]);
        assert_eq!(load_dist_var(12), "ifs_load_dist_12");
    }

    #[test]
    #[optimize(size)]
    fn colors() {
        // "colours in status, normalised", "IFS_SET_MATERIAL: #RGB expanded"
        assert_eq!(format_color("ff0000").as_deref(), Some("#FF0000"));
        assert_eq!(format_color(" #abc ").as_deref(), Some("#AABBCC"));
        assert_eq!(format_color("#12345").as_deref(), None);
        assert_eq!(format_color("#GG0000").as_deref(), None);
        assert_eq!(format_color("").as_deref(), None);
        assert_eq!(format_color("ff0000\n").as_deref(), Some("#FF0000"));
        assert_eq!(parse_color("０００"), None);
        assert_eq!(parse_color("0A0B0C"), Some((10, 11, 12)));
    }

    #[test]
    #[optimize(size)]
    fn materials() {
        assert_eq!(parse_material(" pla+ "), Ok(Some("PLA+".into())));
        assert_eq!(parse_material("?"), Ok(None));
        assert_eq!(parse_material(""), Ok(None));
        assert_eq!(parse_material("PETG-CF_1.5"), Ok(Some("PETG-CF_1.5".into())));
        assert_eq!(parse_material("12345678901234567"), Err(()));
        assert_eq!(parse_material("PLA Silk"), Err(()));
        assert_eq!(parse_material("PLÄ"), Err(()));
        let mut m = Material { mtype: Some("PLA".into()), vendor: Some("v".into()), spool_id: Some(3), ..Default::default() };
        set_material_type(&mut m, Some("PLA".into()));
        assert_eq!(m.vendor.as_deref(), Some("v"));
        set_material_type(&mut m, Some("PETG".into()));
        assert_eq!((m.vendor.as_deref(), m.spool_id), (None, None));
    }

    #[test]
    #[optimize(size)]
    fn slot_texts() {
        let s = |t: &str| PyVal::str(t);
        assert_eq!(parse_slot_text(&s("  Jayo PLA+ ")), Ok(Some("Jayo PLA+".into())));
        assert_eq!(parse_slot_text(&s("")), Ok(None));
        assert_eq!(parse_slot_text(&PyVal::None), Ok(None));
        assert_eq!(parse_slot_text(&s(&"x".repeat(64))), Ok(Some("x".repeat(64))));
        assert_eq!(parse_slot_text(&s(&"x".repeat(65))), Err(()));
        for bad in ["a\"b", "a'b", "a\\b", "a;b", "50%", "a\tb", "a\u{7f}"] {
            assert_eq!(parse_slot_text(&s(bad)), Err(()), "{bad:?}");
        }
        // str() of a number (a saved value is checked for str first)
        assert_eq!(parse_slot_text(&PyVal::Int(12)), Ok(Some("12".into())));
    }

    #[test]
    #[optimize(size)]
    fn spool_ids() {
        let s = |t: &str| PyVal::str(t);
        assert_eq!(parse_spool_id(&s("12")), Ok(Some(12)));
        assert_eq!(parse_spool_id(&PyVal::Int(7)), Ok(Some(7)));
        assert_eq!(parse_spool_id(&s(" 2147483647 ")), Ok(Some(2147483647)));
        assert_eq!(parse_spool_id(&s("2147483648")), Err(()));
        assert_eq!(parse_spool_id(&s("012")), Err(()));
        assert_eq!(parse_spool_id(&s("0")), Err(()));
        assert_eq!(parse_spool_id(&s("-1")), Err(()));
        assert_eq!(parse_spool_id(&s("12345678901")), Err(()));
        assert_eq!(parse_spool_id(&s("1.0")), Err(()));
        assert_eq!(parse_spool_id(&PyVal::Float(1.0)), Err(()));
        assert_eq!(parse_spool_id(&PyVal::Bool(true)), Err(()));
        assert_eq!(parse_spool_id(&s("")), Ok(None));
        assert_eq!(parse_spool_id(&PyVal::None), Ok(None));
    }

    #[test]
    #[optimize(size)]
    fn bed_temps() {
        let s = |t: &str| PyVal::str(t);
        assert_eq!(parse_bed_temp(&s("60")), Ok(Some(60)));
        assert_eq!(parse_bed_temp(&s("60.5")), Ok(Some(60)));
        assert_eq!(parse_bed_temp(&s("61.5")), Ok(Some(62)));
        assert_eq!(parse_bed_temp(&s("0")), Ok(None));
        assert_eq!(parse_bed_temp(&s("0.4")), Err(()));
        assert_eq!(parse_bed_temp(&s("0.5")), Err(()));
        assert_eq!(parse_bed_temp(&s("0.6")), Ok(Some(1)));
        assert_eq!(parse_bed_temp(&s("130")), Ok(Some(130)));
        assert_eq!(parse_bed_temp(&s("130.001")), Err(()));
        assert_eq!(parse_bed_temp(&s("1000")), Err(()));
        assert_eq!(parse_bed_temp(&s("60.1234")), Err(()));
        assert_eq!(parse_bed_temp(&s("-5")), Err(()));
        assert_eq!(parse_bed_temp(&s(".5")), Err(()));
        assert_eq!(parse_bed_temp(&PyVal::Float(60.0)), Ok(Some(60)));
        assert_eq!(parse_bed_temp(&PyVal::Int(70)), Ok(Some(70)));
        assert_eq!(parse_bed_temp(&PyVal::Bool(true)), Err(()));
        assert_eq!(parse_bed_temp(&s("")), Ok(None));
    }

    #[test]
    #[optimize(size)]
    fn fields_and_counts() {
        let f = parse_fields("F13 ok FFS_state: 5 silk_state: 15 chan: 2 ffs_channels_insert: 0 GCONF: 1c1 x: zz stall_state:0");
        let want: Vec<(String, i128)> = [("FFS_state", 5), ("silk_state", 15), ("chan", 2), ("ffs_channels_insert", 0), ("GCONF", 0x1c1), ("stall_state", 0)]
            .iter()
            .map(|(k, v)| (k.to_string(), *v))
            .collect();
        assert_eq!(f, want);
        // a hex value in base 10 is skipped; a later key replaces the value
        assert_eq!(parse_fields("a: 1f a: 7 b:\t\u{2003}3"), vec![("a".into(), 7), ("b".into(), 3)]);
        assert_eq!(parse_counts("F21 ok silk: 1 2 3 4 stall: -1 0  0 12", "silk", None), Some(vec![1, 2, 3, 4]));
        assert_eq!(parse_counts("F21 ok silk: 1 2 3 4 stall: -1 0  0 12", "stall", None), Some(vec![-1, 0, 0, 12]));
        assert_eq!(parse_counts("silk: 1 2 3", "silk", None), None);
        assert_eq!(parse_counts("silk: 1 2 3 x silk: 4 5 6 7", "silk", None), Some(vec![4, 5, 6, 7]));
        assert_eq!(parse_counts("silk:١ 2 3 4", "silk", None), Some(vec![1, 2, 3, 4]));
    }
}
