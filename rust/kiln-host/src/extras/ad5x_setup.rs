//! Kiln's klipper/extras/ad5x_setup.py (v1.0.1-next c783e3df; v1.1.0's
//! cabf2112 since stage 8 S0: a NaN or inf DELTA or saved offset refused): the setup
//! wizard's steps (SETUP_WIZARD_STEP STEP=selfcheck|pid|mesh|shaper|
//! filament|ifs|trash|zoffset|soak|summary|finish), the
//! ad5x_setup/control endpoint, printer.ad5x_setup, the patch guard on
//! ad5x_weight's samples, and its own SAVE_CONFIG (ad5x.cfg's values to
//! the tuning file, a probe z_offset to the saved Z offset; configfile's
//! own runs with what is left). Stage 7 package S; Kiln's bugs are kept
//! (D7). The config reads are kiln-config's shape (modules/kiln.rs).
//!
//! A step runs from a reactor callback (`_start`'s register_callback),
//! taking the G-code mutex for each command it sends (run_script), or
//! inside the command with WAIT=1 (run_script_from_command). The step
//! functions are AD5XSetup's `_step_*`; SetupAborted is `E::Aborted`.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::{Cmd, Entry};
use kiln_config::modules::kiln::Plain;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;
use kiln_motion::CommandError;
use kiln_serial::log;

use super::heaters::Control;
use crate::events;
use crate::gcode::{cerr, internal, is_internal, CResult, INTERNAL};
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyVal};
use crate::webhooks::request::{dict_get_str, py_float, WebRequest};
use crate::webhooks::WebErr;

// Order on the screen
pub const STEPS: [&str; 11] = ["selfcheck", "pid", "mesh", "shaper", "filament", "ifs", "trash", "zoffset", "soak", "summary", "finish"];

// PRINT_START's status lines -> printer.ad5x_setup action
const START_ACTIONS: [(&str, &str); 7] = [
    ("Homing", "homing"),
    ("Heating", "heating"),
    ("Purging", "purging"),
    ("Cleaning", "cleaning"),
    ("Checking Z", "probing"),
    ("Bed mesh", "probing"),
    ("Loading", "loading"),
];

// Z offset test patch temperatures per material (nozzle, bed)
const PATCH_TEMPS: [(&str, (f64, f64)); 8] = [
    ("PLA", (220., 60.)),
    ("PLA-CF", (220., 60.)),
    ("SILK", (230., 60.)),
    ("PETG", (240., 70.)),
    ("PETG-CF", (250., 70.)),
    ("ABS", (250., 90.)),
    ("ASA", (250., 90.)),
    ("TPU", (230., 50.)),
];

// Sections the calibrations write that ad5x.cfg also sets
const TUNING_SECTIONS: [&str; 3] = ["extruder", "heater_bed", "input_shaper"];

// print_stats states during which no step starts
const BUSY_STATES: [&str; 2] = ["printing", "paused"];

// Where successive test patches go (offsets from patch_center, mm)
const PATCH_SPOTS: [(f64, f64); 5] = [(0., 0.), (-40., 0.), (40., 0.), (0., -40.), (0., 40.)];

/// MATERIAL_RE = r"^[A-Za-z0-9+_.-]{1,16}$" (re.match: `$` also before
/// a final "\n")
#[optimize(size)]
fn material_re(s: &str) -> bool {
    let ok = |t: &str| {
        let n = t.chars().count();
        (1..=16).contains(&n) && t.chars().all(|c| c.is_ascii_alphanumeric() || "+_.-".contains(c))
    };
    kiln_py::text::re_match_to_end(s, ok)
}

/// What a step raises: SetupAborted, or a command error (an internal one
/// is any other Python exception)
pub enum E {
    Aborted,
    Cmd(CommandError),
}

impl From<CommandError> for E {
    #[optimize(size)]
    fn from(e: CommandError) -> E {
        E::Cmd(e)
    }
}

type SR<T> = Result<T, E>;

/// A refusal of `_dispatch`/`_start`: the command error with its reason
/// (`_refuse`; None: a plain command error, "failed" at the endpoint)
pub struct Refuse {
    pub reason: Option<&'static str>,
    pub err: CommandError,
}

impl From<CommandError> for Refuse {
    #[optimize(size)]
    fn from(err: CommandError) -> Refuse {
        Refuse { reason: None, err }
    }
}

#[optimize(size)]
fn refuse(reason: &'static str, msg: impl Into<String>) -> Refuse {
    Refuse { reason: Some(reason), err: cerr(msg) }
}

/// The live value behind progress (progress_fn)
#[derive(Clone)]
enum ProgressFn {
    /// _step_pid's lambda: _pid_progress(name, a, b)
    Pid(String, f64, f64),
    /// _step_ifs's progress()
    Ifs,
}

/// AD5XSetup (Host.pkg_s.setup)
pub struct Setup {
    // config
    pid_nozzle: f64,
    pid_bed: f64,
    pid_fan: f64,
    check_time: f64,
    check_watch: f64,
    check_nozzle_temp: f64,
    check_bed_temp: f64,
    nozzle_rise: f64,
    bed_rise: f64,
    fans: Vec<String>,
    filament_sensor: String,
    require_ifs: bool,
    mesh_bed: f64,
    mesh_nozzle: f64,
    heat_timeout: f64,
    patch_center: (f64, f64),
    /// where the nozzle parks after a patch (Y; Kiln aaa33ba0)
    patch_park_y: f64,
    patch_size: f64,
    patch_speed: f64,
    patch_start_z: f64,
    estimate_enabled: bool,
    max_adjust: f64,
    max_total_adjust: f64,
    user_timeout: f64,
    guard_force: f64,
    guard_samples: i64,
    tuning_file: String,
    wizard_flag: String,
    // status
    pub step: String,
    pub state: String,
    /// any Python value (a saved message read at ready is used as it is)
    message: PyVal,
    progress: f64,
    progress_fn: Option<ProgressFn>,
    results: Vec<(String, String)>,
    checks: Vec<Check5>,
    pending_save: bool,
    action: String,
    action_arg: i64,
    /// action_fn: _start_action while PRINT_START runs
    action_fn: bool,
    step_started: f64,
    pub prompt: Option<&'static str>,
    zoffset_plan: Option<Plan>,
    head_slot: i64,
    head_how: String,
    // runtime
    inline: bool,
    abort_requested: bool,
    /// (heater index, the control HeaterOff replaced); None: it was
    /// PID_CALIBRATE's (kept inside the HeaterOff, as its command still
    /// holds it in Python)
    stubbed: Vec<(usize, Option<Control>)>,
    /// getattr(self, 'held_off', None): absent until a PID test is left off
    held_off: Option<Vec<String>>,
    z_deltas: Vec<f64>,
    z_accept: bool,
    z_reprint: bool,
    z_start: f64,
    /// z_saved: a dict (the saved zoffset or {'z': 0.}), None once saved
    z_saved: Option<PyVal>,
    z_patched: bool,
    guard_on: bool,
    guard_started: bool,
    guard_count: i64,
    guard_peak: f64,
    guard_hit: Option<String>,
}

/// One self-check entry {'name', 'ok', 'detail', 'required'}
#[derive(Clone)]
struct Check5 {
    name: String,
    ok: bool,
    detail: String,
    required: bool,
}

/// zoffset_plan {'slot', 'material', 'nozzle', 'bed', 'guess', 'source'}
#[derive(Clone)]
struct Plan {
    slot: i64,
    material: String,
    nozzle: f64,
    bed: f64,
    guess: bool,
    source: &'static str,
}

impl Plan {
    #[optimize(size)]
    fn pyval(&self) -> PyVal {
        PyVal::dict(vec![
            ("slot", PyVal::Int(self.slot as i128)),
            ("material", PyVal::str(&self.material)),
            ("nozzle", PyVal::Float(self.nozzle)),
            ("bed", PyVal::Float(self.bed)),
            ("guess", PyVal::Bool(self.guess)),
            ("source", PyVal::str(self.source)),
        ])
    }
}

#[optimize(size)]
fn value<'a>(o: &'a Plain, key: &str) -> &'a kiln_config::PyVal {
    &o.values.iter().find(|(k, _)| k == key).expect("ad5x_setup: kiln-config's value").1
}

#[optimize(size)]
fn fv(v: &kiln_config::PyVal) -> f64 {
    match v {
        kiln_config::PyVal::Float(v) => *v,
        kiln_config::PyVal::Int(v) => *v as f64,
        v => panic!("ad5x_setup: {v:?} is not a float"),
    }
}

#[optimize(size)]
fn sv(v: &kiln_config::PyVal) -> String {
    match v {
        kiln_config::PyVal::Str(s) => s.clone(),
        v => panic!("ad5x_setup: {v:?} is not a str"),
    }
}

#[optimize(size)]
fn bv(v: &kiln_config::PyVal) -> bool {
    match v {
        kiln_config::PyVal::Bool(b) => *b,
        v => panic!("ad5x_setup: {v:?} is not a bool"),
    }
}

// ad5x_setup.load_config (AD5XSetup.__init__): the shape's reads and
// registrations; SAVE_CONFIG keeps configfile's handler as `save_config`
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    // self.save_config = self.gcode.register_command('SAVE_CONFIG', None)
    let prev = p.gcode.handlers(true).get("SAVE_CONFIG").cloned();
    let o = (p.registry.shape("ad5x_setup").load_config.unwrap())(p, config)?;
    let s = {
        let pl = o.downcast_ref::<Plain>().expect("ad5x_setup: kiln-config's Plain");
        let f = |k: &str| fv(value(pl, k));
        let center = match value(pl, "patch_center") {
            kiln_config::PyVal::Tuple(t) | kiln_config::PyVal::List(t) => (fv(&t[0]), fv(&t[1])),
            v => panic!("ad5x_setup: patch_center is {v:?}"),
        };
        // [f.strip() for f in check_fans.split(',') if f.strip()]
        let fans = sv(value(pl, "check_fans")).split(',').map(|f| py::strip(f).to_string()).filter(|f| !f.is_empty()).collect();
        Setup {
            pid_nozzle: f("pid_nozzle_temp"),
            pid_bed: f("pid_bed_temp"),
            pid_fan: f("pid_fan_speed"),
            check_time: f("check_time"),
            check_watch: f("check_watch"),
            check_nozzle_temp: f("check_nozzle_temp"),
            check_bed_temp: f("check_bed_temp"),
            nozzle_rise: f("check_nozzle_rise"),
            bed_rise: f("check_bed_rise"),
            fans,
            filament_sensor: sv(value(pl, "filament_sensor")),
            require_ifs: bv(value(pl, "require_ifs")),
            mesh_bed: f("mesh_bed_temp"),
            mesh_nozzle: f("mesh_nozzle_temp"),
            heat_timeout: f("heat_timeout"),
            patch_center: center,
            patch_park_y: f("patch_park_y"),
            patch_size: f("patch_size"),
            patch_speed: f("patch_speed"),
            patch_start_z: f("patch_start_z"),
            estimate_enabled: bv(value(pl, "zoffset_estimate")),
            max_adjust: f("max_adjust"),
            max_total_adjust: f("max_total_adjust"),
            user_timeout: f("user_timeout"),
            guard_force: f("patch_guard_force"),
            guard_samples: match value(pl, "patch_guard_samples") {
                kiln_config::PyVal::Int(v) => *v,
                v => panic!("ad5x_setup: patch_guard_samples is {v:?}"),
            },
            tuning_file: sv(value(pl, "tuning_file")),
            wizard_flag: sv(value(pl, "wizard_flag")),
            step: String::new(),
            state: "idle".into(),
            message: PyVal::str(""),
            progress: 0.,
            progress_fn: None,
            results: Vec::new(),
            checks: Vec::new(),
            pending_save: false,
            action: String::new(),
            action_arg: 0,
            action_fn: false,
            step_started: 0.,
            prompt: None,
            zoffset_plan: None,
            head_slot: 0,
            head_how: String::new(),
            inline: false,
            abort_requested: false,
            stubbed: Vec::new(),
            held_off: None,
            z_deltas: Vec::new(),
            z_accept: false,
            z_reprint: false,
            z_start: 0.,
            z_saved: None,
            z_patched: false,
            guard_on: false,
            guard_started: false,
            guard_count: 0,
            guard_peak: 0.,
            guard_hit: None,
        }
    };
    super::modules(p).borrow_mut().x.pkg_s.setup = Some(Box::new(s));
    load::ported(p, &["SETUP_WIZARD_STEP"])?;
    // register_command('SAVE_CONFIG', self.cmd_SAVE_CONFIG): the handler
    // wraps the one it took over (configfile's)
    if let Some(prev) = prev {
        p.gcode.set_handler("SAVE_CONFIG", Cmd::Wrapped("ad5x_setup", Box::new(prev)))?;
    }
    load::on(p, "klippy:ready", |h, _| {
        handle_ready(h);
        Ok(())
    });
    load::on(p, events::WEIGHT_SAMPLE, |h, args| {
        let (eventtime, raw, force) = events::weight_sample(args).expect("ad5x_weight:sample's arguments");
        guard_sample(h, eventtime, raw, force);
        Ok(())
    });
    Ok(o)
}

#[optimize(size)]
pub fn st(h: &mut Host) -> &mut Setup {
    h.pkg_s.setup.as_mut().expect("[ad5x_setup]")
}

// ---- small helpers ----

/// Python truthiness
#[optimize(size)]
fn truthy(v: &PyVal) -> bool {
    match v {
        PyVal::None => false,
        PyVal::Bool(b) => *b,
        PyVal::Int(i) => *i != 0,
        PyVal::BigInt(_) => true,
        PyVal::Float(f) => *f != 0.,
        PyVal::Str(s) => !s.is_empty(),
        PyVal::Bytes(b) => !b.is_empty(),
        PyVal::List(l) | PyVal::Tuple(l) | PyVal::Set(l) => !l.is_empty(),
        PyVal::Dict(d) => !d.is_empty(),
    }
}

#[optimize(size)]
fn g(x: f64) -> String {
    kiln_template::pyfmt::fmt_g(x, 6, false, false)
}

/// Python "%+.Nf"
#[optimize(size)]
fn fmt_plus(x: f64, prec: usize) -> String {
    let s = py::fmt_f(x, prec);
    if s.starts_with('-') { s } else { format!("+{s}") }
}

/// A Python exception's str() for "Internal error: %s": kiln-host's
/// internal errors are "Type: msg" (traceback's last line), str(e) is the
/// msg alone
#[optimize(size)]
fn exc_str(e: &CommandError) -> String {
    let t = e.0.trim_start_matches(INTERNAL);
    if let Some((ty, msg)) = t.split_once(": ")
        && !ty.is_empty()
        && (ty.ends_with("Error") || ty.ends_with("Exception"))
        && ty.chars().all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '.')
    {
        return msg.to_string();
    }
    t.to_string()
}

/// lookup_object(name).get_status(eventtime), None when there is none
#[optimize(size)]
fn status_of(h: &mut Host, name: &str) -> Option<PyVal> {
    let t = h.monotonic();
    match h.get_status(name, t) {
        Some(Ok(v)) => Some(v),
        _ => None,
    }
}

/// get_status(...).get(key)
#[optimize(size)]
fn key(v: &Option<PyVal>, k: &str) -> Option<PyVal> {
    match v {
        Some(PyVal::Dict(d)) => dict_get_str(d, k).cloned(),
        _ => None,
    }
}

/// int() of a param string: Python's int(str)
#[optimize(size)]
fn py_int_param(v: &str) -> Result<i128, CommandError> {
    kiln_py::parse_int(v).map_err(|_| internal(format!("ValueError: invalid literal for int() with base 10: {}", py::repr_str(v))))
}

/// float() of a param string
#[optimize(size)]
fn py_float_param(v: &str) -> Result<f64, CommandError> {
    kiln_py::parse_float(v).map_err(|_| internal(format!("ValueError: could not convert string to float: {}", py::repr_str(v))))
}

/// params.get(K, ...): None when absent
#[optimize(size)]
fn param<'a>(params: &'a [(String, String)], k: &str) -> Option<&'a str> {
    params.iter().find(|(n, _)| n == k).map(|(_, v)| v.as_str())
}

// AD5XSetup._set
#[optimize(size)]
fn set(h: &mut Host, message: Option<&str>, progress: Option<f64>) {
    let s = st(h);
    if let Some(m) = message {
        s.message = PyVal::str(m);
        log::info(&format!("ad5x_setup: {}: {m}", s.step));
    }
    if let Some(p) = progress {
        s.progress = p;
    }
}

#[optimize(size)]
fn set_msg(h: &mut Host, message: &str) {
    set(h, Some(message), None);
}

// AD5XSetup._act
#[optimize(size)]
fn act(h: &mut Host, action: &str, arg: i64) {
    let s = st(h);
    s.action = action.to_string();
    s.action_arg = arg;
}

// AD5XSetup._result (a new dict)
#[optimize(size)]
fn result(h: &mut Host, k: &str, text: &str) {
    let s = st(h);
    match s.results.iter_mut().find(|(n, _)| n == k) {
        Some(e) => e.1 = text.to_string(),
        None => s.results.push((k.to_string(), text.to_string())),
    }
}

#[optimize(size)]
fn results_pyval(r: &[(String, String)]) -> PyVal {
    PyVal::Dict(r.iter().map(|(k, v)| (PyVal::str(k), PyVal::str(v))).collect())
}


// AD5XSetup._variables / save_variables' allVariables
#[optimize(size)]
fn variable(h: &Host, name: &str) -> Option<PyVal> {
    h.savevars.as_ref().and_then(|s| s.all.iter().find(|(k, _)| k == name).map(|(_, v)| v.clone()))
}

// AD5XSetup._saved_zoffset
#[optimize(size)]
fn saved_zoffset(h: &Host) -> Option<f64> {
    match variable(h, "zoffset") {
        Some(PyVal::Dict(d)) => match dict_get_str(&d, "z") {
            // isinstance(z, (int, float)) (a bool is an int) and
            // math.isfinite(z) (Kiln cabf2112)
            Some(v @ (PyVal::Int(_) | PyVal::Bool(_) | PyVal::Float(_) | PyVal::BigInt(_))) => py_float(v).ok().filter(|z| z.is_finite()),
            _ => None,
        },
        _ => None,
    }
}

// AD5XSetup._zoffset
#[optimize(size)]
fn zoffset(h: &mut Host) -> f64 {
    let s = st(h);
    if s.step == "zoffset" && (s.state == "running" || s.state == "waiting_user") {
        return h.mh.gm.homing_position[2];
    }
    match saved_zoffset(h) {
        Some(z) if z != 0. => z,
        _ => 0.,
    }
}

// AD5XSetup._batch: Klipper's file output mode
#[optimize(size)]
fn batch(h: &Host) -> bool {
    h.printer.get_start_args().contains_key("debugoutput")
}

#[optimize(size)]
fn is_ifs(h: &Host) -> bool {
    h.pkg_i.ifs.is_some()
}

#[optimize(size)]
fn ifs(h: &mut Host) -> &mut super::ifs::state::Ifs {
    h.pkg_i.ifs.as_mut().expect("[ifs]")
}

// AD5XSetup._ifs_owner
#[optimize(size)]
fn ifs_owner(h: &Host) -> String {
    h.pkg_p.plugins.as_ref().map(|p| p.ifs_owner.clone()).unwrap_or_default()
}

// ---- status ----

// AD5XSetup.get_status
#[optimize(size)]
pub fn get_status(h: &mut Host, eventtime: f64) -> PyVal {
    let mut progress = st(h).progress;
    if let Some(f) = st(h).progress_fn.clone() {
        progress = match f {
            ProgressFn::Pid(name, a, b) => pid_progress(h, &name, a, b),
            ProgressFn::Ifs => {
                let (msg, p) = {
                    let i = ifs(h);
                    (i.tune_message.clone(), i.tune_progress)
                };
                if !msg.is_empty() {
                    st(h).message = PyVal::str(&format!("IFS: {msg}"));
                }
                match p {
                    Some(p) if p != 0. => p,
                    _ => 0.,
                }
            }
        };
    }
    let mut action = PyVal::str(&st(h).action);
    if st(h).action_fn {
        let a = start_action(h, eventtime);
        if !a.is_empty() {
            action = PyVal::str(a);
        }
    }
    let filament = filament_status(h);
    let z = zoffset(h);
    let s = st(h);
    PyVal::dict(vec![
        ("step", PyVal::str(&s.step)),
        ("state", PyVal::str(&s.state)),
        ("message", s.message.clone()),
        ("progress", PyVal::Float(kiln_py::round_ndigits(py::max2(0., py::min2(1., progress)), 3))),
        ("results", results_pyval(&s.results)),
        (
            "checks",
            PyVal::List(
                s.checks
                    .iter()
                    .map(|c| {
                        PyVal::dict(vec![
                            ("name", PyVal::str(&c.name)),
                            ("ok", PyVal::Bool(c.ok)),
                            ("detail", PyVal::str(&c.detail)),
                            ("required", PyVal::Bool(c.required)),
                        ])
                    })
                    .collect(),
            ),
        ),
        ("pending_save", PyVal::Bool(s.pending_save)),
        ("zoffset", PyVal::Float(kiln_py::round_ndigits(z, 4))),
        ("estimate", PyVal::Bool(s.estimate_enabled)),
        ("action", action),
        ("action_arg", PyVal::Int(s.action_arg as i128)),
        ("step_started", PyVal::Float(s.step_started)),
        ("prompt", s.prompt.map_or(PyVal::None, PyVal::str)),
        ("filament", filament.unwrap_or(PyVal::None)),
        ("zoffset_plan", s.zoffset_plan.as_ref().map_or(PyVal::None, Plan::pyval)),
        // the wizard's steps (Kiln aaa33ba0; the AD5X's are fixed)
        ("steps", PyVal::List(STEPS.iter().map(|n| PyVal::str(n)).collect())),
    ])
}

/// _filament_status's dict as values
struct Fil {
    present: Vec<i64>,
    head: i64,
    how: &'static str,
}

// AD5XSetup._filament_status (None without Kiln's IFS module)
#[optimize(size)]
fn filament_status(h: &mut Host) -> Option<PyVal> {
    let f = filament(h)?;
    // the module's channels: 4, or more behind a splitter
    let mats: Vec<(PyVal, PyVal)> = (1..=ifs(h).count as usize).map(|c| (PyVal::str(&c.to_string()), PyVal::opt_str(&ifs(h).materials[c - 1].mtype))).collect();
    let head = head_full(h);
    Some(PyVal::dict(vec![
        ("present", PyVal::List(f.present.iter().map(|&c| PyVal::Int(c as i128)).collect())),
        ("materials", PyVal::Dict(mats)),
        ("head", PyVal::Int(f.head as i128)),
        ("head_source", PyVal::str(f.how)),
        ("head_filament", head.map_or(PyVal::None, PyVal::Bool)),
    ]))
}

#[optimize(size)]
fn filament(h: &mut Host) -> Option<Fil> {
    if !is_ifs(h) {
        return None;
    }
    // ifs.last_status.get('silk_state') or 0
    let silk = ifs(h).last_status.iter().find(|(k, _)| k == "silk_state").map_or(0, |(_, v)| *v);
    let present = (1..=ifs(h).count).filter(|c| (silk >> (c - 1)) & 1 != 0).collect();
    let head = head_full(h);
    let (slot, how) = head_now(h, head);
    Some(Fil { present, head: slot, how })
}

// AD5XSetup._head_full: True / False, None without a reading
#[optimize(size)]
fn head_full(h: &mut Host) -> Option<bool> {
    if is_ifs(h) && ifs(h).cfg.head_sensor.is_some() {
        return super::ifs::prim::head_state(h).unwrap_or(None);
    }
    let name = format!("adc_filament_sensor {}", st(h).filament_sensor);
    let i = h.pkg_e.filament_sensors.iter().position(|s| s.full_name == name)?;
    h.pkg_e.filament_sensors[i].value?;
    let v = status_of(h, &name);
    key(&v, "filament_detected").map(|v| truthy(&v))
}

// AD5XSetup._head_now
#[optimize(size)]
fn head_now(h: &mut Host, head: Option<bool>) -> (i64, &'static str) {
    if is_ifs(h) && ifs(h).tube_blocked {
        return (0, "tube");
    }
    let chan = known_channel(h);
    let s = st(h);
    if chan != 0 {
        if s.head_slot == chan && s.head_how == "user" {
            return (chan, "user");
        }
        return (chan, "loaded");
    }
    if head == Some(true) {
        return (0, if s.head_how == "keep" { "kept" } else { "unknown" });
    }
    if s.head_slot != 0 && s.head_how == "found" {
        return (s.head_slot, "found");
    }
    (0, "empty")
}

// AD5XSetup._known_channel
#[optimize(size)]
fn known_channel(h: &mut Host) -> i64 {
    if !is_ifs(h) || ifs(h).channel_source == "adopted" {
        return 0;
    }
    ifs(h).channel
}

// AD5XSetup._start_action
#[optimize(size)]
fn start_action(h: &mut Host, _eventtime: f64) -> &'static str {
    let ds = status_of(h, "display_status");
    let msg = match key(&ds, "message") {
        Some(PyVal::Str(s)) => s,
        _ => String::new(),
    };
    for (prefix, action) in START_ACTIONS {
        if msg.starts_with(prefix) {
            return action;
        }
    }
    "preparing"
}

// ---- klippy:ready, _persist ----

// AD5XSetup._handle_ready
#[optimize(size)]
fn handle_ready(h: &mut Host) {
    let Some(PyVal::Dict(saved)) = variable(h, "ad5x_setup") else {
        return;
    };
    if let Some(PyVal::Dict(res)) = dict_get_str(&saved, "results") {
        // {str(k): str(v) for k, v in res.items()}
        let mut out: Vec<(String, String)> = Vec::new();
        for (k, v) in res {
            let (k, v) = (pyval::str_of(k), pyval::str_of(v));
            match out.iter_mut().find(|(n, _)| *n == k) {
                Some(e) => e.1 = v,
                None => out.push((k, v)),
            }
        }
        st(h).results = out;
    }
    if dict_get_str(&saved, "restarting").is_some_and(truthy) {
        let msg = match dict_get_str(&saved, "message") {
            Some(m) if truthy(m) => m.clone(),
            _ => PyVal::str("Saved"),
        };
        let s = st(h);
        s.step = "finish".into();
        s.state = "done".into();
        s.message = msg;
        s.progress = 1.;
        h.reactor.register_callback("_handle_ready_lambda", |h: &mut Host, _| persist(h, false), kiln_reactor::NOW);
    }
}

// AD5XSetup._persist
#[optimize(size)]
fn persist(h: &mut Host, restarting: bool) {
    if h.savevars.is_none() {
        return;
    }
    let s = st(h);
    let data = PyVal::dict(vec![("results", results_pyval(&s.results)), ("restarting", PyVal::Bool(restarting)), ("message", s.message.clone())]);
    // the value goes through SAVE_VARIABLE's quoting: no quotes in it
    let text = pyval::repr(&data).replace('"', "'");
    let script = format!("SAVE_VARIABLE VARIABLE=ad5x_setup VALUE=\"{text}\"");
    let r = if st(h).inline { h.run_script_from_command(&script) } else { h.run_script(&script) };
    if let Err(e) = r {
        if is_internal(&e) {
            exception_escapes(&e);
        }
        log::warning(&format!("ad5x_setup: can't save results: {}", e.0));
    }
}

/// A Python exception (not a command error) leaving a callback or a
/// handler that only catches command errors: klippy's run loop would end
#[optimize(size)]
fn exception_escapes(e: &CommandError) -> ! {
    let m = format!("kiln-host: an exception in ad5x_setup ({}) is not ported", exc_str(e));
    log::error(&m);
    eprintln!("{m}");
    std::process::exit(3);
}

// ---- the command and the endpoint ----

/// The package's commands
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_s.setup.as_ref()?;
    match name {
        "SETUP_WIZARD_STEP" => Some(cmd_setup_wizard_step(h, gcmd)),
        _ => None,
    }
}

// AD5XSetup.cmd_SETUP_WIZARD_STEP
#[optimize(size)]
fn cmd_setup_wizard_step(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let action = gcmd.get("ACTION", Some("start"))?.unwrap().to_lowercase();
    let step = gcmd.get("STEP", Some(""))?.unwrap().to_lowercase();
    let params: Vec<(String, String)> =
        gcmd.get_command_parameters().iter().filter(|(k, _)| !["STEP", "ACTION", "DELTA", "WAIT"].contains(&k.as_str())).map(|(k, v)| (k.clone(), v.clone())).collect();
    let delta = gcmd.get_float("DELTA", Some(None), Check::NONE)?;
    let wait = gcmd.get_int("WAIT", Some(Some(0)), Check::NONE)?.unwrap();
    if action == "start" && wait != 0 {
        // Runs here, inside this command
        return start(h, &step, params, true).map_err(|r| r.err);
    }
    let msg = dispatch(h, &step, &action, params, delta).map_err(|r| r.err)?;
    h.respond_info(&msg, true);
    Ok(())
}

/// The package's endpoints: ad5x_setup/control (AD5XSetup._handle_control)
#[optimize(size)]
pub fn endpoint(h: &mut Host, path: &str, req: &mut WebRequest) -> Option<Result<(), WebErr>> {
    if path != "ad5x_setup/control" || h.pkg_s.setup.is_none() {
        return None;
    }
    Some(handle_control(h, req))
}

// AD5XSetup._handle_control
#[optimize(size)]
fn handle_control(h: &mut Host, req: &mut WebRequest) -> Result<(), WebErr> {
    let r = (|| -> Result<String, Refuse> {
        let get = |k: &str, d: PyVal| req.get(k, Some(d), None).map_err(|e| match e {
            WebErr::Command(m) => Refuse::from(cerr(m)),
            WebErr::Internal(x) => Refuse::from(internal(x.text())),
        });
        let action = pyval::str_of(&get("action", PyVal::str("start"))?).to_lowercase();
        let step = pyval::str_of(&get("step", PyVal::str(""))?).to_lowercase();
        let delta = match get("delta", PyVal::None)? {
            PyVal::None => None,
            v => Some(py_float(&v).map_err(|_| refuse("bad_parameter", "SETUP_WIZARD_STEP: DELTA= must be a number"))?),
        };
        let mut params = Vec::new();
        for k in [
            "material", "extruder", "bed", "keep_bed", "tube", "channel", "heaters", "estimate", "force", "head", "part", "size", "material_1", "material_2", "material_3", "material_4",
        ] {
            let v = get(k, PyVal::None)?;
            if !matches!(v, PyVal::None) {
                params.push((k.to_uppercase(), pyval::str_of(&v)));
            }
        }
        dispatch(h, &step, &action, params, delta)
    })();
    let msg = match r {
        Ok(m) => m,
        Err(Refuse { err, .. }) if is_internal(&err) => {
            // Anything else would shut Klipper down (webhooks)
            log::error("ad5x_setup: control request");
            return Err(WebErr::Command(format!("[internal_error] ad5x_setup: {}", exc_str(&err))));
        }
        Err(Refuse { reason, err }) => {
            // The reason in front, for programs
            return Err(WebErr::Command(format!("[{}] {}", reason.unwrap_or("failed"), err.0)));
        }
    };
    let s = st(h);
    let v = PyVal::dict(vec![("state", PyVal::str(&s.state)), ("step", PyVal::str(&s.step)), ("message", PyVal::str(&msg))]);
    req.send(v)
}

// AD5XSetup._dispatch
#[optimize(size)]
fn dispatch(h: &mut Host, step: &str, action: &str, params: Vec<(String, String)>, delta: Option<f64>) -> Result<String, Refuse> {
    if action == "start" {
        start(h, step, params, false)?;
        return Ok(format!("AD5X setup: {step} started"));
    }
    if action == "abort" {
        return Ok(abort(h));
    }
    if action == "wizard" {
        if printing(h) {
            return Err(refuse("printing", "SETUP_WIZARD_STEP: no setup wizard during a print"));
        }
        return request_wizard(h).map_err(Refuse::from);
    }
    let s = st(h);
    if action == "accept" && s.prompt == Some("clear_bed") && (s.state == "failed" || s.state == "aborted") {
        // The reminder after a Z offset step that stopped with a patch on
        // the bed: the print is off
        s.prompt = None;
        return Ok("AD5X setup: bed cleared".into());
    }
    if action == "adjust" || action == "accept" {
        let steps: &[&str] = if action == "accept" { &["zoffset", "trash"] } else { &["zoffset"] };
        if s.state != "waiting_user" || !steps.contains(&s.step.as_str()) || (action == "adjust" && s.prompt.is_some()) {
            return Err(refuse(
                "not_waiting",
                format!(
                    "SETUP_WIZARD_STEP: ACTION={action} works only while the {} is waiting for you",
                    if action == "adjust" { "Z offset test patch" } else { "step" }
                ),
            ));
        }
        if action == "accept" {
            s.z_accept = true;
            return Ok(format!("AD5X setup: {} accepted", s.step));
        }
        let max_adjust = s.max_adjust;
        let delta = match delta {
            // not finite (Kiln cabf2112: NaN passed the range check) or
            // abs(delta) > max_adjust
            Some(d) if d.is_finite() && !(d.abs() > max_adjust) => d,
            _ => return Err(refuse("bad_parameter", format!("SETUP_WIZARD_STEP: DELTA= must be between -{} and {}", g(max_adjust), g(max_adjust)))),
        };
        // self._zoffset() + sum(self.z_deltas) + delta - self.z_start
        let z = zoffset(h);
        let s = st(h);
        let total = z + py::sum(&s.z_deltas) + delta - s.z_start;
        if !total.is_finite() || total.abs() > s.max_total_adjust + 1e-9 {
            return Err(refuse("bad_parameter", format!("SETUP_WIZARD_STEP: Z offset would move more than {} mm from where it started", g(s.max_total_adjust))));
        }
        s.z_deltas.push(delta);
        return Ok(format!("AD5X setup: Z offset {}", fmt_plus(delta, 3)));
    }
    Err(refuse("bad_parameter", format!("SETUP_WIZARD_STEP: unknown ACTION '{action}'")))
}

// AD5XSetup._printing
#[optimize(size)]
fn printing(h: &mut Host) -> bool {
    if h.pstats.is_none() {
        return false;
    }
    let ps = status_of(h, "print_stats");
    matches!(key(&ps, "state"), Some(PyVal::Str(s)) if BUSY_STATES.contains(&s.as_str()))
}

// AD5XSetup._start
#[optimize(size)]
fn start(h: &mut Host, step: &str, params: Vec<(String, String)>, inline: bool) -> Result<(), Refuse> {
    if !STEPS.contains(&step) {
        return Err(refuse("bad_parameter", format!("SETUP_WIZARD_STEP: STEP must be one of {}", STEPS.join(", "))));
    }
    if let Some(held) = st(h).held_off.as_ref().filter(|v| !v.is_empty()) {
        return Err(refuse(
            "restart_needed",
            format!("SETUP_WIZARD_STEP: {} was left off by an aborted PID test: RESTART Klipper first", held.join(", ")),
        ));
    }
    let s = st(h);
    if s.state == "running" || s.state == "waiting_user" {
        if step == "zoffset" && s.step == "zoffset" && s.state == "waiting_user" && s.prompt.is_none() {
            // another patch beside the last
            s.z_reprint = true;
            return Ok(());
        }
        if s.prompt == Some("clear_bed") {
            return Err(refuse("step_running", "SETUP_WIZARD_STEP: the Z offset is saved: remove the test print from the bed and accept first"));
        }
        return Err(refuse("step_running", format!("SETUP_WIZARD_STEP: step '{}' is still running (ACTION=abort first)", s.step)));
    }
    if printing(h) {
        return Err(refuse("printing", "SETUP_WIZARD_STEP: no setup step during a print"));
    }
    let started = kiln_py::round_ndigits(wall_time(), 1);
    let s = st(h);
    s.step = step.to_string();
    s.state = "running".into();
    s.abort_requested = false;
    s.guard_hit = None;
    s.progress = 0.;
    s.progress_fn = None;
    s.action_fn = false;
    act(h, "", 0);
    let s = st(h);
    s.prompt = None;
    s.step_started = started;
    set(h, Some("Starting"), Some(0.));
    if inline {
        run_step(h, step, &params, true);
        let s = st(h);
        if s.state == "failed" {
            return Err(Refuse::from(cerr(pyval::str_of(&s.message))));
        }
        return Ok(());
    }
    let step = step.to_string();
    h.reactor.register_callback("_start_lambda", move |h: &mut Host, _| run_step(h, &step, &params, false), kiln_reactor::NOW);
    Ok(())
}

/// time.time() (a replay: live_replay.py's fixed clock)
#[optimize(size)]
fn wall_time() -> f64 {
    match crate::live::replay::wall_time() {
        Some(t) => t,
        None => super::ad5x_soak::wall_now(),
    }
}

// AD5XSetup._run_step
#[optimize(size)]
fn run_step(h: &mut Host, step: &str, params: &[(String, String)], inline: bool) {
    st(h).inline = inline;
    let r: SR<()> = (|| {
        run_step_fn(h, step, params)?;
        let s = st(h);
        if s.state == "running" || s.state == "waiting_user" {
            s.state = "done".into();
            s.progress = 1.;
        }
        if step != "finish" {
            persist(h, false);
        }
        Ok(())
    })();
    match r {
        Ok(()) => {}
        Err(E::Aborted) => {
            st(h).state = "aborted".into();
            set_msg(h, "Aborted");
        }
        Err(E::Cmd(e)) if !is_internal(&e) => {
            let s = st(h);
            if s.abort_requested && s.guard_hit.is_none() {
                s.state = "aborted".into();
                set_msg(h, "Aborted");
            } else {
                s.state = "failed".into();
                let m = s.guard_hit.clone().unwrap_or(e.0);
                set_msg(h, &m);
            }
        }
        Err(E::Cmd(e)) => {
            // logging.exception: the message (the traceback is Python's)
            log::error(&format!("ad5x_setup: step {step}"));
            st(h).state = "failed".into();
            set_msg(h, &format!("Internal error: {}", exc_str(&e)));
        }
    }
    // finally
    let s = st(h);
    s.progress_fn = None;
    s.action_fn = false;
    act(h, "", 0);
    let s = st(h);
    let bad = s.state == "aborted" || s.state == "failed";
    if !bad && s.prompt == Some("head_unknown") {
        s.prompt = None;
    }
    if bad && step == "zoffset" && s.z_patched {
        // A patch (or part of one) is on the bed
        s.prompt = Some("clear_bed");
    }
    if bad {
        if let Err(e) = make_safe(h, step) {
            // an exception other than a command error in the cleanup
            restore_heaters(h);
            exception_escapes(&e);
        }
    }
    restore_heaters(h);
    let s = st(h);
    s.abort_requested = false;
    s.guard_hit = None;
    s.inline = false;
}

#[optimize(size)]
fn run_step_fn(h: &mut Host, step: &str, params: &[(String, String)]) -> SR<()> {
    match step {
        "selfcheck" => step_selfcheck(h),
        "pid" => step_pid(h, params),
        "mesh" => step_mesh(h, params),
        "shaper" => step_shaper(h),
        "filament" => step_filament(h, params),
        "ifs" => step_ifs(h, params),
        "trash" => step_trash(h),
        "zoffset" => step_zoffset(h, params),
        "soak" => step_soak(h, params),
        "summary" => step_summary(h),
        "finish" => step_finish(h),
        _ => unreachable!("STEPS"),
    }
}

// ---- abort ----

// AD5XSetup._abort
#[optimize(size)]
fn abort(h: &mut Host) -> String {
    let s = st(h);
    if s.state != "running" && s.state != "waiting_user" {
        h.pkg_h.turn_off_all_heaters();
        return "AD5X setup: nothing running (heaters off)".into();
    }
    s.abort_requested = true;
    set_msg(h, "Aborting: heaters off, stopping after the current move");
    // The soak's own abort flag ends its wait
    if let Some(soak) = h.pkg_r.soak.as_mut()
        && soak.running
    {
        soak.abort = true;
    }
    // Heaters off now, without the G-code lock, ending any heater wait
    for i in 0..h.pkg_h.heaters.len() {
        if !matches!(h.pkg_h.heaters[i].control, Control::Off(_)) {
            let old = match h.pkg_h.heaters[i].set_control(Control::Off(None)) {
                Control::AutoTune(c) => {
                    h.pkg_h.heaters[i].control = Control::Off(Some(c));
                    None
                }
                c => Some(c),
            };
            st(h).stubbed.push((i, old));
        }
    }
    if is_ifs(h) {
        // as IFS_STOP: ends a tuning feed
        ifs(h).stop_requested = true;
    }
    format!("AD5X setup: aborting {}", st(h).step)
}

// AD5XSetup._restore_heaters
#[optimize(size)]
fn restore_heaters(h: &mut Host) {
    let stubbed = std::mem::take(&mut st(h).stubbed);
    for (i, control) in stubbed {
        if !matches!(h.pkg_h.heaters[i].control, Control::Off(_)) {
            continue;
        }
        let Some(control) = control else {
            // PID_CALIBRATE's test control: its command never returned.
            // Leave the heater held off; a restart brings it back.
            let name = h.pkg_h.heaters[i].name.clone();
            log::warning(&format!("ad5x_setup: {name} left off after abort"));
            st(h).held_off.get_or_insert_with(Vec::new).push(name);
            continue;
        };
        h.pkg_h.heaters[i].set_control(control);
    }
}

// AD5XSetup._make_safe (Err: an exception that isn't a command error)
#[optimize(size)]
fn make_safe(h: &mut Host, step: &str) -> Result<(), CommandError> {
    let mut script: Vec<String> = vec!["TURN_OFF_HEATERS".into(), "M106 S0".into()];
    if step == "zoffset" {
        script.push("_PARK_END".into());
        script.push("M84 X Y E".into());
        if let Some(z) = st(h).z_saved.clone() {
            script.push(format!("SAVE_VARIABLE VARIABLE=zoffset VALUE=\"{}\"", pyval::repr(&z)));
        }
    }
    for line in script {
        if let Err(e) = gcode_raw(h, &line) {
            if is_internal(&e) {
                return Err(e);
            }
            log::warning(&format!("ad5x_setup: cleanup '{line}': {}", e.0));
        }
    }
    Ok(())
}

// ---- helpers of the steps ----

// AD5XSetup._gcode_raw
#[optimize(size)]
fn gcode_raw(h: &mut Host, script: &str) -> CResult {
    if st(h).inline { h.run_script_from_command(script) } else { h.run_script(script) }
}

// AD5XSetup._check
#[optimize(size)]
fn check(h: &mut Host) -> SR<()> {
    let s = st(h);
    if s.abort_requested {
        if let Some(m) = s.guard_hit.clone() {
            return Err(E::Cmd(cerr(m)));
        }
        return Err(E::Aborted);
    }
    if h.is_shutdown() {
        return Err(E::Cmd(cerr("Klipper shut down")));
    }
    Ok(())
}

// AD5XSetup._gcode
#[optimize(size)]
fn gcode(h: &mut Host, script: &str) -> SR<()> {
    check(h)?;
    gcode_raw(h, script)?;
    check(h)
}

// AD5XSetup._pause
#[optimize(size)]
fn pause(h: &mut Host, seconds: f64) -> SR<()> {
    let t = h.monotonic() + seconds;
    h.pause(t);
    check(h)
}

// AD5XSetup._heater: pheaters.lookup_heater(name), its config_error as a
// command error
#[optimize(size)]
fn heater(h: &mut Host, name: &str) -> SR<usize> {
    h.pkg_h.heater_index(name).ok_or_else(|| E::Cmd(cerr(format!("Unknown heater '{name}'"))))
}

// AD5XSetup._temp: heater.get_status(...)['temperature']
#[optimize(size)]
fn temp(h: &mut Host, i: usize) -> f64 {
    let name = h.pkg_h.heaters[i].name.clone();
    let v = status_of(h, &name);
    match key(&v, "temperature") {
        Some(PyVal::Float(t)) => t,
        Some(PyVal::Int(t)) => t as f64,
        v => panic!("ad5x_setup: {name}'s temperature is {v:?}"),
    }
}

// AD5XSetup._homed
#[optimize(size)]
fn homed(h: &mut Host) -> bool {
    let t = h.monotonic();
    let v = h.toolhead_status(t);
    match key(&Some(v), "homed_axes") {
        Some(PyVal::Str(axes)) => "xyz".chars().all(|a| axes.contains(a)),
        _ => false,
    }
}

// Z speed (mm/min) for raising the bed from the bottom switch after
// homing: PRINT_START's and _HOME_ZXY's 10 mm/s (ad5x_setup.py
// Z_UP_SPEED, Kiln v1.1.1)
const Z_UP_SPEED: f64 = 600.;

// AD5XSetup._home: G28 when not homed; z: else G28 Z
#[optimize(size)]
fn home(h: &mut Host, z: bool) -> SR<()> {
    if !homed(h) {
        act(h, "homing", 0);
        set_msg(h, "Homing");
        gcode(h, "G28")?;
    } else if z {
        act(h, "homing", 0);
        set_msg(h, "Homing Z");
        gcode(h, "G28 Z")?;
    }
    Ok(())
}

// AD5XSetup._to_centre: over the patch centre at Z10, the bed up first
#[optimize(size)]
fn to_centre(h: &mut Host) -> SR<()> {
    let (cx, cy) = st(h).patch_center;
    gcode(h, &format!("G90\nG1 Z10 F{}\nG1 X{} Y{} F6000", py::fmt_f(Z_UP_SPEED, 0), py::fmt_f(cx, 1), py::fmt_f(cy, 1)))
}

// AD5XSetup._settings: configfile's settings[section]
#[optimize(size)]
fn settings(h: &mut Host, section: &str) -> Vec<(PyVal, PyVal)> {
    let v = status_of(h, "configfile");
    match key(&v, "settings") {
        Some(PyVal::Dict(d)) => match dict_get_str(&d, section) {
            Some(PyVal::Dict(s)) => s.clone(),
            _ => Vec::new(),
        },
        _ => Vec::new(),
    }
}

/// float(settings.get(opt, d))
#[optimize(size)]
fn setting_f(h: &mut Host, section: &str, opt: &str, d: f64) -> Result<f64, CommandError> {
    match dict_get_str(&settings(h, section), opt) {
        Some(v) => py_float(v).map_err(|e| internal(e.text())),
        None => Ok(d),
    }
}

// AD5XSetup._autosave: options a calibration left for SAVE_CONFIG
#[optimize(size)]
fn autosave(h: &Host, section: &str) -> Vec<(String, String)> {
    let cf = h.printer.configfile();
    let cf = cf.borrow();
    let fc = &cf.autosave.fileconfig;
    if !fc.has_section(section) {
        return Vec::new();
    }
    let opts = fc.options(section).unwrap_or_default();
    opts.into_iter().map(|o| {
        let v = fc.get(section, &o).unwrap_or_default();
        (o, v)
    }).collect()
}

#[optimize(size)]
fn autosave_get<'a>(v: &'a [(String, String)], k: &str) -> Option<&'a str> {
    v.iter().find(|(n, _)| n == k).map(|(_, v)| v.as_str())
}

// AD5XSetup._heat_and_wait
#[optimize(size)]
fn heat_and_wait(h: &mut Host, targets: &[(&str, f64)], prog: (f64, f64)) -> SR<()> {
    let mut heaters = Vec::new();
    for (n, _) in targets {
        heaters.push(heater(h, n)?);
    }
    act(h, "heating", 0);
    for (name, temp) in targets {
        gcode(h, &format!("SET_HEATER_TEMPERATURE HEATER={name} TARGET={}", g(*temp)))?;
    }
    let start: Vec<f64> = heaters.iter().map(|&i| temp(h, i)).collect();
    let end = h.monotonic() + st(h).heat_timeout;
    while !batch(h) {
        let temps: Vec<f64> = heaters.iter().map(|&i| temp(h, i)).collect();
        let left: Vec<usize> = (0..targets.len()).filter(|&k| temps[k] < targets[k].1 - 1.).collect();
        if left.is_empty() {
            break;
        }
        // min(max(0., (temps[n] - start[n]) / max(1., targets[n] - start[n])) for n in left)
        let dones: Vec<f64> = left.iter().map(|&k| py::max2(0., (temps[k] - start[k]) / py::max2(1., targets[k].1 - start[k]))).collect();
        let done = py::min_of(&dones);
        let text = targets
            .iter()
            .enumerate()
            .map(|(k, (n, t))| format!("{} {}/{} C", if *n == "heater_bed" { "bed" } else { "nozzle" }, py::fmt_f(temps[k], 0), py::fmt_f(*t, 0)))
            .collect::<Vec<_>>()
            .join(", ");
        set(h, Some(&format!("Heating: {text}")), Some(prog.0 + (prog.1 - prog.0) * done));
        if h.monotonic() > end {
            let names: Vec<&str> = left.iter().map(|&k| targets[k].0).collect();
            return Err(E::Cmd(cerr(format!("Heating timed out ({})", names.join(", ")))));
        }
        pause(h, 1.)?;
    }
    Ok(())
}

// AD5XSetup._pid_progress
#[optimize(size)]
fn pid_progress(h: &mut Host, name: &str, a: f64, b: f64) -> f64 {
    let Some(i) = h.pkg_h.heater_index(name) else {
        return a;
    };
    let peaks = match &h.pkg_h.heaters[i].control {
        Control::AutoTune(c) => c.peaks_len(),
        _ => return a,
    };
    a + (b - a) * peaks.min(12) as f64 / 12.
}

// ---- the steps ----

// AD5XSetup._step_selfcheck
#[optimize(size)]
fn step_selfcheck(h: &mut Host) -> SR<()> {
    st(h).checks = Vec::new();
    let total = 7. + st(h).fans.len() as f64;
    let add = |h: &mut Host, name: &str, ok: bool, detail: &str, required: bool| {
        let s = st(h);
        s.checks.push(Check5 { name: name.into(), ok, detail: detail.into(), required });
        s.progress = s.checks.len() as f64 / total;
    };
    let try_gcode = |h: &mut Host, name: &str, script: &str, detail: &str, required: bool| -> SR<()> {
        match gcode(h, script) {
            Ok(()) => add(h, name, true, detail, required),
            Err(E::Cmd(e)) if !is_internal(&e) => {
                if st(h).abort_requested {
                    return Err(E::Aborted);
                }
                add(h, name, false, &e.0, required);
            }
            Err(e) => return Err(e),
        }
        Ok(())
    };
    // Boards
    let now = h.monotonic();
    for (name, _) in h.printer.lookup_objects(Some("mcu")) {
        let v = match h.get_status(&name, now) {
            Some(Ok(v)) => Some(v),
            _ => None,
        };
        let ver = match key(&v, "mcu_version") {
            Some(v) => pyval::str_of(&v),
            None => "connected".into(),
        };
        let short = py::split(&name).last().copied().unwrap_or("").to_string();
        add(h, &format!("MCU {short}"), true, &ver, true);
    }
    // IFS
    act(h, "checking", 0);
    set_msg(h, "Checking the IFS");
    let require_ifs = st(h).require_ifs;
    if !is_ifs(h) && !ifs_owner(h).is_empty() {
        let o = ifs_owner(h);
        add(h, "IFS", true, &format!("driven by plugin {o}"), true);
    } else if !is_ifs(h) {
        add(h, "IFS", false, "not configured", require_ifs);
    } else if !matches!(key(&status_of(h, "ifs"), "connected"), Some(v) if truthy(&v)) {
        let e = ifs(h).error.clone().filter(|e| !e.is_empty()).unwrap_or_else(|| "not connected".into());
        add(h, "IFS", false, &e, require_ifs);
    } else {
        let ver = ifs(h).version.clone().unwrap_or_else(|| "None".into());
        try_gcode(h, "IFS", "IFS_STATUS", &format!("answers, version {ver}"), require_ifs)?;
    }
    set_msg(h, "Checking the accelerometer");
    if batch(h) {
        // No sensor data in file output mode
        add(h, "Accelerometer", true, "not checked (file output mode)", true);
    } else {
        try_gcode(h, "Accelerometer", "ACCELEROMETER_QUERY", "answers", true)?;
    }
    if h.pkg_w1.weight.is_some() {
        set_msg(h, "Checking the bed strain gauges");
        try_gcode(h, "Bed strain gauges", "WEIGHT_TARE", "tared", true)?;
    }
    let sname = format!("adc_filament_sensor {}", st(h).filament_sensor);
    match h.pkg_e.filament_sensors.iter().position(|s| s.full_name == sname) {
        None => add(h, "Toolhead filament sensor", false, "not configured", true),
        Some(i) => match h.pkg_e.filament_sensors[i].value {
            None => add(h, "Toolhead filament sensor", false, "no reading", true),
            Some(value) => {
                let v = h.get_status(&sname, now).and_then(Result::ok);
                let present = key(&v, "filament_detected").is_some_and(|v| truthy(&v));
                add(h, "Toolhead filament sensor", true, &format!("{} ({})", if present { "filament" } else { "empty" }, py::fmt_f(value, 2)), true);
            }
        },
    }
    // Fans, one at a time, check_time each
    for fan in st(h).fans.clone() {
        let obj_name = if fan.contains(' ') { fan.clone() } else { format!("fan_generic {fan}") };
        let label = match fan.as_str() {
            "fanM106" => "Part fan".to_string(),
            "pcb_fan" => "Board fan".to_string(),
            f => f.to_string(),
        };
        if !h.printer.has_object(&obj_name) {
            add(h, &label, false, "not configured", true);
            continue;
        }
        act(h, "fan_test", 0);
        let ct = st(h).check_time;
        set_msg(h, &format!("{label} should spin now ({} s)", py::fmt_f(ct, 0)));
        let mut rpm = None;
        let mut r: SR<()> = (|| {
            gcode(h, &format!("SET_FAN_SPEED FAN={fan} SPEED=1"))?;
            pause(h, ct)?;
            rpm = key(&status_of(h, &obj_name), "rpm");
            Ok(())
        })();
        if let Err(e) = gcode_raw(h, &format!("SET_FAN_SPEED FAN={fan} SPEED=0")) {
            r = Err(E::Cmd(e));
        }
        r?;
        match rpm {
            None | Some(PyVal::None) => add(h, &label, true, &format!("ran {} s (no speed sensor)", py::fmt_f(ct, 0)), false),
            Some(v) => {
                let rpm = py_float(&v).map_err(|e| E::Cmd(internal(e.text())))?;
                add(h, &label, rpm > 0., &format!("{} rpm", py::fmt_f(rpm, 0)), true);
            }
        }
    }
    // Homing
    act(h, "homing", 0);
    set_msg(h, "Homing");
    try_gcode(h, "Homing", "G28", "X, Y and Z home", true)?;
    // Heaters, together
    let ext = heater(h, "extruder")?;
    let bed = heater(h, "heater_bed")?;
    let (t_ext, t_bed) = (temp(h, ext), temp(h, bed));
    let s = st(h);
    let tgt_ext = py::min2(py::max2(s.check_nozzle_temp, t_ext + 40.), 200.);
    let tgt_bed = py::min2(py::max2(s.check_bed_temp, t_bed + 15.), 90.);
    let (check_time, check_watch, nozzle_rise, bed_rise) = (s.check_time, s.check_watch, s.nozzle_rise, s.bed_rise);
    let (mut max_ext, mut max_bed) = (t_ext, t_bed);
    let start = h.monotonic();
    act(h, "heater_test", 0);
    let mut r: SR<()> = (|| {
        gcode(h, &format!("SET_HEATER_TEMPERATURE HEATER=extruder TARGET={}\nSET_HEATER_TEMPERATURE HEATER=heater_bed TARGET={}", g(tgt_ext), g(tgt_bed)))?;
        while h.monotonic() - start < check_time {
            max_ext = py::max2(max_ext, temp(h, ext));
            max_bed = py::max2(max_bed, temp(h, bed));
            let (a, b) = (temp(h, ext), temp(h, bed));
            set_msg(h, &format!("Heater test: nozzle {} C, bed {} C", py::fmt_f(a, 1), py::fmt_f(b, 1)));
            pause(h, 0.5)?;
        }
        Ok(())
    })();
    if let Err(e) = gcode_raw(h, "SET_HEATER_TEMPERATURE HEATER=extruder TARGET=0\nSET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=0") {
        r = Err(E::Cmd(e));
    }
    r?;
    let off = h.monotonic();
    while h.monotonic() - off < check_watch && (max_ext - t_ext < nozzle_rise || max_bed - t_bed < bed_rise) {
        max_ext = py::max2(max_ext, temp(h, ext));
        max_bed = py::max2(max_bed, temp(h, bed));
        let (a, b) = (temp(h, ext), temp(h, bed));
        set_msg(h, &format!("Heaters off; nozzle {} C, bed {} C", py::fmt_f(a, 1), py::fmt_f(b, 1)));
        pause(h, 0.5)?;
    }
    if batch(h) {
        add(h, "Nozzle heater", true, "not tested (Klipper test mode)", true);
        add(h, "Bed heater", true, "not tested (Klipper test mode)", true);
    } else {
        add(h, "Nozzle heater", max_ext - t_ext >= nozzle_rise, &format!("+{} C in {} s", py::fmt_f(max_ext - t_ext, 1), py::fmt_f(check_time, 0)), true);
        add(h, "Bed heater", max_bed - t_bed >= bed_rise, &format!("+{} C in {} s", py::fmt_f(max_bed - t_bed, 1), py::fmt_f(check_time, 0)), true);
    }
    selfcheck_end(h)
}

// AD5XSetup._selfcheck_end (Kiln PR #125: its own method, which the
// several-hotend heater test ends with too; that test needs [kiln_tools],
// not in an AD5X config)
#[optimize(size)]
fn selfcheck_end(h: &mut Host) -> SR<()> {
    let s = st(h);
    let failed: Vec<String> = s.checks.iter().filter(|c| !c.ok && c.required).map(|c| c.name.clone()).collect();
    let ok = s.checks.iter().filter(|c| c.ok).count();
    let n = s.checks.len();
    result(h, "selfcheck", &format!("{ok} of {n} checks OK"));
    if !failed.is_empty() {
        return Err(E::Cmd(cerr(format!("Self-check failed: {}", failed.join(", ")))));
    }
    set(h, Some("All checks passed"), Some(1.));
    Ok(())
}

// AD5XSetup._step_pid
#[optimize(size)]
fn step_pid(h: &mut Host, params: &[(String, String)]) -> SR<()> {
    // str(params.get('HEATERS', 'both') or 'both').lower()
    let which = match param(params, "HEATERS") {
        Some(v) if !v.is_empty() => v.to_lowercase(),
        _ => "both".into(),
    };
    let s = st(h);
    let heaters: Vec<(&str, &str, f64)> =
        [("extruder", "nozzle", s.pid_nozzle), ("heater_bed", "bed", s.pid_bed)].into_iter().filter(|h| which == "both" || h.1 == which || h.0 == which).collect();
    if heaters.is_empty() {
        return Err(E::Cmd(cerr("HEATERS is extruder, bed or both")));
    }
    home(h, false)?;
    to_centre(h)?;
    if batch(h) {
        result(h, "pid", "not tuned (Klipper test mode)");
        set(h, Some("PID: not tuned in Klipper test mode"), Some(1.));
        return Ok(());
    }
    let mut results = Vec::new();
    let n = heaters.len();
    for (i, (name, label, target)) in heaters.into_iter().enumerate() {
        let prog = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
        act(h, &format!("pid_{label}"), 0);
        set(h, Some(&format!("PID tuning the {label} at {} C (takes a few minutes)", py::fmt_f(target, 0))), Some(prog.0));
        let fan = if name == "extruder" { st(h).pid_fan } else { 0. };
        gcode(h, &format!("M106 S{}", (fan * 255.).round_ties_even() as i64))?;
        st(h).progress_fn = Some(ProgressFn::Pid(name.to_string(), prog.0, prog.1));
        let mut r = gcode(h, &format!("PID_CALIBRATE HEATER={name} TARGET={}", g(target)));
        st(h).progress_fn = None;
        if let Err(e) = gcode_raw(h, "M106 S0") {
            r = Err(E::Cmd(e));
        }
        r?;
        let vals = autosave(h, name);
        let (Some(kp), Some(ki), Some(kd)) = (autosave_get(&vals, "pid_kp"), autosave_get(&vals, "pid_ki"), autosave_get(&vals, "pid_kd")) else {
            if autosave_get(&vals, "pid_kp").is_none() {
                return Err(E::Cmd(cerr(format!("PID_CALIBRATE gave no result for {name}"))));
            }
            // vals['pid_ki'] / vals['pid_kd']: a KeyError
            let k = if autosave_get(&vals, "pid_ki").is_none() { "pid_ki" } else { "pid_kd" };
            return Err(E::Cmd(internal(format!("KeyError: '{k}'"))));
        };
        results.push(format!("{label} Kp={kp} Ki={ki} Kd={kd}"));
    }
    result(h, "pid", &results.join(", "));
    st(h).pending_save = true;
    set(h, Some("PID values ready to save"), Some(1.));
    Ok(())
}

// AD5XSetup._step_mesh
#[optimize(size)]
fn step_mesh(h: &mut Host, params: &[(String, String)]) -> SR<()> {
    // int(params.get('KEEP_BED', 0) or 0)
    let keep_bed = match param(params, "KEEP_BED") {
        Some(v) if !v.is_empty() => py_int_param(v)?,
        _ => 0,
    };
    // Z homed again when already homed: the first probe below runs on it
    home(h, true)?;
    to_centre(h)?;
    let mut r: SR<()> = (|| {
        let (bedt, nozt) = (st(h).mesh_bed, st(h).mesh_nozzle);
        heat_and_wait(h, &[("heater_bed", bedt), ("extruder", nozt)], (0., 0.3))?;
        act(h, "cleaning", 0);
        set(h, Some("Cleaning the nozzle on the bed edge"), Some(0.32));
        gcode(h, "G90\n_SET_GCODE_OFFSET Z=0\nG1 Z5 F800\nG1 X60 Y-3 F30000\nWEIGHT_TARE\nPROBE")?;
        scrub(h)?;
        act(h, "homing", 0);
        set(h, Some("Homing Z"), Some(0.34));
        gcode(h, &format!("G28 Z\nG90\nG1 Z5 F{}", py::fmt_f(Z_UP_SPEED, 0)))?;
        act(h, "probing", 0);
        set(h, Some("Probing the bed"), Some(0.35));
        gcode(h, "BED_MESH_CALIBRATE PROFILE=default")?;
        Ok(())
    })();
    if let Err(e) = r {
        r = match gcode_raw(h, "SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=0") {
            Err(e2) => Err(E::Cmd(e2)),
            Ok(()) => Err(e),
        };
    }
    if let Err(e) = gcode_raw(h, "SET_HEATER_TEMPERATURE HEATER=extruder TARGET=0") {
        r = Err(E::Cmd(e));
    }
    r?;
    if keep_bed == 0 {
        gcode(h, "SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=0")?;
    }
    let Some(mesh) = h.pkg_m2.mesh.as_ref() else {
        return Err(E::Cmd(internal("Unknown config object 'bed_mesh'")));
    };
    let bm = mesh.borrow().get_status();
    let matrix = match key(&Some(bm), "probed_matrix") {
        Some(PyVal::List(rows)) if !rows.is_empty() => rows,
        _ => Vec::new(),
    };
    let mut points = Vec::new();
    for row in &matrix {
        if let PyVal::List(r) = row {
            for z in r {
                points.push(py_float(z).map_err(|e| E::Cmd(internal(e.text())))?);
            }
        }
    }
    if !points.is_empty() {
        let cols = match &matrix[0] {
            PyVal::List(r) => r.len(),
            _ => 0,
        };
        result(h, "mesh", &format!("{cols}x{} points, range {} mm", matrix.len(), py::fmt_f(py::max_of(&points) - py::min_of(&points), 3)));
    } else {
        result(h, "mesh", "done");
    }
    st(h).pending_save = true;
    set(h, Some("Bed mesh ready to save"), Some(1.));
    Ok(())
}

// AD5XSetup._scrub: _CHECK_Z_SCRUB's moves along the front edge
#[optimize(size)]
fn scrub(h: &mut Host) -> SR<()> {
    if !h.printer.has_object("probe") {
        return Ok(());
    }
    let lp = match key(&Some(h.probe_status()), "last_probe_position") {
        Some(PyVal::None) | None => return Ok(()),
        Some(v) => v,
    };
    let lz = match &lp {
        PyVal::Tuple(t) | PyVal::List(t) => py_float(&t[2]).map_err(|e| E::Cmd(internal(e.text())))?,
        v => panic!("ad5x_setup: last_probe_position is {v:?}"),
    };
    let zo = setting_f(h, "probe", "z_offset", 0.)?;
    let z = lz + zo;
    let zo2 = setting_f(h, "probe", "z_offset", 0.)?;
    log::info(&format!("ad5x_setup: scrub: probe at {}, z_offset {}, height {}", py::fmt_f(lz, 3), py::fmt_f(zo2, 3), py::fmt_f(z, 3)));
    gcode(
        h,
        &format!("G90\nM106 S255\nG1 Z{} F1000\nG1 X130 F1200\nG1 X150 F1200\nG1 Z{} F1000\nM106 S0\nG1 Z5 F6000", py::fmt_f(z + 0.3, 3), py::fmt_f(z + 0.1, 3)),
    )
}

/// `import numpy` works: the image has it (kiln-host itself needs none);
/// KILN_HOST_NUMPY=0 is the oracle's venv without it (sandbox_extra.sh)
#[optimize(size)]
fn has_numpy() -> bool {
    std::env::var("KILN_HOST_NUMPY").map_or(true, |v| v != "0")
}

// AD5XSetup._step_shaper
#[optimize(size)]
fn step_shaper(h: &mut Host) -> SR<()> {
    if !has_numpy() {
        return Err(E::Cmd(cerr("Vibration calibration needs numpy, which this system image doesn't have")));
    }
    home(h, false)?;
    for (i, axis) in ["X", "Y"].into_iter().enumerate() {
        act(h, &format!("shaper_{}", axis.to_lowercase()), 0);
        set(h, Some(&format!("Measuring vibrations on {axis} (the printer buzzes)")), Some(0.05 + 0.45 * i as f64));
        gcode(h, &format!("SHAPER_CALIBRATE AXIS={axis}"))?;
    }
    let vals = autosave(h, "input_shaper");
    let mut res = Vec::new();
    for axis in ["x", "y"] {
        if let Some(t) = autosave_get(&vals, &format!("shaper_type_{axis}")) {
            // float(vals['shaper_freq_' + axis])
            let f = match autosave_get(&vals, &format!("shaper_freq_{axis}")) {
                Some(f) => py_float_param(f)?,
                None => return Err(E::Cmd(internal(format!("KeyError: 'shaper_freq_{axis}'")))),
            };
            res.push(format!("{} {t} {} Hz", axis.to_uppercase(), py::fmt_f(f, 1)));
        }
    }
    let text = if res.is_empty() { "done".to_string() } else { res.join(", ") };
    result(h, "shaper", &text);
    st(h).pending_save = true;
    set(h, Some("Input shaper ready to save"), Some(1.));
    Ok(())
}

// AD5XSetup._find_head: IFS_FIND_HEAD_SLOT finds the slot and unloads it
#[optimize(size)]
fn find_head(h: &mut Host) -> SR<i64> {
    act(h, "finding_slot", 0);
    set_msg(h, "Finding the slot in the toolhead: a short pull of each slot with filament");
    if let Err(e) = gcode(h, "IFS_FIND_HEAD_SLOT") {
        if let E::Cmd(c) = &e
            && !is_internal(c)
            && !st(h).abort_requested
        {
            let r = ifs(h).find_result.clone();
            if r == "pick" || r == "tube" {
                st(h).prompt = Some("pick_slot");
            } else if r == "none" || c.0.contains("by hand") {
                st(h).prompt = Some("head_unknown");
            }
        }
        return Err(e);
    }
    let slot = ifs(h).head_found;
    if slot == 0 {
        st(h).prompt = Some("head_unknown");
        return Err(E::Cmd(cerr("The toolhead holds filament from an unknown slot: pull it out by hand (cut the tip first), then Retry")));
    }
    let s = st(h);
    s.head_slot = slot;
    s.head_how = "found".into();
    Ok(slot)
}

// AD5XSetup._tube_check
#[optimize(size)]
fn tube_check(h: &mut Host) -> SR<()> {
    if ifs(h).tube_blocked {
        st(h).prompt = Some("pick_slot");
        return Err(E::Cmd(cerr(
            "Filament from an unknown slot sits in the tube above the toolhead sensor: choose its slot (Filament step), or pull it out by hand and choose 'empty'",
        )));
    }
    Ok(())
}

// AD5XSetup._present_slots: printer.ifs loaded_channels
#[optimize(size)]
fn present_slots(h: &mut Host) -> Vec<i64> {
    match key(&status_of(h, "ifs"), "loaded_channels") {
        Some(PyVal::List(l)) => l.iter().filter_map(|v| if let PyVal::Int(i) = v { Some(*i as i64) } else { None }).collect(),
        _ => Vec::new(),
    }
}

// AD5XSetup._step_filament
#[optimize(size)]
fn step_filament(h: &mut Host, params: &[(String, String)]) -> SR<()> {
    if !is_ifs(h) && !ifs_owner(h).is_empty() {
        let o = ifs_owner(h);
        result(h, "filament", &format!("skipped: plugin {o} drives the IFS"));
        set(h, Some("Filament step skipped"), Some(1.));
        return Ok(());
    }
    if !is_ifs(h) {
        return Err(E::Cmd(cerr("No IFS configured")));
    }
    let mut mats: Vec<(i64, String)> = Vec::new();
    for n in ifs(h).channels() {
        let Some(val) = param(params, &format!("MATERIAL_{n}")) else { continue };
        let val = py::strip(val);
        if !val.is_empty() && val != "?" && !material_re(val) {
            return Err(E::Cmd(cerr(format!("MATERIAL_{n}: '{val}' is not a material name"))));
        }
        mats.push((n, if val == "?" { String::new() } else { val.to_uppercase() }));
    }
    let head = match param(params, "HEAD") {
        Some(v) if !v.is_empty() => py::strip(v).to_uppercase(),
        _ => "AUTO".into(),
    };
    let count = ifs(h).count;
    let head_ok = ["AUTO", "KEEP", "0"].contains(&head.as_str()) || ifs(h).channels().any(|c| c.to_string() == head);
    if !head_ok {
        return Err(E::Cmd(cerr(format!("HEAD is 1-{count}, 0 (empty), KEEP or AUTO"))));
    }
    act(h, "setting_materials", 0);
    for (n, val) in &mats {
        set(h, Some(&format!("Slot {n}: {}", if val.is_empty() { "no material" } else { val })), Some(0.05));
        gcode(h, &format!("IFS_SET_MATERIAL SLOT={n} TYPE={val}"))?;
    }
    let filled = head_full(h);
    let blocked = ifs(h).tube_blocked;
    if head == "0" {
        if filled == Some(true) {
            return Err(E::Cmd(cerr("HEAD=0, but the toolhead sensor sees filament")));
        }
        if blocked || ifs(h).find_open {
            // Pulled out by hand
            gcode(h, "IFS_SET_CHANNEL CHANNEL=0")?;
        }
        let s = st(h);
        s.head_slot = 0;
        s.head_how = String::new();
    } else if head == "KEEP" {
        let s = st(h);
        s.head_slot = 0;
        s.head_how = "keep".into();
    } else if head != "AUTO" {
        let slot: i64 = head.parse().expect("a channel");
        if blocked {
            // The strand in the tube is this slot's: pull it back
            home(h, false)?;
            act(h, "unloading", slot);
            gcode(h, &format!("IFS_FIND_HEAD_SLOT SLOT={slot}"))?;
            let s = st(h);
            s.head_slot = slot;
            s.head_how = "found".into();
        } else {
            if filled == Some(false) {
                return Err(E::Cmd(cerr(format!("HEAD={slot}, but the toolhead sensor sees no filament"))));
            }
            let i = ifs(h);
            if i.channel != slot || i.find_open || i.channel_source == "adopted" {
                gcode(h, &format!("IFS_SET_CHANNEL CHANNEL={slot}"))?;
            }
            let s = st(h);
            s.head_slot = slot;
            s.head_how = "user".into();
        }
    } else if blocked {
        tube_check(h)?;
    } else if filled == Some(true) && known_channel(h) != 0 {
        let c = ifs(h).channel;
        let s = st(h);
        s.head_slot = c;
        s.head_how = "loaded".into();
    } else if filled == Some(true) && present_slots(h).is_empty() {
        // No slot has filament at the IFS
        let s = st(h);
        s.head_slot = 0;
        s.head_how = "keep".into();
    } else if filled == Some(true) {
        home(h, false)?;
        st(h).progress = 0.1;
        find_head(h)?;
    } else if !(st(h).head_slot != 0 && st(h).head_how == "found") {
        if filled == Some(false) && ifs(h).channel == 0 && ifs(h).find_open {
            // Pulled out by hand after a find that didn't end
            gcode(h, "IFS_SET_CHANNEL CHANNEL=0")?;
        }
        let s = st(h);
        s.head_slot = 0;
        s.head_how = String::new();
    }
    let f = filament(h);
    let (present, head_slot, how) = match &f {
        Some(f) => (f.present.clone(), f.head, f.how),
        None => (Vec::new(), 0, ""),
    };
    let names: Vec<Option<String>> = ifs(h).materials.iter().map(|m| m.mtype.clone()).collect();
    let slots = present
        .iter()
        .map(|&c| format!("{c} {}", names[(c - 1) as usize].clone().filter(|n| !n.is_empty()).unwrap_or_else(|| "?".into())))
        .collect::<Vec<_>>()
        .join(", ");
    let slots = if slots.is_empty() { "none".to_string() } else { slots };
    let mut where_ = match how {
        "loaded" => format!("slot {head_slot}"),
        "user" => format!("slot {head_slot} (set)"),
        "found" => format!("slot {head_slot} (found, unloaded)"),
        "" => "empty".into(),
        o => o.to_string(),
    };
    if how == "kept" {
        where_ = "filament kept as it is".into();
    }
    result(h, "filament", &format!("slots with filament: {slots}; toolhead: {where_}"));
    set(h, Some(&format!("Filament: toolhead {where_}")), Some(1.));
    Ok(())
}

// AD5XSetup._step_ifs
#[optimize(size)]
fn step_ifs(h: &mut Host, params: &[(String, String)]) -> SR<()> {
    if !is_ifs(h) && !ifs_owner(h).is_empty() {
        let o = ifs_owner(h);
        result(h, "ifs", &format!("skipped: plugin {o} drives the IFS"));
        set(h, Some("IFS step skipped"), Some(1.));
        return Ok(());
    }
    if !is_ifs(h) {
        return Err(E::Cmd(cerr("No IFS configured")));
    }
    let args: String = ["TUBE", "CHANNEL"].iter().filter_map(|k| param(params, k).filter(|v| !v.is_empty()).map(|v| format!(" {k}={v}"))).collect();
    home(h, false)?;
    tube_check(h)?;
    if head_full(h) == Some(true) && known_channel(h) == 0 {
        if st(h).head_how == "keep" || present_slots(h).is_empty() {
            return Err(E::Cmd(cerr(
                "The toolhead holds filament the IFS doesn't feed: the IFS tuning needs it out. Pull it out by hand, or skip this step",
            )));
        }
        find_head(h)?;
    }
    act(h, "tuning_ifs", 0);
    set(h, Some("Tuning the IFS (QuickSwap-like)"), Some(0.));
    st(h).progress_fn = Some(ProgressFn::Ifs);
    let r = gcode(h, &format!("IFS_TUNE{args}"));
    st(h).progress_fn = None;
    r?;
    let summary = super::ifs::tune::tune_summary(h);
    result(h, "ifs", &summary);
    set(h, Some("IFS tuned"), Some(1.));
    Ok(())
}

// AD5XSetup._step_zoffset
#[optimize(size)]
fn step_zoffset(h: &mut Host, params: &[(String, String)]) -> SR<()> {
    let zo = variable(h, "zoffset");
    let s = st(h);
    // No saved value: abort puts zero back
    s.z_saved = Some(match zo {
        Some(d @ PyVal::Dict(_)) => d,
        _ => PyVal::dict(vec![("z", PyVal::Float(0.))]),
    });
    s.z_deltas = Vec::new();
    s.z_accept = false;
    s.z_reprint = false;
    s.z_patched = false;
    s.zoffset_plan = None;
    let keep = param(params, "HEAD").is_some_and(|v| py::strip(v).to_uppercase() == "KEEP") || s.head_how == "keep";
    if is_ifs(h) {
        tube_check(h)?;
    }
    let full = head_full(h);
    let mut empty = full == Some(false);
    let mut chan = if !empty { known_channel(h) } else { 0 };
    if is_ifs(h) && full == Some(true) && chan == 0 && !keep && !present_slots(h).is_empty() {
        // Filament from a slot Kiln doesn't know: find and unload it
        plan(h, params, 0)?;
        home(h, false)?;
        let c = find_head(h)?;
        empty = true;
        chan = c;
    } else if empty {
        chan = patch_slot(h);
        if chan == 0 && !ifs_owner(h).is_empty() {
            let o = ifs_owner(h);
            return Err(E::Cmd(cerr(format!("No filament in the toolhead: load it with plugin {o} first"))));
        }
        if chan == 0 {
            return Err(E::Cmd(cerr("No filament in the toolhead: load a slot first")));
        }
    }
    let (nozzle, bed) = plan(h, params, chan)?;
    if empty {
        home(h, false)?;
        act(h, "loading", chan);
        set(h, Some(&format!("Loading slot {chan}")), Some(0.02));
        gcode(h, &format!("IFS_LOAD SLOT={chan}"))?;
    }
    // PRINT_START applies the saved offset: save the fresh start for it
    let mut start_z = st(h).patch_start_z;
    if let Some(e) = param(params, "ESTIMATE")
        && !e.is_empty()
        && !["", "0"].contains(&py::strip(e))
    {
        act(h, "estimating", 0);
        start_z = estimate_start(h, nozzle)?;
    }
    let z = PyVal::dict(vec![("z", PyVal::Float(kiln_py::round_ndigits(start_z, 4)))]);
    gcode(h, &format!("SAVE_VARIABLE VARIABLE=zoffset VALUE=\"{}\"", pyval::repr(&z)))?;
    set(h, Some(&format!("Preparing like a print: home, heat to {}/{} C, clean the nozzle, check Z", py::fmt_f(nozzle, 0), py::fmt_f(bed, 0))), Some(0.05));
    act(h, "preparing", 0);
    st(h).action_fn = true;
    let r = gcode(h, &format!("PRINT_START BED={} EXTRUDER={} LEVEL=0", g(bed), g(nozzle)));
    st(h).action_fn = false;
    r?;
    let z0 = zoffset(h);
    st(h).z_start = z0;
    let mut index = 0usize;
    loop {
        st(h).state = "waiting_user".into();
        act(h, "printing_patch", index as i64 + 1);
        set(
            h,
            Some(&format!(
                "Test patch {}: press Closer until the lines touch and flatten. Gaps or lifted edges: Closer. Squashed, torn lines: Away",
                index + 1
            )),
            Some(0.5),
        );
        st(h).z_patched = true;
        guard_start(h)?;
        let r: SR<()> = (|| {
            for line in patch_gcode(h, index)? {
                apply_z_deltas(h)?;
                gcode(h, &line)?;
            }
            if st(h).guard_on {
                // The last lines are still queued: watched until done
                gcode(h, "M400")?;
            }
            Ok(())
        })();
        guard_stop(h);
        r?;
        act(h, "waiting", 0);
        set(h, Some("Check the patch: adjust and print another, or accept"), Some(0.9));
        let end = h.monotonic() + st(h).user_timeout;
        while !(st(h).z_accept || st(h).z_reprint) {
            apply_z_deltas(h)?;
            if h.monotonic() > end {
                let ut = st(h).user_timeout;
                set_msg(h, &format!("No answer for {} min: keeping the offset", py::fmt_f(ut / 60., 0)));
                break;
            }
            pause(h, 0.1)?;
        }
        apply_z_deltas(h)?;
        if !st(h).z_reprint {
            break;
        }
        st(h).z_reprint = false;
        index += 1;
    }
    // Keep it: SET_GCODE_OFFSET (ad5x.cfg's wrapper) saves zoffset
    st(h).state = "running".into();
    act(h, "saving", 0);
    let z = zoffset(h);
    gcode(h, &format!("SET_GCODE_OFFSET Z={}", py::fmt_f(z, 4)))?;
    gcode(h, "PRINT_END")?;
    // Saved: an abort from here on keeps it
    st(h).z_saved = None;
    let saved = match saved_zoffset(h) {
        Some(v) => v,
        None => zoffset(h),
    };
    result(h, "zoffset", &format!("Z offset {} mm", py::fmt_f(saved, 3)));
    clear_bed(h)
}

// AD5XSetup._guard_start
#[optimize(size)]
fn guard_start(h: &mut Host) -> SR<()> {
    let s = st(h);
    s.guard_on = false;
    s.guard_started = false;
    s.guard_count = 0;
    s.guard_peak = 0.;
    if s.guard_force == 0. || h.pkg_w1.weight.is_none() {
        return Ok(());
    }
    let ws = status_of(h, "ad5x_weight");
    if !key(&ws, "connected").is_some_and(|v| truthy(&v)) {
        log::info("ad5x_setup: patch guard off: no bed weighing board");
        return Ok(());
    }
    // The prime line may still be printing
    gcode(h, "M400")?;
    if !key(&ws, "monitor").is_some_and(|v| truthy(&v)) {
        super::ad5x_weight::monitor_start(h, None);
        st(h).guard_started = true;
    }
    super::ad5x_weight::monitor_rebase(h);
    let s = st(h);
    s.guard_on = true;
    log::info(&format!("ad5x_setup: patch guard on, limit {} g, {} readings", py::fmt_f(s.guard_force, 0), s.guard_samples));
    Ok(())
}

// AD5XSetup._guard_stop
#[optimize(size)]
fn guard_stop(h: &mut Host) {
    let s = st(h);
    if s.guard_on {
        log::info(&format!("ad5x_setup: patch guard: largest push {} g (limit {} g)", py::fmt_f(s.guard_peak, 0), py::fmt_f(s.guard_force, 0)));
    }
    s.guard_on = false;
    if s.guard_started {
        s.guard_started = false;
        if h.pkg_w1.weight.is_some() {
            super::ad5x_weight::monitor_stop(h);
        }
    }
}

// AD5XSetup._guard_sample (ad5x_weight:sample)
#[optimize(size)]
fn guard_sample(h: &mut Host, _eventtime: f64, _raw: i64, force: f64) {
    let s = st(h);
    if !s.guard_on {
        return;
    }
    s.guard_peak = py::max2(s.guard_peak, force.abs());
    if force.abs() < s.guard_force {
        s.guard_count = 0;
        return;
    }
    s.guard_count += 1;
    if s.guard_count < s.guard_samples {
        return;
    }
    s.guard_on = false;
    let hit = "The nozzle pressed into the bed: stopped. Re-run the Bed mesh step, then the Z offset step".to_string();
    s.guard_hit = Some(hit.clone());
    let (gf, gs) = (s.guard_force, s.guard_samples);
    log::warning(&format!(
        "ad5x_setup: patch guard: push of {} g (limit {} g), {gs} readings: stopping the step",
        py::fmt_f(force, 0),
        py::fmt_f(gf, 0)
    ));
    h.respond_raw(&format!("!! Z offset test patch: the bed felt {} g (limit {} g). {hit}", py::fmt_f(force.abs(), 0), py::fmt_f(gf, 0)));
    // As ACTION=abort
    abort(h);
}

// AD5XSetup._clear_bed
#[optimize(size)]
fn clear_bed(h: &mut Host) -> SR<()> {
    let s = st(h);
    s.z_accept = false;
    s.prompt = Some("clear_bed");
    s.state = "waiting_user".into();
    act(h, "waiting", 0);
    set(h, Some("Remove the test print from the bed, then continue"), Some(0.95));
    let end = h.monotonic() + st(h).user_timeout;
    let r: SR<()> = (|| {
        while !st(h).z_accept {
            if h.monotonic() > end {
                let s = st(h);
                s.prompt = None;
                s.state = "running".into();
                let ut = s.user_timeout;
                set(h, Some(&format!("Saved. No answer for {} min: remove the test print from the bed before the next step", py::fmt_f(ut / 60., 0))), Some(1.));
                return Ok(());
            }
            pause(h, 0.1)?;
        }
        let s = st(h);
        s.prompt = None;
        s.state = "running".into();
        set(h, Some("Z offset saved"), Some(1.));
        Ok(())
    })();
    match r {
        Err(E::Aborted) => {
            set_msg(h, "Saved; remove the test print from the bed before the next step");
            let s = st(h);
            s.prompt = None;
            s.state = "running".into();
            Ok(())
        }
        r => r,
    }
}

// AD5XSetup._plan
#[optimize(size)]
fn plan(h: &mut Host, params: &[(String, String)], chan: i64) -> SR<(f64, f64)> {
    let mut source = "param";
    let mut mat: Option<String> = param(params, "MATERIAL").filter(|m| !m.is_empty()).map(str::to_string);
    if mat.is_none() && is_ifs(h) && chan != 0 {
        mat = ifs(h).materials[(chan - 1) as usize].mtype.clone();
        source = "slot";
    }
    let mat = match mat.filter(|m| !m.is_empty()) {
        Some(m) => m,
        None => {
            source = "guess";
            "PLA".into()
        }
    };
    let mat = mat.to_uppercase();
    let known = PATCH_TEMPS.iter().find(|(k, _)| *k == mat).map(|(_, v)| *v);
    let (mut nozzle, mut bed) = known.unwrap_or(PATCH_TEMPS[0].1);
    if known.is_none() {
        source = "guess";
    }
    if let Some(e) = param(params, "EXTRUDER").filter(|v| !v.is_empty()) {
        nozzle = py_float_param(e)?;
    }
    if let Some(b) = param(params, "BED").filter(|v| !v.is_empty()) {
        bed = py_float_param(b)?;
    }
    let p = Plan { slot: chan, material: mat, nozzle, bed, guess: source == "guess", source };
    log::info(&format!("ad5x_setup: zoffset plan {}", pyval::repr(&p.pyval())));
    st(h).zoffset_plan = Some(p);
    Ok((nozzle, bed))
}

// AD5XSetup._patch_slot
#[optimize(size)]
fn patch_slot(h: &mut Host) -> i64 {
    if !is_ifs(h) {
        return 0;
    }
    let v = status_of(h, "ifs");
    let loaded = present_slots(h);
    let t0 = match key(&v, "tool_map") {
        Some(PyVal::Dict(d)) => match dict_get_str(&d, "0") {
            Some(PyVal::Int(i)) => *i as i64,
            _ => 0,
        },
        _ => 0,
    };
    let tune_unloaded = ifs(h).tune_unloaded;
    for chan in [st(h).head_slot, tune_unloaded, t0] {
        if chan != 0 && loaded.contains(&chan) {
            return chan;
        }
    }
    loaded.first().copied().unwrap_or(0)
}

// AD5XSetup._apply_z_deltas
#[optimize(size)]
fn apply_z_deltas(h: &mut Host) -> SR<()> {
    while !st(h).z_deltas.is_empty() {
        let delta = st(h).z_deltas.remove(0);
        gcode(h, &format!("SET_GCODE_OFFSET Z_ADJUST={} MOVE=1", py::fmt_f(delta, 4)))?;
        let z = zoffset(h);
        set_msg(h, &format!("Z offset {} mm", py::fmt_f(z, 3)));
    }
    Ok(())
}

// AD5XSetup._patch_gcode: one layer, lines along X, a prime line in front
#[optimize(size)]
fn patch_gcode(h: &mut Host, index: usize) -> SR<Vec<String>> {
    let nozzle = setting_f(h, "extruder", "nozzle_diameter", 0.4)?;
    let fil = setting_f(h, "extruder", "filament_diameter", 1.75)?;
    let hh = kiln_py::round_ndigits(py::min2(0.3, py::max2(0.2, nozzle * 0.5)), 2);
    let w = kiln_py::round_ndigits(nozzle * 1.125, 3);
    // Extruded line cross-section (rectangle with round ends)
    let pi = std::f64::consts::PI;
    let e_mm = ((w - hh) * hh + pi * py::pow2(hh / 2.)) / (pi * py::pow2(fil / 2.));
    let (dx, dy) = PATCH_SPOTS[index % PATCH_SPOTS.len()];
    let s = st(h);
    let (cx, cy) = (s.patch_center.0 + dx, s.patch_center.1 + dy);
    let (size, f) = (s.patch_size, s.patch_speed);
    let (x0, x1, y0) = (cx - size / 2., cx + size / 2., cy - size / 2.);
    let f2 = |v: f64| py::fmt_f(v, 2);
    let mut lines: Vec<String> = vec![
        "G90".into(),
        "M83".into(),
        "G1 Z5 F1200".into(),
        format!("G1 X{} Y{} F12000", f2(x0), f2(y0 - 5.)),
        format!("G1 Z{} F600", f2(hh)),
        "G1 E3 F300".into(),
        format!("G1 X{} E{} F{}", f2(x1), py::fmt_f(size * e_mm * 1.5, 4), py::fmt_f(f / 2., 0)),
        format!("G1 Y{} F{}", f2(y0), py::fmt_f(f, 0)),
    ];
    // range(int(size / w) + 1)
    let n = (size / w).trunc() as i64 + 1;
    for i in 0..n {
        if i != 0 {
            lines.push(format!("G1 Y{} E{} F{}", py::fmt_f(y0 + i as f64 * w, 3), py::fmt_f(w * e_mm, 5), py::fmt_f(f, 0)));
        }
        lines.push(format!("G1 X{} E{} F{}", f2(if i % 2 == 0 { x0 } else { x1 }), py::fmt_f(size * e_mm, 5), py::fmt_f(f, 0)));
    }
    lines.push("G1 E-1 F1800".into());
    lines.push(format!("G1 Z{} F600", f2(hh + 10.)));
    lines.push(format!("G1 X{} Y{} F12000", f2(s.patch_center.0), f2(s.patch_park_y)));
    Ok(lines)
}

// AD5XSetup._estimate_start
#[optimize(size)]
fn estimate_start(h: &mut Host, nozzle: f64) -> SR<f64> {
    if !st(h).estimate_enabled {
        return Err(E::Cmd(cerr("The Z offset estimate is off (zoffset_estimate: 1 in local.cfg, [ad5x_setup], once checked on this printer)")));
    }
    if h.pkg_w2.zest.is_none() {
        return Err(E::Cmd(cerr("The Z offset estimate isn't in this image")));
    }
    // Z_OFFSET_ESTIMATE refuses an unhomed printer
    home(h, false)?;
    set(h, Some("Heating the nozzle for the estimate"), Some(0.02));
    heat_and_wait(h, &[("extruder", nozzle)], (0., 0.05))?;
    set(h, Some("Estimating the Z offset from the bed load cells"), Some(0.06));
    gcode(h, "Z_OFFSET_ESTIMATE")?;
    let t = h.monotonic();
    let v = super::ad5x_zestimate::get_status(h, t);
    let val = match key(&v, "estimate") {
        None | Some(PyVal::None) => return Err(E::Cmd(cerr("The estimate gave no result: use the test patch"))),
        Some(v) => py_float(&v).map_err(|e| E::Cmd(internal(e.text())))?,
    };
    result(h, "estimate", &format!("{} mm", py::fmt_f(val, 3)));
    gcode(h, "G1 Z10 F3000")?;
    gcode_raw(h, "SET_HEATER_TEMPERATURE HEATER=extruder TARGET=0")?;
    Ok(val)
}

// AD5XSetup._step_trash
#[optimize(size)]
fn step_trash(h: &mut Host) -> SR<()> {
    home(h, false)?;
    st(h).z_accept = false;
    act(h, "moving", 0);
    gcode(h, "_TRASH_CHECK")?;
    act(h, "waiting", 0);
    st(h).state = "waiting_user".into();
    set(h, Some("Is the nozzle over the purge box? If not, TRASH_OFFSET X= Y=; then accept"), Some(0.9));
    let end = h.monotonic() + st(h).user_timeout;
    while !st(h).z_accept {
        if h.monotonic() > end {
            set_msg(h, "No answer: keeping the purge box where it is");
            break;
        }
        pause(h, 0.1)?;
    }
    st(h).state = "running".into();
    gcode(h, "G1 Z10 F3000")?;
    let (x, y) = purge_box_pos(h)?;
    result(h, "trash", &format!("box at X{} Y{}", py::fmt_f(x, 1), py::fmt_f(y, 1)));
    set(h, Some("Purge box checked"), Some(1.));
    Ok(())
}

// AD5XSetup._purge_box_pos
#[optimize(size)]
fn purge_box_pos(h: &mut Host) -> SR<(f64, f64)> {
    let name = "gcode_macro _PURGE_BOX_POS";
    if !h.printer.has_object(name) {
        return Ok((52.5, 229.));
    }
    let v = status_of(h, name);
    let f = |k: &str, d: f64| -> SR<f64> {
        match key(&v, k) {
            Some(x) => py_float(&x).map_err(|e| E::Cmd(internal(e.text()))),
            None => Ok(d),
        }
    };
    Ok((f("x", 52.5)?, f("y", 229.)?))
}

// AD5XSetup._step_soak
#[optimize(size)]
fn step_soak(h: &mut Host, params: &[(String, String)]) -> SR<()> {
    let bed = heater(h, "heater_bed")?;
    // self._temp(bed) > 40. and not int(params.get('FORCE', 0) or 0):
    // FORCE is read only for a warm bed
    let warm = temp(h, bed) > 40.;
    let force = |_: ()| -> SR<i128> {
        match param(params, "FORCE") {
            Some(v) if !v.is_empty() => Ok(py_int_param(v)?),
            _ => Ok(0),
        }
    };
    if warm && force(())? == 0 {
        gcode_raw(h, "SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=0")?;
        let end = h.monotonic() + st(h).heat_timeout;
        act(h, "cooling", 0);
        while temp(h, bed) > 40. {
            let t = temp(h, bed);
            set(h, Some(&format!("Waiting for the bed to cool below 40 C (now {} C)", py::fmt_f(t, 0))), Some(0.));
            if h.monotonic() > end {
                return Err(E::Cmd(cerr("The bed did not cool below 40 C in time")));
            }
            pause(h, 1.)?;
        }
    }
    act(h, "soak", 0);
    set(h, Some("Bed soak calibration at 60 C (about 15 minutes)"), Some(0.05));
    gcode(h, "BED_SOAK_CALIBRATE BED=60")?;
    gcode_raw(h, "SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET=0")?;
    result(h, "soak", "calibrated at 60 C");
    set(h, Some("Bed soak calibrated"), Some(1.));
    Ok(())
}

// AD5XSetup._step_summary
#[optimize(size)]
fn step_summary(h: &mut Host) -> SR<()> {
    let done = st(h).results.iter().filter(|(k, _)| k != "summary").count();
    result(h, "summary", &format!("{done} step(s) done"));
    set(h, Some("Review the results, then Save"), Some(1.));
    Ok(())
}

/// The moved sections {section: options} in TUNING_SECTIONS order
#[optimize(size)]
fn moved_sections(h: &Host) -> Vec<(String, Vec<(String, String)>)> {
    TUNING_SECTIONS.iter().map(|s| (s.to_string(), autosave(h, s))).filter(|(_, v)| !v.is_empty()).collect()
}

#[optimize(size)]
fn autosave_has_sections(h: &Host) -> bool {
    !h.printer.configfile().borrow().autosave.fileconfig.sections().is_empty()
}

#[optimize(size)]
fn remove_section(h: &mut Host, section: &str) {
    h.printer.configfile().borrow_mut().remove_section(section);
}

// AD5XSetup._step_finish
#[optimize(size)]
fn step_finish(h: &mut Host) -> SR<()> {
    act(h, "saving", 0);
    save_ready(h);
    let moved = moved_sections(h);
    let warn = if !moved.is_empty() {
        let base = basename(&st(h).tuning_file);
        set(h, Some(&format!("Writing {base}")), Some(0.3));
        write_tuning(h, &moved)?;
        for (section, _) in &moved {
            remove_section(h, section);
        }
        overridden(h, &moved)
    } else {
        Vec::new()
    };
    let to_save = autosave_has_sections(h);
    if moved.is_empty() && !to_save {
        st(h).pending_save = false;
        result(h, "finish", "nothing to save");
        set(h, Some("Nothing to save"), Some(1.));
        return Ok(());
    }
    let mut note = "Saved; Klipper restarts".to_string();
    if !warn.is_empty() {
        note += &format!(". Not in effect, overridden by: {}", warn.join("; "));
    }
    result(h, "finish", &note);
    let s = st(h);
    s.pending_save = false;
    s.state = "done".into();
    set(h, Some(&note), Some(1.));
    persist(h, true);
    gcode(h, if to_save { "SAVE_CONFIG" } else { "RESTART" })
}

/// The package's command wrappers: ad5x_setup's SAVE_CONFIG over
/// configfile's (`prev`, AD5XSetup.save_config)
#[optimize(size)]
pub fn wrapped(h: &mut Host, by: &str, prev: &Entry, gcmd: &mut GCodeCommand) -> Option<CResult> {
    if by != "ad5x_setup" || h.pkg_s.setup.is_none() {
        return None;
    }
    Some(cmd_save_config(h, prev, gcmd))
}

// AD5XSetup._save_ready: false with nothing to save; else the queued moves
// finish first (as M400, configfile's patch 0015): the files read and
// written next block the reactor, and a move still running would get its
// next steps late
#[optimize(size)]
fn save_ready(h: &mut Host) -> bool {
    if !autosave_has_sections(h) {
        return false;
    }
    if h.printer.has_object("toolhead") {
        kiln_motion::toolhead::wait_moves(h);
    }
    true
}

// AD5XSetup.cmd_SAVE_CONFIG
#[optimize(size)]
fn cmd_save_config(h: &mut Host, prev: &Entry, gcmd: &mut GCodeCommand) -> CResult {
    if !save_ready(h) {
        return Ok(());
    }
    let mut probe = autosave(h, "probe");
    if let Some(i) = probe.iter().position(|(k, _)| k == "z_offset") {
        let old = setting_f(h, "probe", "z_offset", 0.)?;
        let (_, newv) = probe.remove(i);
        let newf = py_float_param(&newv)?;
        let z = kiln_py::round_ndigits(old - newf, 4);
        remove_section(h, "probe");
        for (opt, val) in &probe {
            h.configfile_set("probe", opt, val);
        }
        let zd = PyVal::dict(vec![("z", PyVal::Float(z))]);
        h.run_script_from_command(&format!("SAVE_VARIABLE VARIABLE=zoffset VALUE=\"{}\"\n_SET_GCODE_OFFSET Z={}", pyval::repr(&zd), py::fmt_f(z, 4)))?;
        h.respond_info(&format!("Z offset saved: {} mm (the print Z offset; [probe] z_offset stays {})", py::fmt_f(z, 3), py::fmt_f(old, 3)), true);
    }
    let moved = moved_sections(h);
    if !moved.is_empty() {
        write_tuning(h, &moved).map_err(|e| match e {
            E::Cmd(c) => c,
            E::Aborted => unreachable!(),
        })?;
        for (section, _) in &moved {
            remove_section(h, section);
        }
        let mut names: Vec<&str> = moved.iter().map(|(s, _)| s.as_str()).collect();
        kiln_py::sort(&mut names);
        let base = basename(&st(h).tuning_file);
        let mut msg = format!("{} saved to {base}", names.join(", "));
        let warn = overridden(h, &moved);
        if !warn.is_empty() {
            msg += &format!("; not in effect, overridden by: {}", warn.join("; "));
        }
        h.respond_info(&msg, true);
    }
    if autosave_has_sections(h) {
        h.call(prev, gcmd)
    } else if !moved.is_empty() {
        h.run_script_from_command("RESTART")
    } else {
        Ok(())
    }
}

/// os.path.basename
#[optimize(size)]
fn basename(p: &str) -> String {
    p.rsplit('/').next().unwrap_or("").to_string()
}

/// open(path) in text mode: universal newlines, UTF-8; Err(None) an
/// OSError, Err(Some(text)) a UnicodeDecodeError
#[optimize(size)]
fn read_text(path: &str) -> Result<String, Option<String>> {
    let b = std::fs::read(path).map_err(|_| None)?;
    let s = kiln_config::pyjson::decode_utf8(&b).map_err(Some)?;
    Ok(s.replace("\r\n", "\n").replace('\r', "\n"))
}

/// re.match(r"^\[([^]]+)\]$", line): the group
#[optimize(size)]
fn section_header(line: &str) -> Option<&str> {
    let body = kiln_py::text::dollar_ends(line).find_map(|l| l.strip_prefix('[').and_then(|r| r.strip_suffix(']')))?;
    (!body.is_empty() && !body.contains(']')).then_some(body)
}

// AD5XSetup._write_tuning: merge moved into tuning_file
#[optimize(size)]
fn write_tuning(h: &mut Host, moved: &[(String, Vec<(String, String)>)]) -> SR<()> {
    let path = st(h).tuning_file.clone();
    let mut sections: Vec<(String, Vec<(String, String)>)> = Vec::new();
    let put = |sections: &mut Vec<(String, Vec<(String, String)>)>, sec: &str, k: String, v: String| {
        let s = &mut sections.iter_mut().find(|(n, _)| n == sec).expect("section").1;
        match s.iter_mut().find(|(n, _)| *n == k) {
            Some(e) => e.1 = v,
            None => s.push((k, v)),
        }
    };
    match read_text(&path) {
        Ok(text) => {
            let mut section: Option<String> = None;
            for raw in text.split_inclusive('\n') {
                let line = py::strip(raw.split('#').next().unwrap_or(""));
                if let Some(m) = section_header(line) {
                    let name = py::strip(m).to_string();
                    if !sections.iter().any(|(n, _)| *n == name) {
                        sections.push((name.clone(), Vec::new()));
                    }
                    section = Some(name);
                } else if let Some(sec) = section.as_ref().filter(|s| !s.is_empty()) {
                    // re.match(r"^[^:=]+[:=]", line)
                    if let Some(i) = line.find([':', '=']).filter(|&i| i > 0) {
                        let (key, val) = (&line[..i], &line[i + 1..]);
                        put(&mut sections, sec, py::strip(key).to_string(), py::strip(val).to_string());
                    }
                }
            }
        }
        Err(None) => {}
        Err(Some(e)) => return Err(E::Cmd(internal(format!("UnicodeDecodeError: {e}")))),
    }
    for (section, opts) in moved {
        if !sections.iter().any(|(n, _)| n == section) {
            sections.push((section.clone(), Vec::new()));
        }
        for (k, v) in opts {
            put(&mut sections, section, k.clone(), v.clone());
        }
    }
    let mut out: Vec<String> = [
        "# Calibration results of the AD5X setup wizard",
        "# (SETUP_WIZARD_STEP STEP=finish). Included after the system",
        "# defaults (ad5x.cfg)",
        "# and before unit.cfg/local.cfg, which still win. Rewritten by",
        "# the next wizard run; delete a section to go back to the",
        "# defaults.",
        "",
    ]
    .iter()
    .map(|s| s.to_string())
    .collect();
    for (section, opts) in &sections {
        out.push(format!("[{section}]"));
        let mut kv = opts.clone();
        kiln_py::sort(&mut kv);
        out.extend(kv.iter().map(|(k, v)| format!("{k}: {v}")));
        out.push(String::new());
    }
    let tmp = format!("{path}.tmp");
    let r = std::fs::write(&tmp, out.join("\n")).map_err(|e| kiln_py::os_error(&e, &tmp)).and_then(|_| std::fs::rename(&tmp, &path).map_err(|e| kiln_py::os_error2(&e, &tmp, &path)));
    if let Err(e) = r {
        return Err(E::Cmd(cerr(format!("Can't write {path}: {e}"))));
    }
    Ok(())
}

// AD5XSetup._overridden: options in printer.cfg, unit.cfg, local.cfg that
// would hide a moved value
#[optimize(size)]
fn overridden(h: &mut Host, moved: &[(String, Vec<(String, String)>)]) -> Vec<String> {
    let cfg = h.printer.get_start_args().get("config_file").cloned().unwrap_or_default();
    let cfgdir = std::path::Path::new(&cfg).parent().map(|p| p.to_string_lossy().into_owned()).unwrap_or_default();
    let mut found = Vec::new();
    for name in ["printer.cfg", "unit.cfg", "local.cfg"] {
        let path = if cfgdir.is_empty() { name.to_string() } else { format!("{cfgdir}/{name}") };
        let text = match read_text(&path) {
            Ok(t) => t,
            Err(None) => continue,
            Err(Some(e)) => {
                // a UnicodeDecodeError is not an OSError: it ends the step
                exception_escapes(&internal(format!("UnicodeDecodeError: {e}")));
            }
        };
        let head = text.split("#*# <-").next().unwrap_or("");
        let mut section: Option<String> = None;
        for line in super::ifs::file_scan::splitlines(head) {
            let line = py::rstrip(line.split('#').next().unwrap_or(""));
            if let Some(m) = section_header(py::strip(line)) {
                section = Some(py::strip(m).to_string());
                continue;
            }
            // re.match(r"^([A-Za-z0-9_]+)\s*[:=]", line)
            let n = line.chars().take_while(|c| c.is_ascii_alphanumeric() || *c == '_').count();
            if n == 0 {
                continue;
            }
            let rest = line[n..].trim_start_matches(kiln_py::text::is_re_space);
            if !rest.starts_with([':', '=']) {
                continue;
            }
            let opt = line[..n].to_lowercase();
            if let Some(sec) = &section
                && let Some((_, opts)) = moved.iter().find(|(s, _)| s == sec)
                && opts.iter().any(|(k, _)| *k == opt)
            {
                found.push(format!("{name} [{sec}] {opt}"));
            }
        }
    }
    found
}

// AD5XSetup._request_wizard
#[optimize(size)]
fn request_wizard(h: &mut Host) -> Result<String, CommandError> {
    let path = st(h).wizard_flag.clone();
    if let Err(e) = std::fs::write(&path, "requested by SETUP_WIZARD\n") {
        return Err(cerr(format!("Can't write {path}: {}", kiln_py::os_error(&e, &path))));
    }
    h.respond_info("action:ad5x_setup_wizard", false);
    Ok("Setup wizard requested: the screen opens it now if it listens, else at its next start".into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[optimize(size)]
    fn material_names_as_python() {
        // MATERIAL_RE.match: 1-16 of [A-Za-z0-9+_.-], `$` before a final "\n"
        for (s, ok) in [("PLA", true), ("PETG-CF", true), ("a+b_c.d-e", true), ("", false), ("12345678901234567", false), ("1234567890123456", true), ("PLA\n", true), ("PLA\n\n", false), ("PL A", false), ("PLÄ", false)] {
            assert_eq!(material_re(s), ok, "{s:?}");
        }
    }

    #[test]
    #[optimize(size)]
    fn steps_order() {
        // on the screen: the filament step before the IFS tuning, mesh and
        // the purge box before the Z offset, the soak after the IFS
        let at = |s: &str| STEPS.iter().position(|x| *x == s).unwrap();
        assert!(at("filament") < at("ifs") && at("mesh") < at("zoffset") && at("trash") < at("zoffset"));
        assert!(at("ifs") < at("soak") && at("soak") < at("summary") && at("summary") < at("finish"));
        assert_eq!(STEPS.join(","), "selfcheck,pid,mesh,shaper,filament,ifs,trash,zoffset,soak,summary,finish");
    }

    #[test]
    #[optimize(size)]
    fn busy_states() {
        // only a running or paused print holds the steps back (a complete,
        // cancelled or failed one doesn't)
        assert_eq!(BUSY_STATES, ["printing", "paused"]);
        for s in ["standby", "complete", "cancelled", "error"] {
            assert!(!BUSY_STATES.contains(&s));
        }
    }

    #[test]
    #[optimize(size)]
    fn exception_texts() {
        assert_eq!(exc_str(&internal("ValueError: invalid literal for int() with base 10: 'yes'")), "invalid literal for int() with base 10: 'yes'");
        assert_eq!(exc_str(&internal("gcode.CommandError: x")), "x");
        assert_eq!(exc_str(&internal("kiln-host: no Error: here")), "kiln-host: no Error: here");
    }

    #[test]
    #[optimize(size)]
    fn section_headers_as_python() {
        for (s, want) in [("[extruder]", Some("extruder")), ("[a b]", Some("a b")), ("[]", None), ("[a]b]", None), ("[a] ", None), ("x[a]", None), ("[a]\n", Some("a"))] {
            assert_eq!(section_header(s), want, "{s:?}");
        }
    }
}
