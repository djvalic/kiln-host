//! Kiln's klipper/extras/ad5x_resume.py (v1.0.1-next c783e3df; Kiln
//! v1.1.0's f3dc9ba1, 99dfb98e and d8036831 since stage 8 S0; v1.2.2-fixes
//! 3633036a: the nozzle guard armed after M24; Kiln 05b05fd4: more than
//! 4 gcode_position components, E where axis_map says): power-loss
//! recovery. While an SD print runs its state is taken every `interval`
//! (the `_tick` timer: virtual_sdcard, gcode_move, the toolhead, heaters,
//! the part fan, bed_mesh, ifs) under the G-code mutex, between two lines,
//! and written WRITE_DELAY seconds later to `state_file` as JSON;
//! RESUME_INTERRUPTED continues it with a G-code script (QUERY_ENDSTOPS,
//! _KILN_RESUME_Y_BACKOFF, _KILN_RESUME_MESH, _KILN_RESUME_SELECT),
//! CLEAR_INTERRUPTED forgets it. A state file `check_state` refuses is
//! ignored with a message. Stage 7 package R; Kiln's bugs are kept (D7).
//!
//! The state file is whatever JSON a fixture or a crash left, so the
//! port reads it as Python values (pyval.rs) with Python's exceptions for
//! a value of the wrong type (`Exc`): a ready handler's exception is
//! klippy's "Internal error during ready callback: str(e)".
//!
//! The tick is a wall-clock timer. In batch mode klippy runs it at
//! klippy:ready and then 10 s of wall time later, which a batch run
//! doesn't reach: kiln-host runs the first tick and then stops it there
//! (the batch clock jumps to the next timer, so a periodic tick would
//! write state files klippy never writes). In live mode it runs as
//! Python's.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::kiln::Plain;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_config::pyos::relpath;
use kiln_motion::py;
use kiln_reactor::{Timer, NEVER, NOW};
use kiln_serial::log;

use crate::gcode::{self, cerr, internal, CResult};
use kiln_motion::CommandError;
use crate::load;
use crate::printer::Host;
use crate::pyval::{self, PyExc, PyVal};
use crate::webhooks::request::dict_get_str;

const FORMAT: i128 = 1;
/// Seconds between taking the state and writing it
const WRITE_DELAY: f64 = 3.;

pub const COMMANDS: [&str; 5] = ["RESUME_INTERRUPTED", "CLEAR_INTERRUPTED", "_KILN_RESUME_SELECT", "_KILN_RESUME_MESH", "_KILN_RESUME_Y_BACKOFF"];

/// ad5x_resume.Ad5xResume (Host.pkg_r.resume)
pub struct Ad5xResume {
    /// as klippy names it (expanduser)
    pub state_file: String,
    pub interval: f64,
    pub lift: f64,
    pub prime: f64,
    /// state of an interrupted print
    pub saved: Option<PyVal>,
    /// file position of the last save
    pub last_pos: Option<i128>,
    /// print_stats state seen last
    pub last_state: Option<String>,
    pub saved_at: Option<f64>,
    /// (when, state): taken, not written yet
    pub to_write: Option<(f64, PyVal)>,
    pub write_delay: f64,
    pub pending: Option<PyVal>,
    pub timer: Option<Timer<Host>>,
    /// the state file's writer thread (Kiln resume-nonblock)
    pub writer: Writer,
}

// ---- Python operations on the state's values ----

type Exc = PyExc;
type R<T> = Result<T, Exc>;

#[optimize(size)]
fn exc<T>(ty: &'static str, msg: impl Into<String>) -> R<T> {
    Err(PyExc::new(ty, msg))
}

#[optimize(size)]
fn tname(v: &PyVal) -> &'static str {
    pyval::type_name(v)
}

/// v[key] with a str key
#[optimize(size)]
fn getk<'a>(v: &'a PyVal, key: &str) -> R<&'a PyVal> {
    match v {
        PyVal::Dict(d) => dict_get_str(d, key).map_or_else(|| exc("KeyError", kiln_py::repr_str(key)), Ok),
        PyVal::List(_) => exc("TypeError", "list indices must be integers or slices, not str"),
        PyVal::Tuple(_) => exc("TypeError", "tuple indices must be integers or slices, not str"),
        PyVal::Str(_) => exc("TypeError", "string indices must be integers, not 'str'"),
        v => exc("TypeError", format!("'{}' object is not subscriptable", tname(v))),
    }
}

/// v.get(key, default) of a dict
#[optimize(size)]
fn get_or<'a>(v: &'a PyVal, key: &str, default: &'a PyVal) -> R<&'a PyVal> {
    match v {
        PyVal::Dict(d) => Ok(dict_get_str(d, key).unwrap_or(default)),
        v => exc("AttributeError", format!("'{}' object has no attribute 'get'", tname(v))),
    }
}

/// The items of a list or tuple (iteration of other types: TypeError)
#[optimize(size)]
fn seq(v: &PyVal) -> R<&[PyVal]> {
    match v {
        PyVal::List(l) | PyVal::Tuple(l) => Ok(l),
        v => exc("TypeError", format!("'{}' object is not iterable", tname(v))),
    }
}

/// v[i] (i >= 0)
#[optimize(size)]
fn idx(v: &PyVal, i: usize) -> R<&PyVal> {
    match v {
        PyVal::List(l) => l.get(i).map_or_else(|| exc("IndexError", "list index out of range"), Ok),
        PyVal::Tuple(l) => l.get(i).map_or_else(|| exc("IndexError", "tuple index out of range"), Ok),
        PyVal::Dict(d) => d.iter().find(|(k, _)| k.py_eq(&PyVal::Int(i as i128))).map(|(_, v)| v).map_or_else(|| exc("KeyError", i.to_string()), Ok),
        PyVal::Str(_) => exc("kiln_host.Unsupported", "a str indexed in the state file"),
        v => exc("TypeError", format!("'{}' object is not subscriptable", tname(v))),
    }
}

/// a, b, c = v
#[optimize(size)]
fn unpack(v: &PyVal, n: usize) -> R<&[PyVal]> {
    let l = match v {
        PyVal::List(l) | PyVal::Tuple(l) => l,
        v => return exc("TypeError", format!("cannot unpack non-iterable {} object", tname(v))),
    };
    if l.len() > n {
        return exc("ValueError", format!("too many values to unpack (expected {n}, got {})", l.len()));
    }
    if l.len() < n {
        return exc("ValueError", format!("not enough values to unpack (expected {n}, got {})", l.len()));
    }
    Ok(l)
}

/// A number as a float for arithmetic with a float (int, bool, float)
#[optimize(size)]
fn num(v: &PyVal, op: &str) -> R<f64> {
    match v {
        PyVal::Float(f) => Ok(*f),
        PyVal::Int(_) | PyVal::Bool(_) | PyVal::BigInt(_) => pyval::int_to_float(v).unwrap(),
        PyVal::Str(_) | PyVal::List(_) | PyVal::Tuple(_) if op == "*" => exc("TypeError", "can't multiply sequence by non-int of type 'float'"),
        v => exc("TypeError", format!("unsupported operand type(s) for {op}: '{}' and 'float'", tname(v))),
    }
}

/// "%.Nf" % v
#[optimize(size)]
fn pct_f(v: &PyVal, prec: usize) -> R<String> {
    match v {
        PyVal::Float(_) | PyVal::Int(_) | PyVal::Bool(_) | PyVal::BigInt(_) => Ok(py::fmt_f(num(v, "%")?, prec)),
        v => exc("TypeError", format!("must be real number, not {}", tname(v))),
    }
}

/// "%d" % v
#[optimize(size)]
fn pct_d(v: &PyVal) -> R<String> {
    match v {
        PyVal::Int(i) => Ok(i.to_string()),
        PyVal::BigInt(d) => Ok(d.clone()),
        PyVal::Bool(b) => Ok((*b as i32).to_string()),
        PyVal::Float(f) => kiln_py::fmt_d_float(*f).map_err(|e| {
            let (t, m) = e.split_once(": ").unwrap();
            PyExc::new(if t == "ValueError" { "ValueError" } else { "OverflowError" }, m)
        }),
        v => exc("TypeError", format!("%d format: a real number is required, not {}", tname(v))),
    }
}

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
fn as_str(v: &PyVal) -> R<&str> {
    match v {
        PyVal::Str(s) => Ok(s),
        v => exc("TypeError", format!("expected str, bytes or os.PathLike object, not {}", tname(v))),
    }
}

/// os.path.basename
#[optimize(size)]
fn basename(v: &PyVal) -> R<String> {
    let s = as_str(v)?;
    Ok(s.rsplit('/').next().unwrap_or("").to_string())
}

/// The form a Python exception takes as a command's error
#[optimize(size)]
fn cmd_exc(e: Exc) -> CommandError {
    internal(e.text())
}

/// "%.4f" % v of a float
#[optimize(size)]
fn f4(v: f64) -> String {
    py::fmt_f(v, 4)
}

// ---- load ----

#[optimize(size)]
fn shape_f(o: &Plain, key: &str) -> f64 {
    match o.values.iter().find(|(k, _)| k == key).map(|(_, v)| v) {
        Some(kiln_config::PyVal::Float(v)) => *v,
        Some(kiln_config::PyVal::Int(v)) => *v as f64,
        v => panic!("ad5x_resume: {key} is {v:?}"),
    }
}

// ad5x_resume.load_config (Ad5xResume.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("ad5x_resume").load_config.unwrap())(p, config)?;
    let r = {
        let pl = o.downcast_ref::<Plain>().expect("ad5x_resume: kiln-config's Plain");
        let sf = pl.values.iter().find(|(k, _)| k == "state_file").unwrap().1.py_str();
        Ad5xResume {
            state_file: super::save_variables::expanduser(&sf),
            interval: shape_f(pl, "interval"),
            lift: shape_f(pl, "lift"),
            prime: shape_f(pl, "prime"),
            saved: None,
            last_pos: None,
            last_state: None,
            saved_at: None,
            to_write: None,
            write_delay: WRITE_DELAY,
            pending: None,
            timer: None,
            writer: Writer::default(),
        }
    };
    super::modules(p).borrow_mut().x.pkg_r.resume = Some(r);
    load::on(p, "klippy:ready", |h, _| ready(h).map_err(|e| kiln_config::Error::internal(e.ty, e.msg)));
    // (Kiln resume-nonblock) a write under way ends before the next start
    load::on(p, "klippy:disconnect", |h, _| {
        disconnect(h);
        Ok(())
    });
    load::ported(p, &COMMANDS)?;
    Ok(o)
}

#[optimize(size)]
fn rs(h: &mut Host) -> &mut Ad5xResume {
    h.pkg_r.resume.as_mut().expect("[ad5x_resume]")
}

// ---- state file ----

// check_state's num(v): an int or float, not a bool, finite (math.isfinite
// of an int beyond the float range is an OverflowError)
#[optimize(size)]
fn finite_num(v: &PyVal) -> R<bool> {
    match v {
        PyVal::Float(f) => Ok(f.is_finite()),
        PyVal::Int(_) => Ok(true),
        PyVal::BigInt(_) => pyval::int_to_float(v).unwrap().map(|f| f.is_finite()),
        _ => Ok(false),
    }
}

// check_state's nums(v, n, exact)
#[optimize(size)]
fn finite_nums(v: &PyVal, n: usize, exact: bool) -> R<bool> {
    let PyVal::List(l) = v else { return Ok(false) };
    if if exact { l.len() != n } else { l.len() < n } {
        return Ok(false);
    }
    for x in l.iter().take(n) {
        if !finite_num(x)? {
            return Ok(false);
        }
    }
    Ok(true)
}

#[optimize(size)]
fn is_int(v: &PyVal) -> bool {
    matches!(v, PyVal::Int(_) | PyVal::BigInt(_))
}

// ad5x_resume.check_state: None if st is a state RESUME_INTERRUPTED can
// use, else why not
#[optimize(size)]
pub fn check_state(st: &PyVal) -> R<Option<String>> {
    let PyVal::Dict(d) = st else { return Ok(Some("not a JSON object".into())) };
    let get = |k: &str| dict_get_str(d, k).unwrap_or(&PyVal::None);
    let why = |w: &str| Ok(Some(w.to_string()));
    let fmt = get("format");
    if !fmt.py_eq(&PyVal::Int(FORMAT)) {
        return Ok(Some(format!("format {}, not {FORMAT}", pyval::repr(fmt))));
    }
    if !matches!(get("file"), PyVal::Str(f) if !f.is_empty()) {
        return why("no file");
    }
    let pos_ok = match get("position") {
        PyVal::Int(i) => *i >= 0,
        PyVal::BigInt(b) => !b.starts_with('-'),
        _ => false,
    };
    if !pos_ok {
        return why("no file position");
    }
    // gcode_position: X, Y, Z, E and, since Klipper v0.14, any extra axes
    // (manual_stepper GCODE_AXIS); axis_map says where E is
    for (key, n, exact) in [("gcode_position", 4, false), ("homing_origin", 3, false), ("toolhead_position", 3, true), ("axis_maximum", 3, false)] {
        if !finite_nums(get(key), n, exact)? {
            return Ok(Some(format!("no {key}")));
        }
    }
    let am = get("axis_map");
    if !matches!(am, PyVal::None) {
        let ok = match am {
            PyVal::Dict(m) => m.iter().all(|(k, i)| {
                matches!(k, PyVal::Str(_))
                    && match i {
                        PyVal::Int(i) => *i >= 0,
                        PyVal::BigInt(b) => !b.starts_with('-'),
                        _ => false,
                    }
            }),
            _ => false,
        };
        if !ok {
            return why("bad axis_map");
        }
    }
    let PyVal::List(gp) = get("gcode_position") else { unreachable!("checked above") };
    // ei >= len(gcode_position) or not num(gcode_position[ei])
    let e_ok = match e_index(st)? {
        PyVal::Int(i) if i >= 0 && i < gp.len() as i128 => finite_num(&gp[i as usize])?,
        _ => false,
    };
    if !e_ok {
        return why("no gcode_position E");
    }
    for key in ["time", "speed_factor", "extrude_factor", "speed", "fan"] {
        if !finite_num(get(key))? {
            return Ok(Some(format!("no {key}")));
        }
    }
    for key in ["absolute_coordinates", "absolute_extrude"] {
        if !matches!(get(key), PyVal::Bool(_)) {
            return Ok(Some(format!("no {key}")));
        }
    }
    let v_ok = match get("velocity") {
        PyVal::List(v) if v.len() == 4 => finite_nums(&PyVal::List(v[..3].to_vec()), 3, true)? && (matches!(v[3], PyVal::None) || finite_num(&v[3])?),
        _ => false,
    };
    if !v_ok {
        return why("no velocity limits");
    }
    let h_ok = match get("heaters") {
        PyVal::Dict(h) => {
            let mut ok = true;
            for (_, t) in h {
                if !finite_num(t)? {
                    ok = false;
                    break;
                }
            }
            ok
        }
        _ => false,
    };
    if !h_ok {
        return why("no heater targets");
    }
    let pa = get("pressure_advance");
    if !matches!(pa, PyVal::None) {
        let ok = match pa {
            PyVal::List(l) if l.len() == 2 => matches!(l[0], PyVal::None) || finite_nums(pa, 2, true)?,
            _ => false,
        };
        if !ok {
            return why("bad pressure_advance");
        }
    }
    let mesh = get("mesh");
    if !matches!(mesh, PyVal::None) {
        let ok = match mesh {
            PyVal::Dict(m) => {
                let mget = |k: &str| dict_get_str(m, k).unwrap_or(&PyVal::None);
                match mget("points") {
                    PyVal::List(pts) if matches!(mget("params"), PyVal::Dict(_)) && matches!(mget("name"), PyVal::Str(_)) && !pts.is_empty() => {
                        let mut ok = true;
                        for r in pts {
                            let row_ok = match (r, &pts[0]) {
                                (PyVal::List(r), PyVal::List(p0)) if !r.is_empty() && r.len() == p0.len() => {
                                    let mut all = true;
                                    for z in r {
                                        if !finite_num(z)? {
                                            all = false;
                                            break;
                                        }
                                    }
                                    all
                                }
                                _ => false,
                            };
                            if !row_ok {
                                ok = false;
                                break;
                            }
                        }
                        ok
                    }
                    _ => false,
                }
            }
            _ => false,
        };
        if !ok {
            return why("bad bed mesh");
        }
    }
    let ifs = get("ifs");
    if !matches!(ifs, PyVal::None) {
        let ok = match ifs {
            PyVal::Dict(i) => dict_get_str(i, "channel").is_some_and(is_int),
            _ => false,
        };
        if !ok {
            return why("bad IFS state");
        }
    }
    Ok(None)
}

// ad5x_resume.e_index: where E is in st's gcode_position, by the saved
// axis_map (Klipper v0.14 can put extra axes before it), else 3
#[optimize(size)]
fn e_index(st: &PyVal) -> R<PyVal> {
    let none = PyVal::None;
    if let PyVal::Dict(am) = get_or(st, "axis_map", &none)?
        && let Some(i) = dict_get_str(am, "E")
    {
        return Ok(i.clone());
    }
    Ok(PyVal::Int(3))
}

// Ad5xResume._load: a state check_state refuses is logged (and at ready
// said) and ignored
#[optimize(size)]
fn load_state(h: &mut Host, report: bool) -> R<Option<PyVal>> {
    let path = rs(h).state_file.clone();
    let Ok(bytes) = std::fs::read(&path) else { return Ok(None) };
    // open() in text mode (UTF-8, universal newlines), json.load:
    // UnicodeDecodeError and JSONDecodeError are ValueErrors
    let why = match kiln_config::pyjson::decode_utf8(&bytes) {
        Err(e) => format!("not JSON ({e})"),
        Ok(text) => {
            let text = text.replace("\r\n", "\n").replace('\r', "\n");
            match pyval::json_loads_str(&text) {
                Err(e) if e.is_unsupported() => return exc("kiln_host.Unsupported", e.msg),
                Err(e) => format!("not JSON ({})", e.msg),
                Ok(st) => match check_state(&st)? {
                    None => return Ok(Some(st)),
                    Some(w) => w,
                },
            }
        }
    };
    // A file a crash cut short, or one edited by hand: never a shutdown
    let msg = format!("Interrupted print: {path} can't be resumed: {why}. CLEAR_INTERRUPTED removes it.");
    log::warning(&format!("ad5x_resume: {msg}"));
    if report {
        h.respond_info(&msg, true);
    }
    Ok(None)
}

// ---- the writer thread ----
//
// Kiln resume-nonblock (ad5x_resume.StateWriter): the fsync of the state
// file can take most of a second on the AD5X eMMC, and in the reactor
// thread that starved the step queue ("Timer too close"). The state is
// taken in the reactor; json.dumps, the write, fsync and rename run in a
// thread of its own. At most one write is under way, a state handed over
// meanwhile replaces one still waiting, and clear() bumps an epoch: a
// write of an older epoch drops its file instead of renaming it (the
// rename happens under the lock clear() takes). The thread's log lines go
// through the reactor's async callback until klippy's exit. The live
// replay writes in the reactor thread as before (its trace reads the file
// after each step).

/// A write (open to rename) that takes longer is logged: a slow eMMC
const SLOW_WRITE: f64 = 0.3;
/// How long klippy's exit or restart waits for a write under way
const FLUSH_TIMEOUT: f64 = 5.;

/// How the writer's thread logs: (level, text)
type Report = std::sync::Arc<dyn Fn(u8, String) + Send + Sync>;

#[derive(Default)]
struct WState {
    /// (epoch, path, state): handed over, not started
    waiting: Option<(u32, String, PyVal)>,
    /// a write under way
    busy: bool,
    /// bumped by clear()
    epoch: u32,
    stopping: bool,
    /// klippy's exit: the reactor's async callbacks won't run
    exiting: bool,
    /// tests: the files renamed into place
    #[cfg(test)]
    renamed: u32,
}

type Shared = std::sync::Arc<(std::sync::Mutex<WState>, std::sync::Condvar)>;

/// ad5x_resume.StateWriter
#[derive(Default)]
pub struct Writer {
    shared: Shared,
    started: bool,
    /// the reactor's async callback (None: log here, as tests do)
    report: Option<Report>,
    /// tests: a delay in the thread before each write
    #[cfg(test)]
    delay: f64,
}

impl Writer {
    // StateWriter.submit: returns at once
    #[optimize(size)]
    fn submit(&mut self, path: String, st: PyVal) {
        let (m, cv) = &*self.shared;
        let mut g = m.lock().unwrap();
        if g.stopping {
            return;
        }
        g.waiting = Some((g.epoch, path, st));
        if !self.started {
            self.started = true;
            let shared = self.shared.clone();
            let report = self.report.clone();
            #[cfg(test)]
            let delay = self.delay;
            #[cfg(not(test))]
            let delay = 0.;
            // (a small stack: it formats a log line at most)
            let r = std::thread::Builder::new().name("ad5x_resume-writer".into()).stack_size(64 * 1024).spawn(move || writer_run(&shared, report.as_ref(), delay));
            if let Err(e) = r {
                // no thread: written here, as before
                log::error(&format!("ad5x_resume: no writer thread ({e})"));
                let job = g.waiting.take().unwrap();
                g.busy = true;
                drop(g);
                write_one(&self.shared, None, job, 0.);
                return;
            }
        }
        cv.notify_all();
    }

    // StateWriter.clear: drop what waits and void a write under way; the
    // caller removes the file
    #[optimize(size)]
    fn clear(&self) {
        let mut g = self.shared.0.lock().unwrap();
        g.epoch = g.epoch.wrapping_add(1);
        g.waiting = None;
    }

    // StateWriter.flush: wait until nothing waits or is under way (or the
    // timeout); true if all was written
    #[optimize(size)]
    fn flush(&self, timeout: f64) -> bool {
        let (m, cv) = &*self.shared;
        let end = std::time::Instant::now() + std::time::Duration::from_secs_f64(timeout);
        let mut g = m.lock().unwrap();
        while g.waiting.is_some() || g.busy {
            let now = std::time::Instant::now();
            if now >= end || !self.started {
                return false;
            }
            g = cv.wait_timeout(g, end - now).unwrap().0;
        }
        true
    }

    // StateWriter.stop: klippy's exit or restart; what is due is written,
    // then the thread ends (not joined: it ends on its own once flushed)
    #[optimize(size)]
    pub fn stop(&self, path: &str) -> bool {
        self.shared.0.lock().unwrap().exiting = true;
        let done = self.flush(FLUSH_TIMEOUT);
        let (m, cv) = &*self.shared;
        m.lock().unwrap().stopping = true;
        cv.notify_all();
        if !done {
            log::warning(&format!("ad5x_resume: {path} not written within {} s of Klipper's exit", py::fmt_f(FLUSH_TIMEOUT, 0)));
        }
        done
    }
}

// StateWriter._report: through the reactor while it runs
#[optimize(size)]
fn report(shared: &Shared, rep: Option<&Report>, level: u8, text: String) {
    let exiting = shared.0.lock().unwrap().exiting;
    match rep {
        Some(r) if !exiting => r(level, text),
        _ => log::log(level, &text),
    }
}

// StateWriter._run
#[optimize(size)]
fn writer_run(shared: &Shared, rep: Option<&Report>, delay: f64) {
    let (m, cv) = &**shared;
    loop {
        let job = {
            let mut g = m.lock().unwrap();
            while g.waiting.is_none() && !g.stopping {
                g = cv.wait(g).unwrap();
            }
            let Some(job) = g.waiting.take() else { return };
            g.busy = true;
            job
        };
        write_one(shared, rep, job, delay);
    }
}

// StateWriter._write_one: a temporary file, fsync, rename while the epoch
// is still the job's; then busy cleared (_run's finally)
#[optimize(size)]
fn write_one(shared: &Shared, rep: Option<&Report>, (epoch, path, st): (u32, String, PyVal), delay: f64) {
    let (m, cv) = &**shared;
    let start = std::time::Instant::now();
    if delay > 0. {
        std::thread::sleep(std::time::Duration::from_secs_f64(delay));
    }
    match save(&path, &st, |tmp, path| {
        let g = m.lock().unwrap();
        if g.epoch != epoch {
            // voided by clear(): this older state must not come back
            return Ok(false);
        }
        #[cfg(test)]
        let mut g = g;
        #[cfg(test)]
        {
            g.renamed += 1;
        }
        let r = std::fs::rename(tmp, path).map(|_| true);
        drop(g);
        r
    }) {
        Err(SaveErr::Os(e)) => report(shared, rep, log::INFO, e),
        Err(SaveErr::Other(e)) => report(shared, rep, log::ERROR, format!("ad5x_resume: writer: {e}")),
        Ok(()) => {
            let took = start.elapsed().as_secs_f64();
            if took > SLOW_WRITE {
                report(shared, rep, log::WARNING, format!("ad5x_resume: saving {path} took {} s (slow storage; Klipper went on meanwhile)", py::fmt_f(took, 3)));
            }
        }
    }
    let mut g = m.lock().unwrap();
    g.busy = false;
    cv.notify_all();
}

enum SaveErr {
    /// the "can't save" line of an OSError
    Os(String),
    /// json.dump's exception (TYPE: msg)
    Other(String),
}

// The file operations of Ad5xResume._write / StateWriter._write_one: the
// tmp file written and synced, then `rename(tmp, path)` (false: not
// renamed); the tmp file removed unless renamed
#[optimize(size)]
fn save(path: &str, st: &PyVal, rename: impl FnOnce(&str, &str) -> std::io::Result<bool>) -> Result<(), SaveErr> {
    let tmp = format!("{path}.tmp");
    let mut text_err = None;
    let r = (|| -> std::io::Result<bool> {
        use std::io::Write;
        let mut f = std::fs::File::create(&tmp)?;
        // json.dump(st, f)
        let mut text = String::new();
        if let Err(e) = pyval::json_encode(st, pyval::JSON_DEFAULT, &mut text) {
            text_err = Some(e.text());
            return Ok(false);
        }
        f.write_all(text.as_bytes())?;
        f.flush()?;
        f.sync_all()?;
        drop(f);
        rename(&tmp, path)
    })();
    let out = match (r, text_err) {
        (_, Some(e)) => Err(SaveErr::Other(e)),
        (Ok(_), None) => Ok(()),
        (Err(e), None) => {
            // str(OSError): the file name of the call that failed
            let name = if std::path::Path::new(&tmp).exists() { path } else { &tmp };
            Err(SaveErr::Os(format!("ad5x_resume: can't save {path}: {}", kiln_serial::sys::py_oserror(&e, name))))
        }
    };
    if std::path::Path::new(&tmp).exists() {
        // voided by clear(), or a failed write: drop the file
        let _ = std::fs::remove_file(&tmp);
    }
    out
}

// Ad5xResume._write: in the writer's thread; the live replay's here
#[optimize(size)]
fn write_state(h: &mut Host, st: PyVal) {
    let path = rs(h).state_file.clone();
    if crate::live::replay::active() {
        match save(&path, &st, |tmp, path| std::fs::rename(tmp, path).map(|_| true)) {
            Ok(()) => {}
            Err(SaveErr::Os(e)) => log::info(&e),
            Err(SaveErr::Other(e)) => log::error(&format!("ad5x_resume: writer: {e}")),
        }
        return;
    }
    let r = rs(h);
    if r.writer.report.is_none() && !r.writer.started {
        // the thread's log lines: logged in the reactor thread
        let ah = h.reactor.async_handle();
        let rep: Report = std::sync::Arc::new(move |level, text| ah.register_async_callback("ad5x_resume", move |_: &mut Host, _| log::log(level, &text), NOW));
        rs(h).writer.report = Some(rep);
    }
    rs(h).writer.submit(path, st);
}

// Ad5xResume._remove: first the writer's clear(), so a write still under
// way can't bring the file back
#[optimize(size)]
fn remove(h: &mut Host) {
    let r = rs(h);
    r.saved = None;
    r.writer.clear();
    let _ = std::fs::remove_file(&r.state_file);
}

// Ad5xResume._disconnect: exit or restart, the reactor has stopped
#[optimize(size)]
fn disconnect(h: &mut Host) {
    let r = rs(h);
    r.writer.stop(&r.state_file);
}

// ---- recording ----

// Ad5xResume._ready
#[optimize(size)]
fn ready(h: &mut Host) -> R<()> {
    let saved = load_state(h, true)?;
    rs(h).saved = saved.clone();
    if let Some(s) = saved {
        let name = basename(getk(&s, "file")?)?;
        let zv = idx(getk(&s, "gcode_position")?, 2)?.clone();
        let tv = getk(&s, "time")?;
        // time.strftime(..., time.localtime(t)); a replay's is fixed
        let when = match crate::live::replay::wall_time() {
            Some(_) => super::ad5x_soak::strftime_fixed(false),
            None => {
                let t = match tv {
                    PyVal::None => super::ad5x_soak::wall_now(),
                    v @ (PyVal::Float(_) | PyVal::Int(_) | PyVal::Bool(_) | PyVal::BigInt(_)) => num(v, "-")?,
                    v => return exc("TypeError", format!("'{}' object cannot be interpreted as an integer", tname(v))),
                };
                super::ad5x_soak::strftime_local(t, false).map_err(|e| {
                    let (ty, m) = e.split_once(": ").unwrap();
                    PyExc::new(if ty == "OverflowError" { "OverflowError" } else { "OSError" }, m)
                })?
            }
        };
        let z = pct_f(&zv, 2)?;
        h.respond_info(
            &format!("Interrupted print: {name} at Z {z} ({when}). RESUME_INTERRUPTED CONFIRM=1 continues it, CLEAR_INTERRUPTED forgets it."),
            true,
        );
    }
    let t = h.reactor.register_timer("_tick", Rc::new(tick), NOW);
    rs(h).timer = Some(t);
    Ok(())
}

// Ad5xResume._tick
#[optimize(size)]
fn tick(h: &mut Host, eventtime: f64) -> f64 {
    if let Err(e) = check(h, eventtime) {
        // logging.exception("ad5x_resume")
        log::error("ad5x_resume");
        log::error(&e.text());
    }
    if !super::live_m::is_live(h) && !crate::live::replay::active() {
        // batch mode: klippy's next tick is 10 s of wall time away
        rs(h).timer = None;
        return NEVER;
    }
    // (check may have waited for the G-code lock)
    let now = h.monotonic();
    let r = rs(h);
    now + if r.last_state.as_deref() == Some("printing") { 1. } else { r.interval }
}

#[optimize(size)]
fn ps_state(h: &mut Host, eventtime: f64) -> String {
    match h.print_stats_status(eventtime) {
        PyVal::Dict(d) => match dict_get_str(&d, "state") {
            Some(PyVal::Str(s)) => s.clone(),
            _ => String::new(),
        },
        _ => String::new(),
    }
}

// Ad5xResume._check
#[optimize(size)]
fn check(h: &mut Host, eventtime: f64) -> R<()> {
    let state = ps_state(h, eventtime);
    let prev = rs(h).last_state.replace(state.clone());
    if (state == "complete" || state == "cancelled") && prev.as_deref() != Some(state.as_str()) {
        rs(h).to_write = None;
        remove(h);
        rs(h).last_pos = None;
        return Ok(());
    }
    if let Some((when, _)) = rs(h).to_write {
        if state != "printing" && state != "paused" {
            // ended some other way (error, shutdown): keep the last written
            rs(h).to_write = None;
        } else if eventtime >= when {
            let (_, st) = rs(h).to_write.take().unwrap();
            write_state(h, st);
            // this print's file replaces an older one
            rs(h).saved = None;
        }
    }
    if state != "printing" {
        return Ok(());
    }
    let Some(vsd) = h.vsd.as_ref() else { return exc("KeyError", "kiln-host: no virtual_sdcard") };
    if !vsd.is_active() {
        return Ok(());
    }
    let file_position = vsd.file_position;
    let r = rs(h);
    if let Some(at) = r.saved_at
        && eventtime - at < r.interval
    {
        return Ok(());
    }
    if Some(file_position) == r.last_pos {
        return Ok(());
    }
    // Between two lines: the SD reader holds the G-code lock for a whole
    // line, so this waits for the end of the current one
    h.gcode_mutex_lock();
    let taken = take_locked(h);
    h.gcode_mutex_unlock();
    let Some((now, pos, st)) = taken? else { return Ok(()) };
    let r = rs(h);
    r.last_pos = Some(pos);
    r.saved_at = Some(now);
    r.to_write = Some((now + r.write_delay, st));
    Ok(())
}

// _check's `with self.gcode.get_mutex():` block: (now, pos, state) or None
#[optimize(size)]
fn take_locked(h: &mut Host) -> R<Option<(f64, i128, PyVal)>> {
    let now = h.monotonic();
    if ps_state(h, now) != "printing" {
        return Ok(None);
    }
    let Some(vsd) = h.vsd.as_ref() else { return Ok(None) };
    if !vsd.is_active() || vsd.cmd_from_sd {
        return Ok(None);
    }
    let pos = vsd.file_position;
    if Some(pos) == rs(h).last_pos {
        return Ok(None);
    }
    Ok(snapshot(h, now)?.map(|st| (now, pos, st)))
}

#[optimize(size)]
fn status(h: &mut Host, name: &str, eventtime: f64) -> R<Option<Vec<(PyVal, PyVal)>>> {
    match h.get_status(name, eventtime) {
        Some(Ok(PyVal::Dict(d))) => Ok(Some(d)),
        Some(Ok(_)) => Ok(None),
        Some(Err(e)) => exc("kiln_host.Unsupported", e),
        None => Ok(None),
    }
}

#[optimize(size)]
fn key<'a>(d: &'a [(PyVal, PyVal)], k: &str) -> R<&'a PyVal> {
    dict_get_str(d, k).map_or_else(|| exc("KeyError", kiln_py::repr_str(k)), Ok)
}

#[optimize(size)]
fn opt_key(d: &[(PyVal, PyVal)], k: &str) -> PyVal {
    dict_get_str(d, k).cloned().unwrap_or(PyVal::None)
}

#[optimize(size)]
fn list_of(v: &PyVal) -> R<PyVal> {
    Ok(PyVal::List(seq(v)?.to_vec()))
}

// Ad5xResume.snapshot
#[optimize(size)]
pub fn snapshot(h: &mut Host, eventtime: f64) -> R<Option<PyVal>> {
    let path = match h.vsd.as_ref().and_then(|v| v.current_file.as_ref()) {
        Some(f) if !f.name.is_empty() => f.name.clone(),
        _ => return Ok(None),
    };
    let gm = status(h, "gcode_move", eventtime)?.unwrap();
    let th = status(h, "toolhead", eventtime)?.unwrap();
    let mut heaters = Vec::new();
    for name in ["extruder", "heater_bed"] {
        if h.printer.has_object(name)
            && let Some(d) = status(h, name, eventtime)?
        {
            heaters.push((PyVal::str(name), key(&d, "target")?.clone()));
        }
    }
    let mut pa = PyVal::None;
    if h.printer.has_object("extruder")
        && let Some(es) = status(h, "extruder", eventtime)?
    {
        pa = PyVal::List(vec![opt_key(&es, "pressure_advance"), opt_key(&es, "smooth_time")]);
    }
    let fan_name = ["fan_generic fanM106", "fan"].into_iter().find(|n| h.printer.has_object(n));
    let mut mesh = PyVal::None;
    if let Some(bmr) = h.pkg_m2.mesh.clone() {
        let bm = bmr.borrow();
        if let Some(zm) = &bm.z_mesh {
            let pn = match bm.get_status() {
                PyVal::Dict(d) => opt_key(&d, "profile_name"),
                _ => PyVal::None,
            };
            let name = if truthy(&pn) { pn } else { PyVal::str("resume") };
            mesh = PyVal::dict(vec![
                ("name", name),
                ("params", zm.params.to_pyval()),
                ("points", super::bed_mesh::matrix_pyval(&zm.get_probed_matrix())),
            ]);
        }
    }
    let mut ifs_st = PyVal::None;
    if h.pkg_i.ifs.is_some() {
        let s = status(h, "ifs", eventtime)?.unwrap();
        let tm = key(&s, "tool_map")?.clone();
        // every tool: range(len(s['tool_map']))
        let n = match &tm {
            PyVal::Dict(d) => d.len(),
            _ => 0,
        };
        let mut tools = Vec::new();
        for t in 0..n {
            tools.push(getk(&tm, &t.to_string())?.clone());
        }
        let channel = super::ifs::state::ifs(h).channel;
        ifs_st = PyVal::dict(vec![("channel", PyVal::Int(channel as i128)), ("tool_map", PyVal::List(tools))]);
    }
    let pos = h.mh.th.get_position();
    let axis_max = seq(key(&th, "axis_maximum")?)?.iter().take(3).cloned().collect();
    let fan = match fan_name {
        Some(n) => key(&status(h, n, eventtime)?.unwrap(), "speed")?.clone(),
        None => PyVal::Float(0.),
    };
    let vsd_pos = h.vsd.as_ref().unwrap().file_position;
    let time = crate::live::replay::wall_time().unwrap_or_else(super::ad5x_soak::wall_now);
    Ok(Some(PyVal::dict(vec![
        ("format", PyVal::Int(FORMAT)),
        ("time", PyVal::Float(time)),
        ("file", PyVal::Str(path)),
        ("position", PyVal::Int(vsd_pos)),
        ("gcode_position", list_of(key(&gm, "gcode_position")?)?),
        // dict(gm['axis_map']) if 'axis_map' in gm else None
        ("axis_map", opt_key(&gm, "axis_map")),
        ("homing_origin", list_of(key(&gm, "homing_origin")?)?),
        ("absolute_coordinates", key(&gm, "absolute_coordinates")?.clone()),
        ("absolute_extrude", key(&gm, "absolute_extrude")?.clone()),
        ("speed_factor", key(&gm, "speed_factor")?.clone()),
        ("extrude_factor", key(&gm, "extrude_factor")?.clone()),
        ("speed", key(&gm, "speed")?.clone()),
        ("toolhead_position", PyVal::floats(&pos[..3])),
        ("axis_maximum", PyVal::List(axis_max)),
        (
            "velocity",
            PyVal::List(vec![
                key(&th, "max_velocity")?.clone(),
                key(&th, "max_accel")?.clone(),
                key(&th, "square_corner_velocity")?.clone(),
                opt_key(&th, "minimum_cruise_ratio"),
            ]),
        ),
        ("heaters", PyVal::Dict(heaters)),
        ("pressure_advance", pa),
        ("fan", fan),
        ("mesh", mesh),
        ("ifs", ifs_st),
    ])))
}

// Ad5xResume.get_status
#[optimize(size)]
pub fn get_status(r: &Ad5xResume) -> R<PyVal> {
    Ok(match &r.saved {
        None => PyVal::dict(vec![
            ("available", PyVal::Bool(false)),
            ("file", PyVal::str("")),
            ("z", PyVal::Float(0.)),
            ("time", PyVal::Float(0.)),
        ]),
        Some(s) => PyVal::dict(vec![
            ("available", PyVal::Bool(true)),
            ("file", PyVal::Str(basename(getk(s, "file")?)?)),
            ("z", idx(getk(s, "gcode_position")?, 2)?.clone()),
            ("time", getk(s, "time")?.clone()),
        ]),
    })
}

// ---- resuming ----

// Ad5xResume.resume_script: the G-code that continues saved state st
#[optimize(size)]
pub fn resume_script(h: &mut Host, st: &PyVal, sd_path: &str) -> R<Vec<String>> {
    let (lift_cfg, prime) = {
        let r = rs(h);
        (r.lift, r.prime)
    };
    let f = |v: &PyVal| pct_f(v, 4);
    let tp = unpack(getk(st, "toolhead_position")?, 3)?;
    let (tx, ty, tz) = (&tp[0], &tp[1], &tp[2]);
    // gx, gy, gz = st['gcode_position'][:3]
    let gpv = getk(st, "gcode_position")?;
    let gp = unpack(&PyVal::List(seq(gpv)?.iter().take(3).cloned().collect()), 3)?.to_vec();
    let (gx, gy, gz) = (&gp[0], &gp[1], &gp[2]);
    // ge = st['gcode_position'][e_index(st)]
    let ge = match e_index(st)? {
        PyVal::Int(i) if i >= 0 => idx(gpv, usize::try_from(i).unwrap_or(usize::MAX))?.clone(),
        _ => return exc("kiln_host.Unsupported", "a saved axis_map E that isn't an int >= 0"),
    };
    let ge = &ge;
    let ho = getk(st, "homing_origin")?;
    let ho = seq(ho)?;
    let ho = unpack(&PyVal::List(ho.iter().take(3).cloned().collect()), 3)?.to_vec();
    let (ox, oy, oz) = (&ho[0], &ho[1], &ho[2]);
    let mut maxz = idx(getk(st, "axis_maximum")?, 2)?.clone();
    // The lower of the saved and this config's top of Z (Kiln v1.1.1):
    // min(maxz, toolhead's axis_maximum[2]), the config's when it is less
    // (ad5x_envelope leaves the Z maximum the kinematics')
    let th_z = h.mh.th.kin.axes_max()[2];
    if maxz.num_for_cmp().is_some_and(|m| th_z < m) {
        maxz = PyVal::Float(th_z);
    }
    // max(0., min(self.lift, maxz - tz - 1.))
    let room = num(&PyVal::Float(num(&maxz, "-")? - num(tz, "-")?), "-")? - 1.;
    let lift = py::max2(0., py::min2(lift_cfg, room));
    let zero = PyVal::Float(0.);
    let heaters = getk(st, "heaters")?;
    let bed = get_or(heaters, "heater_bed", &zero)?.clone();
    let nozzle = get_or(heaters, "extruder", &zero)?.clone();
    let mut out: Vec<String> = Vec::new();
    if truthy(&bed) {
        out.push(format!("M190 S{}", f(&bed)?));
    }
    // Z where the print stopped (bed mesh included), X/Y as they were
    out.push(format!("SET_KINEMATIC_POSITION X={} Y={} Z={}", f(tx)?, f(ty)?, f(tz)?));
    out.push("G90".into());
    out.push(format!("G1 Z{} F600", f4(num(tz, "+")? + lift)));
    // Back off a pressed Y endstop here (_HOME_ZXY would set Z to 0)
    for l in ["QUERY_ENDSTOPS", "_KILN_RESUME_Y_BACKOFF", "G28 X", "G28 Y"] {
        out.push(l.into());
    }
    let none = PyVal::None;
    let mesh = get_or(st, "mesh", &none)?;
    out.push(if truthy(mesh) { "_KILN_RESUME_MESH" } else { "BED_MESH_CLEAR" }.into());
    // Klipper's own (ad5x.cfg's wrapper renames it): the print's live
    // offset back, not saved as the print Z offset (Kiln rc5)
    out.push(format!("_SET_GCODE_OFFSET X={} Y={} Z={}", f(ox)?, f(oy)?, f(oz)?));
    let v = getk(st, "velocity")?;
    let mut lim = format!("SET_VELOCITY_LIMIT VELOCITY={} ACCEL={} SQUARE_CORNER_VELOCITY={}", f(idx(v, 0)?)?, f(idx(v, 1)?)?, f(idx(v, 2)?)?);
    let v3 = idx(v, 3)?;
    if !matches!(v3, PyVal::None) {
        lim.push_str(&format!(" MINIMUM_CRUISE_RATIO={}", f(v3)?));
    }
    out.push(lim);
    let pa = get_or(st, "pressure_advance", &none)?;
    if truthy(pa) && !matches!(idx(pa, 0)?, PyVal::None) {
        out.push(format!("SET_PRESSURE_ADVANCE ADVANCE={} SMOOTH_TIME={}", f(idx(pa, 0)?)?, f(idx(pa, 1)?)?));
    }
    let ifs = get_or(st, "ifs", &none)?;
    // Saved with Kiln's IFS module, resumed with it off: no IFS_SET_CHANNEL
    if truthy(ifs) && h.pkg_i.ifs.is_some() {
        out.push(format!("IFS_SET_CHANNEL CHANNEL={}", pct_d(getk(ifs, "channel")?)?));
    }
    if truthy(&nozzle) {
        out.push(format!("M109 S{}", f(&nozzle)?));
    }
    // Above the resume point, prime, then down onto it
    out.push("G90".into());
    out.push(format!("G1 X{} Y{} F6000", f(gx)?, f(gy)?));
    out.push("M83".into());
    out.push(format!("G1 E{} F300", f4(prime)));
    out.push(format!("G1 Z{} F600", f(gz)?));
    if truthy(getk(st, "absolute_extrude")?) {
        out.push("M82".into());
        out.push(format!("G92 E{}", f(ge)?));
    } else {
        out.push("M83".into());
    }
    if !truthy(getk(st, "absolute_coordinates")?) {
        out.push("G91".into());
    }
    out.push(format!("M220 S{}", f4(num(getk(st, "speed_factor")?, "*")? * 100.)));
    out.push(format!("M221 S{}", f4(num(getk(st, "extrude_factor")?, "*")? * 100.)));
    // "%d" % round(fan * 255.)
    let fan = (num(getk(st, "fan")?, "*")? * 255.).round_ties_even();
    out.push(format!("M106 S{}", pct_d(&PyVal::Float(fan))?));
    out.push(format!("G1 F{}", f4(num(getk(st, "speed")?, "*")? * 60.)));
    let rel = relpath(as_str(getk(st, "file")?)?, sd_path);
    // (M23 only finds files at the top of the gcodes folder)
    out.push(format!("_KILN_RESUME_SELECT FILE=\"{rel}\""));
    out.push(format!("M26 S{}", pct_d(getk(st, "position")?)?));
    out.push("M24".into());
    // The nozzle-hit guard plugin watches the rest of the print as it did
    // before the power cut (PRINT_START armed it, and isn't run again):
    // armed once M24 has the file running (plugin API 1.19)
    if super::ad5x_nozzle_guard::loaded_and_enabled(h) {
        out.push("NOZZLE_GUARD ARM=1".into());
    }
    Ok(out)
}

#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    h.pkg_r.resume.as_ref()?;
    Some(match name {
        "RESUME_INTERRUPTED" => cmd_resume(h, gcmd),
        "CLEAR_INTERRUPTED" => {
            remove(h);
            h.respond_info("Interrupted print forgotten", true);
            Ok(())
        }
        "_KILN_RESUME_SELECT" => cmd_select(h, gcmd),
        "_KILN_RESUME_MESH" => restore_mesh(h),
        "_KILN_RESUME_Y_BACKOFF" => cmd_backoff(h),
        _ => return None,
    })
}

// Ad5xResume.cmd_RESUME_INTERRUPTED
#[optimize(size)]
fn cmd_resume(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let st = match rs(h).saved.clone() {
        Some(s) => Some(s),
        None => load_state(h, false).map_err(cmd_exc)?,
    };
    let Some(st) = st else {
        return Err(cerr("RESUME_INTERRUPTED: no interrupted print"));
    };
    let now = h.monotonic();
    let state = ps_state(h, now);
    if state == "printing" || state == "paused" {
        return Err(cerr("RESUME_INTERRUPTED: a print is running"));
    }
    if h.pkg_i.ifs.as_ref().is_some_and(|i| i.tube_blocked) {
        return Err(cerr(
            "RESUME_INTERRUPTED: filament sits in the IFS tube above the toolhead sensor: IFS_FIND_HEAD_SLOT SLOT=n (the slot it is from) pulls it back, or IFS_SET_CHANNEL CHANNEL=0 once it is pulled out by hand; then resume",
        ));
    }
    let file = getk(&st, "file").map_err(cmd_exc)?.clone();
    let fname = as_str(&file).map_err(cmd_exc)?.to_string();
    let md = std::fs::metadata(&fname).ok().filter(|m| m.is_file());
    let position = getk(&st, "position").map_err(cmd_exc)?;
    let gone = match md {
        None => true,
        // os.path.getsize(file) < st['position']
        Some(m) => match position {
            PyVal::Int(i) => (m.len() as i128) < *i,
            PyVal::Bool(b) => (m.len() as i128) < *b as i128,
            PyVal::Float(f) => (m.len() as f64) < *f,
            PyVal::BigInt(d) => !d.starts_with('-'),
            v => return Err(internal(format!("TypeError: '<' not supported between instances of 'int' and '{}'", tname(v)))),
        },
    };
    if gone {
        return Err(cerr(format!("RESUME_INTERRUPTED: {fname} is gone or changed")));
    }
    let base = basename(&file).map_err(cmd_exc)?;
    let z = pct_f(idx(getk(&st, "gcode_position").map_err(cmd_exc)?, 2).map_err(cmd_exc)?, 2).map_err(cmd_exc)?;
    if gcmd.get_int("CONFIRM", Some(Some(0)), Check::NONE)?.unwrap() == 0 {
        let b = pct_d(position).map_err(cmd_exc)?;
        h.respond_info(
            &format!(
                "RESUME_INTERRUPTED: {base} at Z {z}, byte {b}. The bed must not have moved and the nozzle must still be over the print. RESUME_INTERRUPTED CONFIRM=1 to continue."
            ),
            true,
        );
        return Ok(());
    }
    rs(h).pending = Some(st.clone());
    let sd = h.vsd.as_ref().map(|v| v.sdcard_dirname.clone()).unwrap_or_default();
    let script = resume_script(h, &st, &sd).map_err(cmd_exc)?.join("\n");
    log::info(&format!("ad5x_resume: {script}"));
    h.respond_info(&format!("Resuming {base} from Z {z}"), true);
    h.run_script_from_command(&script)
}

/// A ZMesh's params from the saved dict (ZMesh(params, name) reads them)
#[optimize(size)]
fn mesh_params(v: &PyVal) -> R<super::bed_mesh::MeshParams> {
    let PyVal::Dict(d) = v else { return exc("kiln_host.Unsupported", "the saved mesh params are not a dict") };
    let keys: Vec<String> = d.iter().map(|(k, _)| pyval::str_of(k)).collect();
    let order = if keys.iter().map(String::as_str).eq(super::bed_mesh::CALIBRATE_KEYS.iter().copied()) {
        super::bed_mesh::CALIBRATE_KEYS
    } else if keys.iter().map(String::as_str).eq(super::bed_mesh::PROFILE_KEYS.iter().copied()) {
        super::bed_mesh::PROFILE_KEYS
    } else {
        return exc("kiln_host.Unsupported", "saved mesh params in another order");
    };
    let fl = |k: &str| -> R<f64> {
        match key(d, k)? {
            PyVal::Float(f) => Ok(*f),
            PyVal::Int(i) => Ok(*i as f64),
            _ => exc("kiln_host.Unsupported", format!("a saved mesh param {k} of another type")),
        }
    };
    let it = |k: &str| -> R<i64> {
        match key(d, k)? {
            PyVal::Int(i) => Ok(*i as i64),
            _ => exc("kiln_host.Unsupported", format!("a saved mesh param {k} of another type")),
        }
    };
    let algo = match key(d, "algo")? {
        PyVal::Str(s) => s.clone(),
        _ => return exc("kiln_host.Unsupported", "a saved mesh algo of another type"),
    };
    Ok(super::bed_mesh::MeshParams {
        min_x: fl("min_x")?,
        max_x: fl("max_x")?,
        min_y: fl("min_y")?,
        max_y: fl("max_y")?,
        x_count: it("x_count")?,
        y_count: it("y_count")?,
        mesh_x_pps: it("mesh_x_pps")?,
        mesh_y_pps: it("mesh_y_pps")?,
        algo,
        tension: fl("tension")?,
        keys: order,
    })
}

// Ad5xResume.restore_mesh (_KILN_RESUME_MESH): a mesh ZMesh can't
// rebuild stops the resume script with a G-code error (Kiln d8036831)
#[optimize(size)]
fn restore_mesh(h: &mut Host) -> CResult {
    let Some(st) = rs(h).pending.clone() else { return Ok(()) };
    let none = PyVal::None;
    let mesh = get_or(&st, "mesh", &none).map_err(cmd_exc)?.clone();
    if !truthy(&mesh) {
        return Ok(());
    }
    let zm = match rebuild_mesh(&mesh) {
        Ok(zm) => zm,
        Err(e) if gcode::is_internal(&e) => {
            let text = &e.0[gcode::INTERNAL.len()..];
            if text.starts_with(pyval::UNSUPPORTED) {
                return Err(e);
            }
            // str(e): the text after the exception's type
            let m = text.split_once(": ").map_or("", |(_, m)| m);
            return Err(cerr(format!("RESUME_INTERRUPTED: can't rebuild the saved bed mesh: {m}")));
        }
        Err(e) => return Err(e),
    };
    h.bed_mesh_set_mesh(Some(zm))
}

// restore_mesh's bed_mesh.ZMesh(params, name) and build_mesh(points); a
// Python exception as an internal error
#[optimize(size)]
fn rebuild_mesh(mesh: &PyVal) -> Result<super::bed_mesh::ZMesh, CommandError> {
    let params = getk(mesh, "params").map_err(cmd_exc)?;
    // ZMesh.__init__ reads these first, in this order: a missing one is
    // its KeyError
    for k in ["min_x", "max_x", "min_y", "max_y", "algo", "mesh_x_pps", "mesh_y_pps", "x_count", "y_count"] {
        getk(params, k).map_err(cmd_exc)?;
    }
    let params = mesh_params(params).map_err(cmd_exc)?;
    let name = match getk(mesh, "name").map_err(cmd_exc)? {
        PyVal::Str(s) => s.clone(),
        _ => return Err(internal("kiln_host.Unsupported: a saved mesh name that isn't a str")),
    };
    let mut rows = Vec::new();
    for r in seq(getk(mesh, "points").map_err(cmd_exc)?).map_err(cmd_exc)? {
        let mut row = Vec::new();
        for z in seq(r).map_err(cmd_exc)? {
            row.push(num(z, "+").map_err(cmd_exc)?);
        }
        rows.push(row);
    }
    let mut zm = super::bed_mesh::ZMesh::new(&params, &name)?;
    zm.build_mesh(super::bed_mesh::ZMatrix { rows, tuples: false })?;
    Ok(zm)
}

// load_config's backoff (_KILN_RESUME_Y_BACKOFF): Klipper names the Y
// endstop after its rail, "stepper_y" (issue #114); "y" is still accepted
#[optimize(size)]
fn cmd_backoff(h: &mut Host) -> CResult {
    let pressed = h
        .pkg_m1
        .query_endstops
        .as_ref()
        .map(|q| q.last_state.iter().filter(|(n, _)| n == "stepper_y" || n == "y").any(|(_, v)| *v != 0))
        .unwrap_or(false);
    if pressed {
        h.run_script_from_command("G91\nG1 Y-20 F600\nG90")?;
    }
    Ok(())
}

// load_config's select (_KILN_RESUME_SELECT)
#[optimize(size)]
fn cmd_select(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    h.sd_reset_file();
    let file = gcmd.get("FILE", None)?.unwrap();
    h.sd_load_file(&file, true)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[optimize(size)]
    fn paths_as_posixpath() {
        // CPython's posixpath.relpath / normpath
        for (p, s, want) in [
            ("/a/b/c.gcode", "/a/x", "../b/c.gcode"),
            ("/home/k/g/s/x.g", "/home/k/g", "s/x.g"),
            ("/home/k/g/x.g", "/home/k/g/", "x.g"),
            ("/x.g", "/", "x.g"),
            ("/a/./b/../c", "/a", "c"),
            ("/a", "/a", "."),
            ("//a/b", "/a", "b"),
            ("/a/b", "//a", "b"),
        ] {
            assert_eq!(relpath(p, s), want, "relpath({p:?}, {s:?})");
        }
        for (p, want) in [("", "."), ("/", "/"), ("//", "//"), ("///a//b/", "/a/b"), ("a/../../b", "../b"), ("/../a", "/a"), ("./", "."), ("a/./b/.", "a/b")] {
            assert_eq!(kiln_config::pyos::normpath(p), want, "normpath({p:?})");
        }
        assert_eq!(basename(&PyVal::str("/a/b/c.gcode")).unwrap(), "c.gcode");
        assert_eq!(basename(&PyVal::Int(5)).unwrap_err().text(), "TypeError: expected str, bytes or os.PathLike object, not int");
    }

    #[test]
    #[optimize(size)]
    fn check_state_as_cpython() {
        // tools/edge-oracle/kiln/r_resume_cases.py: CPython's check_state
        let cases = pyval::json_loads(include_str!("ad5x_resume_cases.json")).unwrap();
        let PyVal::List(cases) = cases else { panic!("cases") };
        assert_eq!(cases.len(), 114);
        for c in &cases {
            let PyVal::Dict(d) = c else { panic!("case") };
            let text = match dict_get_str(d, "state") {
                Some(PyVal::Str(t)) => t.clone(),
                _ => panic!("state"),
            };
            let st = pyval::json_loads(&text).unwrap();
            let got = match check_state(&st) {
                Ok(Some(w)) => (PyVal::Str(w), PyVal::None),
                Ok(None) => (PyVal::None, PyVal::None),
                Err(e) => (PyVal::None, PyVal::Str(e.text())),
            };
            let want = (dict_get_str(d, "why").unwrap().clone(), dict_get_str(d, "exc").unwrap().clone());
            assert!(got.0.py_eq(&want.0) && got.1.py_eq(&want.1), "{text}: {got:?} != {want:?}");
        }
    }

    #[test]
    #[optimize(size)]
    fn extra_axes_as_test_ad5x_resume() {
        // tools/test_ad5x_resume.py (Kiln 05b05fd4): Klipper v0.14's extra
        // axes (manual_stepper GCODE_AXIS) and states without axis_map
        let good = pyval::json_loads(include_str!("../../../../data/kiln-fs/r-resume/pd/print_resume.json")).unwrap();
        let with = |kv: &[(&str, &str)]| {
            let PyVal::Dict(mut d) = good.clone() else { panic!("state") };
            for (k, v) in kv {
                let v = pyval::json_loads(v).unwrap();
                match d.iter_mut().find(|(n, _)| n.py_eq(&PyVal::str(k))) {
                    Some(e) => e.1 = v,
                    None => d.push((PyVal::str(k), v)),
                }
            }
            PyVal::Dict(d)
        };
        let am5 = r#"{"X": 0, "Y": 1, "Z": 2, "A": 3, "E": 4}"#;
        // passes, E by axis_map / index 3
        for (st, e) in [
            (with(&[("gcode_position", "[100.0, 100.0, 3.2, 77.0, 412.5]"), ("axis_map", am5)]), 4),
            (good.clone(), 3),
            (with(&[("axis_map", "null")]), 3),
            (with(&[("axis_map", r#"{"X": 0, "Y": 1, "Z": 2, "E": 3}"#)]), 3),
        ] {
            assert_eq!(check_state(&st).unwrap(), None, "{st:?}");
            assert!(e_index(&st).unwrap().py_eq(&PyVal::Int(e)));
        }
        // refused
        for (kv, why) in [
            (vec![("gcode_position", "[1.0, 2.0, 3.0]")], "no gcode_position"),
            (vec![("axis_map", r#"{"X": 0, "Y": 1, "Z": 2, "E": 4}"#)], "no gcode_position E"),
            (vec![("axis_map", r#""XYZE""#)], "bad axis_map"),
            (vec![("gcode_position", r#"[1.0, 2.0, 3.0, 4.0, "e"]"#), ("axis_map", am5)], "no gcode_position E"),
        ] {
            assert_eq!(check_state(&with(&kv)).unwrap().as_deref(), Some(why), "{kv:?}");
        }
    }

    #[test]
    #[optimize(size)]
    fn python_errors_of_the_state() {
        let st = pyval::json_loads(r#"{"a": [1, 2], "f": 1.5, "s": "x", "n": null}"#).unwrap();
        assert_eq!(getk(&st, "b").unwrap_err().text(), "KeyError: 'b'");
        assert_eq!(getk(getk(&st, "a").unwrap(), "x").unwrap_err().text(), "TypeError: list indices must be integers or slices, not str");
        assert_eq!(idx(getk(&st, "a").unwrap(), 2).unwrap_err().text(), "IndexError: list index out of range");
        assert_eq!(unpack(getk(&st, "a").unwrap(), 3).unwrap_err().text(), "ValueError: not enough values to unpack (expected 3, got 2)");
        assert_eq!(unpack(getk(&st, "f").unwrap(), 3).unwrap_err().text(), "TypeError: cannot unpack non-iterable float object");
        assert_eq!(get_or(getk(&st, "a").unwrap(), "x", &PyVal::None).unwrap_err().text(), "AttributeError: 'list' object has no attribute 'get'");
        assert_eq!(pct_f(getk(&st, "s").unwrap(), 2).unwrap_err().text(), "TypeError: must be real number, not str");
        assert_eq!(pct_d(getk(&st, "n").unwrap()).unwrap_err().text(), "TypeError: %d format: a real number is required, not NoneType");
        assert_eq!(pct_d(&PyVal::Float(2.9)).unwrap(), "2");
        assert_eq!(pct_d(&PyVal::Bool(true)).unwrap(), "1");
        assert_eq!(pct_f(&PyVal::Bool(true), 4).unwrap(), "1.0000");
        assert_eq!(num(getk(&st, "s").unwrap(), "*").unwrap_err().text(), "TypeError: can't multiply sequence by non-int of type 'float'");
        assert_eq!(num(getk(&st, "n").unwrap(), "-").unwrap_err().text(), "TypeError: unsupported operand type(s) for -: 'NoneType' and 'float'");
        // st.get('format') == FORMAT: 1, 1.0 and True are equal in Python
        for f in [PyVal::Int(1), PyVal::Float(1.), PyVal::Bool(true)] {
            assert!(f.py_eq(&PyVal::Int(FORMAT)));
        }
        assert!(!PyVal::str("1").py_eq(&PyVal::Int(FORMAT)));
        assert!(!truthy(&PyVal::str("")) && truthy(&PyVal::Float(f64::NAN)) && !truthy(&PyVal::List(vec![])));
    }

    // ---- the writer thread (Kiln resume-nonblock) ----

    #[optimize(size)]
    fn tmpdir(name: &str) -> String {
        let d = std::env::temp_dir().join(format!("kiln-resume-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d.to_str().unwrap().to_string()
    }

    #[optimize(size)]
    fn state(n: i128) -> PyVal {
        PyVal::dict(vec![("format", PyVal::Int(FORMAT)), ("position", PyVal::Int(n)), ("time", PyVal::Float(0.25))])
    }

    #[optimize(size)]
    fn renamed(w: &Writer) -> u32 {
        w.shared.0.lock().unwrap().renamed
    }

    struct Ctx {
        reactor: kiln_reactor::Reactor<Ctx>,
        writer: Writer,
        path: String,
        /// how long submit() held the tick, when the next timer ran
        submit_took: f64,
        next_at: f64,
        /// the writer's log lines, as the reactor got them
        logged: Vec<(u8, String)>,
    }

    impl kiln_reactor::Root for Ctx {
        #[optimize(size)]
        fn reactor(&self) -> &kiln_reactor::Reactor<Ctx> {
            &self.reactor
        }
    }

    // A write that takes 0.8 s (the eMMC fsync of the user's log) doesn't
    // hold the reactor: the tick returns at once and a timer due 50 ms
    // later runs on time; the slow write's warning comes through the
    // reactor's async callback; the file is the state's json.dumps
    #[test]
    #[optimize(size)]
    fn slow_write_does_not_block_the_reactor() {
        let dir = tmpdir("slow");
        let path = format!("{dir}/print_resume.json");
        let reactor = kiln_reactor::Reactor::new(kiln_reactor::Clock::Live);
        let ah = reactor.async_handle();
        let rep: Report = std::sync::Arc::new(move |level, text| {
            ah.register_async_callback(
                "ad5x_resume",
                move |c: &mut Ctx, _| {
                    c.logged.push((level, text));
                    c.reactor.end();
                },
                NOW,
            )
        });
        let mut c = Ctx {
            reactor,
            writer: Writer { delay: 0.8, report: Some(rep), ..Writer::default() },
            path: path.clone(),
            submit_took: f64::NAN,
            next_at: f64::NAN,
            logged: Vec::new(),
        };
        let t0 = c.reactor.monotonic();
        c.reactor.register_timer(
            "_tick",
            Rc::new(|c: &mut Ctx, _| {
                let t = std::time::Instant::now();
                let p = c.path.clone();
                c.writer.submit(p, state(7));
                c.submit_took = t.elapsed().as_secs_f64();
                NEVER
            }),
            NOW,
        );
        c.reactor.register_timer(
            "next",
            Rc::new(|c: &mut Ctx, _| {
                c.next_at = c.reactor.monotonic();
                NEVER
            }),
            t0 + 0.05,
        );
        // (no warning through the reactor: the test ends, failing)
        c.reactor.register_timer(
            "give_up",
            Rc::new(|c: &mut Ctx, _| {
                c.reactor.end();
                NEVER
            }),
            t0 + 3.,
        );
        kiln_reactor::Reactor::run(&mut c);
        let late = c.next_at - t0;
        assert!(c.submit_took < 0.05, "the tick waited {} s for the write", c.submit_took);
        assert!(late < 0.4, "the next timer ran {late} s after the start");
        assert_eq!(c.logged.len(), 1);
        assert_eq!(c.logged[0].0, log::WARNING);
        let want = format!("ad5x_resume: saving {path} took ");
        assert!(c.logged[0].1.starts_with(&want) && c.logged[0].1.ends_with(" s (slow storage; Klipper went on meanwhile)"), "{:?}", c.logged);
        assert!(c.writer.flush(5.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(7)).unwrap());
        assert!(!std::path::Path::new(&format!("{path}.tmp")).exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    // At most one write in flight; states queued meanwhile: only the newest
    #[test]
    #[optimize(size)]
    fn newest_state_wins() {
        let dir = tmpdir("newest");
        let path = format!("{dir}/s.json");
        let mut w = Writer { delay: 0.3, ..Writer::default() };
        w.submit(path.clone(), state(1));
        std::thread::sleep(std::time::Duration::from_millis(50));
        for n in 2..=5 {
            w.submit(path.clone(), state(n));
        }
        assert!(w.flush(5.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(5)).unwrap());
        assert_eq!(renamed(&w), 2, "1 in flight, then 5");
        let _ = std::fs::remove_dir_all(&dir);
    }

    // A remove (print end, CLEAR_INTERRUPTED) while an older state is being
    // written or waits: the file stays removed; a later state is written
    #[test]
    #[optimize(size)]
    fn remove_beats_a_late_write() {
        let dir = tmpdir("remove");
        let path = format!("{dir}/s.json");
        std::fs::write(&path, "old").unwrap();
        let mut w = Writer { delay: 0.3, ..Writer::default() };
        w.submit(path.clone(), state(1));
        std::thread::sleep(std::time::Duration::from_millis(50));
        w.submit(path.clone(), state(2));
        // Ad5xResume._remove's order
        w.clear();
        let _ = std::fs::remove_file(&path);
        assert!(!std::path::Path::new(&path).exists());
        assert!(w.flush(5.));
        assert!(!std::path::Path::new(&path).exists(), "an older state came back after the remove");
        assert!(!std::path::Path::new(&format!("{path}.tmp")).exists());
        assert_eq!(renamed(&w), 0);
        w.submit(path.clone(), state(3));
        assert!(w.flush(5.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(3)).unwrap());
        let _ = std::fs::remove_dir_all(&dir);
    }

    // StateWriter: a write that fails (OSError) is logged ("can't save",
    // INFO) and the writer goes on: the next state is written
    #[test]
    #[optimize(size)]
    fn failed_write_logged_next_written() {
        let dir = tmpdir("failed");
        let path = format!("{dir}/sub/s.json");
        let logged = std::sync::Arc::new(std::sync::Mutex::new(Vec::new()));
        let l2 = logged.clone();
        let rep: Report = std::sync::Arc::new(move |level, text| l2.lock().unwrap().push((level, text)));
        let mut w = Writer { report: Some(rep), ..Writer::default() };
        w.submit(path.clone(), state(1));
        assert!(w.flush(5.));
        {
            let l = logged.lock().unwrap();
            assert_eq!(l.len(), 1, "{l:?}");
            assert_eq!(l[0].0, log::INFO);
            assert_eq!(l[0].1, format!("ad5x_resume: can't save {path}: [Errno 2] No such file or directory: '{path}.tmp'"));
        }
        assert!(!std::path::Path::new(&path).exists());
        std::fs::create_dir_all(format!("{dir}/sub")).unwrap();
        w.submit(path.clone(), state(2));
        assert!(w.flush(5.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(2)).unwrap());
        assert_eq!(logged.lock().unwrap().len(), 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    // klippy:disconnect: the write waiting is done before stop() returns,
    // later states are refused; a write past the timeout: false
    #[test]
    #[optimize(size)]
    fn stop_writes_what_is_due() {
        let dir = tmpdir("stop");
        let path = format!("{dir}/s.json");
        let mut w = Writer { delay: 0.2, ..Writer::default() };
        w.submit(path.clone(), state(1));
        w.submit(path.clone(), state(2));
        assert!(w.stop(&path));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(2)).unwrap());
        w.submit(path.clone(), state(3));
        assert!(w.flush(1.));
        assert_eq!(std::fs::read_to_string(&path).unwrap(), pyval::json_dumps(&state(2)).unwrap());
        let mut w = Writer { delay: 0.5, ..Writer::default() };
        w.submit(path.clone(), state(4));
        assert!(!w.flush(0.1));
        assert!(w.flush(5.));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
