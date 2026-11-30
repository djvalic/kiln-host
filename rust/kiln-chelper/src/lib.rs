//! Klipper's chelper C (motion part) for the Rust host, port plan stage 2:
//! "first keep chelper C and call it through FFI".
//!
//! Built by build.rs from the pinned Klipper files (vendor/klipper) with klippy's own
//! flags; [`ffi`] holds the raw declarations (chelper/__init__.py's cffi
//! defs), this module a thin safe wrapper:
//!
//! - [`TrapQ`]: owns a `struct trapq` (`trapq_free`).
//! - [`StepperKinematics`]: owns a `struct stepper_kinematics` (`free`, or
//!   `extruder_stepper_free` for the extruder) and keeps alive what the C
//!   side points at (its trapq, the input shaper's or dual carriage's
//!   original kinematics).
//! - [`SteppersyncMgr`]: owns the steppersync tree (`steppersyncmgr_free`
//!   frees every steppersync, syncemitter and stepcompress, as in klippy);
//!   [`StepperSync`], [`SyncEmitter`] and [`StepCompress`] are handles that
//!   borrow it. In this Klipper version a stepcompress belongs to its
//!   syncemitter (no `stepcompress_alloc`/`_free` in the API).
//!
//! - [`Trdispatch`] / [`TrdispatchMcu`]: trdispatch.c (homing's trigger
//!   sync across MCUs); a trdispatch_mcu's serialqueue is a
//!   [`TrdispatchSerial`] (fast readers, clock estimate, send_one).
//!
//! The serial side is not here: steppersync's batches go to a
//! [`MoveQueueSink`] (csrc/kiln_sq_shim.c), e.g. rust/kiln-serial's
//! `send_batch`, trdispatch's messages to a [`TrdispatchSerial`]. C
//! `errorf()` lines go to [`set_logger`].
//!
//! Not `Send`/`Sync`: like klippy, one thread drives it (chelper's own
//! step generation threads run only inside [`SteppersyncMgr::gen_steps`]).

pub mod ffi;
pub mod trace;

use std::cell::RefCell;
use std::ffi::{CStr, c_char, c_int, c_void};
use std::marker::PhantomData;
use std::ptr::{self, NonNull};
use std::rc::Rc;
use std::sync::{Once, RwLock};

/// Klipper commit of the checkout this was built from (its .kiln-stamp).
pub const KLIPPER_COMMIT: &str = env!("KILN_CHELPER_KLIPPER_COMMIT");
/// sha256 of Kiln's Klipper patches applied to that checkout.
pub const PATCHES_SHA256: &str = env!("KILN_CHELPER_PATCHES_SHA256");
/// Commit, patches, compiler, flags and sources of this build.
pub const BUILD_INFO: &str = include_str!(concat!(env!("OUT_DIR"), "/chelper-build.txt"));

// --- logging (pyhelper.c errorf -> python_logging_callback) ---------------

type Logger = Box<dyn Fn(&str) + Send + Sync>;
static LOGGER: RwLock<Option<Logger>> = RwLock::new(None);
static INIT: Once = Once::new();

/// Where chelper's `errorf()`/`report_errno()` lines go (klippy: the
/// `logging.error` of its cffi callback). Default: stderr, as C's
/// default_logger. Called from chelper's threads too.
pub fn set_logger(f: impl Fn(&str) + Send + Sync + 'static) {
    init();
    *LOGGER.write().unwrap() = Some(Box::new(f));
}

unsafe extern "C" fn log_cb(msg: *const c_char) {
    let s = unsafe { CStr::from_ptr(msg) }.to_string_lossy();
    match LOGGER.read().ok().as_deref() {
        Some(Some(f)) => f(&s),
        _ => eprintln!("{s}"),
    }
}

fn init() {
    INIT.call_once(|| unsafe { ffi::set_python_logging_callback(Some(log_cb)) });
}

/// `get_monotonic()`: CLOCK_MONOTONIC_RAW in seconds, as klippy's reactor.
pub fn monotonic() -> f64 {
    unsafe { ffi::get_monotonic() }
}

fn c(ch: char) -> c_char {
    ch as u8 as c_char
}

fn nn<T>(p: *mut T, what: &str) -> NonNull<T> {
    NonNull::new(p).unwrap_or_else(|| panic!("chelper: {what} returned NULL"))
}

// --- trapq ---------------------------------------------------------------

pub use ffi::pull_history_steps as HistorySteps;
pub use ffi::pull_move as PullMove;

pub struct TrapQ {
    ptr: NonNull<ffi::trapq>,
}

impl TrapQ {
    pub fn new() -> Rc<Self> {
        init();
        Rc::new(TrapQ { ptr: nn(unsafe { ffi::trapq_alloc() }, "trapq_alloc") })
    }
    pub fn as_ptr(&self) -> *mut ffi::trapq {
        self.ptr.as_ptr()
    }
    /// `trapq_append`; `start` and `axes_r` are x, y, z.
    #[allow(clippy::too_many_arguments)]
    pub fn append(&self, print_time: f64, accel_t: f64, cruise_t: f64, decel_t: f64,
                  start: [f64; 3], axes_r: [f64; 3], start_v: f64, cruise_v: f64, accel: f64) {
        trace::rec(|r| {
            r.tag('A').obj('q', self.as_ptr()).f(&[print_time, accel_t, cruise_t, decel_t])
                .f(&start).f(&axes_r).f(&[start_v, cruise_v, accel]);
        });
        unsafe {
            ffi::trapq_append(self.as_ptr(), print_time, accel_t, cruise_t, decel_t,
                              start[0], start[1], start[2], axes_r[0], axes_r[1], axes_r[2],
                              start_v, cruise_v, accel)
        }
    }
    pub fn finalize_moves(&self, print_time: f64, clear_history_time: f64) {
        trace::rec(|r| {
            r.tag('F').obj('q', self.as_ptr()).f(&[print_time, clear_history_time]);
        });
        unsafe { ffi::trapq_finalize_moves(self.as_ptr(), print_time, clear_history_time) }
    }
    pub fn set_position(&self, print_time: f64, pos: [f64; 3]) {
        trace::rec(|r| {
            r.tag('P').obj('q', self.as_ptr()).f(&[print_time]).f(&pos);
        });
        unsafe { ffi::trapq_set_position(self.as_ptr(), print_time, pos[0], pos[1], pos[2]) }
    }
    /// `trapq_extract_old`: up to `max` history moves in [start, end], newest first.
    pub fn extract_old(&self, max: usize, start_time: f64, end_time: f64) -> Vec<PullMove> {
        let mut v = vec![PullMove::default(); max];
        let n = unsafe {
            ffi::trapq_extract_old(self.as_ptr(), v.as_mut_ptr(), max as c_int, start_time, end_time)
        };
        v.truncate(n.max(0) as usize);
        v
    }
}

impl Drop for TrapQ {
    fn drop(&mut self) {
        unsafe { ffi::trapq_free(self.as_ptr()) }
    }
}

// --- stepper kinematics --------------------------------------------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SkKind {
    Cartesian, GenericCartesian, CoreXY, CoreXZ, Delta, Deltesian, Polar,
    RotaryDelta, Winch, Extruder, InputShaper, DualCarriage,
}

pub struct StepperKinematics {
    ptr: NonNull<ffi::stepper_kinematics>,
    kind: SkKind,
    trapq: RefCell<Option<Rc<TrapQ>>>,
    orig: RefCell<Option<Rc<StepperKinematics>>>,
}

/// A chelper call that returned a non-zero status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChelperError(pub i32);

fn check(ret: c_int) -> Result<(), ChelperError> {
    if ret == 0 { Ok(()) } else { Err(ChelperError(ret)) }
}

impl StepperKinematics {
    fn wrap(p: *mut ffi::stepper_kinematics, kind: SkKind) -> Rc<Self> {
        Rc::new(StepperKinematics {
            ptr: nn(p, "stepper kinematics alloc"), kind,
            trapq: RefCell::new(None), orig: RefCell::new(None),
        })
    }
    /// `cartesian_stepper_alloc('x'|'y'|'z')`
    pub fn cartesian(axis: char) -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::cartesian_stepper_alloc(c(axis)) }, SkKind::Cartesian)
    }
    pub fn generic_cartesian(a: [f64; 3]) -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::generic_cartesian_stepper_alloc(a[0], a[1], a[2]) },
                   SkKind::GenericCartesian)
    }
    /// `corexy_stepper_alloc('+'|'-')`: '+' is stepper_x (x+y), '-' stepper_y.
    pub fn corexy(kind: char) -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::corexy_stepper_alloc(c(kind)) }, SkKind::CoreXY)
    }
    pub fn corexz(kind: char) -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::corexz_stepper_alloc(c(kind)) }, SkKind::CoreXZ)
    }
    pub fn delta(arm2: f64, tower_x: f64, tower_y: f64) -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::delta_stepper_alloc(arm2, tower_x, tower_y) }, SkKind::Delta)
    }
    pub fn deltesian(arm2: f64, arm_x: f64) -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::deltesian_stepper_alloc(arm2, arm_x) }, SkKind::Deltesian)
    }
    pub fn polar(kind: char) -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::polar_stepper_alloc(c(kind)) }, SkKind::Polar)
    }
    pub fn rotary_delta(shoulder_radius: f64, shoulder_height: f64, angle: f64,
                        upper_arm: f64, lower_arm: f64) -> Rc<Self> {
        init();
        Self::wrap(unsafe {
            ffi::rotary_delta_stepper_alloc(shoulder_radius, shoulder_height, angle,
                                            upper_arm, lower_arm)
        }, SkKind::RotaryDelta)
    }
    pub fn winch(anchor: [f64; 3]) -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::winch_stepper_alloc(anchor[0], anchor[1], anchor[2]) },
                   SkKind::Winch)
    }
    pub fn extruder() -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::extruder_stepper_alloc() }, SkKind::Extruder)
    }
    pub fn input_shaper() -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::input_shaper_alloc() }, SkKind::InputShaper)
    }
    pub fn dual_carriage() -> Rc<Self> {
        init();
        Self::wrap(unsafe { ffi::dual_carriage_alloc() }, SkKind::DualCarriage)
    }

    pub fn as_ptr(&self) -> *mut ffi::stepper_kinematics {
        self.ptr.as_ptr()
    }
    pub fn kind(&self) -> SkKind {
        self.kind
    }
    /// `itersolve_set_trapq` (None: NULL, as klippy's `set_trapq(None)`).
    pub fn set_trapq(&self, tq: Option<Rc<TrapQ>>, step_dist: f64) {
        let p = tq.as_ref().map_or(ptr::null_mut(), |t| t.as_ptr());
        trace::rec(|r| {
            r.tag('Q').obj('k', self.as_ptr()).obj('q', p).f(&[step_dist]);
        });
        unsafe { ffi::itersolve_set_trapq(self.as_ptr(), p, step_dist) };
        *self.trapq.borrow_mut() = tq;
    }
    pub fn trapq(&self) -> Option<Rc<TrapQ>> {
        self.trapq.borrow().clone()
    }
    pub fn check_active(&self, flush_time: f64) -> f64 {
        unsafe { ffi::itersolve_check_active(self.as_ptr(), flush_time) }
    }
    pub fn is_active_axis(&self, axis: char) -> bool {
        unsafe { ffi::itersolve_is_active_axis(self.as_ptr(), c(axis)) != 0 }
    }
    pub fn calc_position_from_coord(&self, x: f64, y: f64, z: f64) -> f64 {
        unsafe { ffi::itersolve_calc_position_from_coord(self.as_ptr(), x, y, z) }
    }
    pub fn set_position(&self, x: f64, y: f64, z: f64) {
        trace::rec(|r| {
            r.tag('S').obj('k', self.as_ptr()).f(&[x, y, z]);
        });
        unsafe { ffi::itersolve_set_position(self.as_ptr(), x, y, z) }
    }
    pub fn commanded_pos(&self) -> f64 {
        unsafe { ffi::itersolve_get_commanded_pos(self.as_ptr()) }
    }
    pub fn gen_steps_pre_active(&self) -> f64 {
        unsafe { ffi::itersolve_get_gen_steps_pre_active(self.as_ptr()) }
    }
    pub fn gen_steps_post_active(&self) -> f64 {
        unsafe { ffi::itersolve_get_gen_steps_post_active(self.as_ptr()) }
    }
    pub fn generic_cartesian_set_coeffs(&self, a: [f64; 3]) {
        assert_eq!(self.kind, SkKind::GenericCartesian);
        unsafe { ffi::generic_cartesian_stepper_set_coeffs(self.as_ptr(), a[0], a[1], a[2]) }
    }
    /// `extruder_set_pressure_advance`
    pub fn set_pressure_advance(&self, print_time: f64, pressure_advance: f64, smooth_time: f64) {
        assert_eq!(self.kind, SkKind::Extruder);
        trace::rec(|r| {
            r.tag('E').obj('k', self.as_ptr()).f(&[print_time, pressure_advance, smooth_time]);
        });
        unsafe {
            ffi::extruder_set_pressure_advance(self.as_ptr(), print_time, pressure_advance,
                                               smooth_time)
        }
    }
    /// `input_shaper_set_sk`: shape `orig` (kept alive by this one).
    pub fn input_shaper_set_sk(&self, orig: Rc<StepperKinematics>) -> Result<(), ChelperError> {
        assert_eq!(self.kind, SkKind::InputShaper);
        check(unsafe { ffi::input_shaper_set_sk(self.as_ptr(), orig.as_ptr()) })?;
        *self.orig.borrow_mut() = Some(orig);
        Ok(())
    }
    /// `input_shaper_set_shaper_params(axis, n, A, T)`
    pub fn input_shaper_set_params(&self, axis: char, a: &[f64], t: &[f64]) -> Result<(), ChelperError> {
        assert_eq!(self.kind, SkKind::InputShaper);
        assert_eq!(a.len(), t.len());
        trace::rec(|r| {
            r.tag('I').obj('k', self.as_ptr()).word(&axis.to_string()).word(&a.len().to_string())
                .f(a).f(t);
        });
        let (mut a, mut t) = (a.to_vec(), t.to_vec());
        check(unsafe {
            ffi::input_shaper_set_shaper_params(self.as_ptr(), c(axis), a.len() as c_int,
                                                a.as_mut_ptr(), t.as_mut_ptr())
        })
    }
    pub fn input_shaper_update_sk(&self) {
        assert_eq!(self.kind, SkKind::InputShaper);
        unsafe { ffi::input_shaper_update_sk(self.as_ptr()) }
    }
    pub fn dual_carriage_set_sk(&self, orig: Rc<StepperKinematics>) {
        assert_eq!(self.kind, SkKind::DualCarriage);
        unsafe { ffi::dual_carriage_set_sk(self.as_ptr(), orig.as_ptr()) };
        *self.orig.borrow_mut() = Some(orig);
    }
    pub fn dual_carriage_set_transform(&self, axis: char, scale: f64, offs: f64) -> Result<(), ChelperError> {
        assert_eq!(self.kind, SkKind::DualCarriage);
        check(unsafe { ffi::dual_carriage_set_transform(self.as_ptr(), c(axis), scale, offs) })
    }
}

impl Drop for StepperKinematics {
    fn drop(&mut self) {
        unsafe {
            match self.kind {
                SkKind::Extruder => ffi::extruder_stepper_free(self.as_ptr()),
                _ => ffi::free(self.as_ptr() as *mut c_void),
            }
        }
    }
}

// --- steppersync ---------------------------------------------------------

/// One message of a steppersync batch (min_clock/req_clock as steppersync
/// set them; serialqueue_send_batch's 31-bit clamp is the receiver's job).
pub type QueuedMessage = ffi::kiln_sq_msg;

impl QueuedMessage {
    pub fn bytes(&self) -> &[u8] {
        &self.msg[..self.len as usize]
    }
}

/// Receives what steppersync would hand to `serialqueue_send_batch`.
pub trait MoveQueueSink {
    fn send_batch(&mut self, msgs: &[QueuedMessage]);
}

impl<F: FnMut(&[QueuedMessage])> MoveQueueSink for F {
    fn send_batch(&mut self, msgs: &[QueuedMessage]) {
        self(msgs)
    }
}

type SinkBox = Box<dyn MoveQueueSink>;

unsafe extern "C" fn sink_cb(ctx: *mut c_void, msgs: *const ffi::kiln_sq_msg, count: c_int) {
    let sink = unsafe { &mut *(ctx as *mut SinkBox) };
    let msgs = if count > 0 {
        unsafe { std::slice::from_raw_parts(msgs, count as usize) }
    } else {
        &[]
    };
    sink.send_batch(msgs);
}

enum Keep {
    Sk(#[allow(dead_code)] Rc<StepperKinematics>),
    Sink(*mut ffi::serialqueue, *mut SinkBox),
}

pub struct SteppersyncMgr {
    ptr: NonNull<ffi::steppersyncmgr>,
    keep: RefCell<Vec<Keep>>,
}

#[derive(Clone, Copy)]
pub struct StepperSync<'a> {
    ptr: NonNull<ffi::steppersync>,
    mgr: &'a SteppersyncMgr,
}

#[derive(Clone, Copy)]
pub struct SyncEmitter<'a> {
    ptr: NonNull<ffi::syncemitter>,
    mgr: &'a SteppersyncMgr,
}

#[derive(Clone, Copy)]
pub struct StepCompress<'a> {
    ptr: NonNull<ffi::stepcompress>,
    _mgr: PhantomData<&'a SteppersyncMgr>,
}

impl SteppersyncMgr {
    pub fn new() -> Self {
        init();
        SteppersyncMgr {
            ptr: nn(unsafe { ffi::steppersyncmgr_alloc() }, "steppersyncmgr_alloc"),
            keep: RefCell::new(Vec::new()),
        }
    }
    pub fn as_ptr(&self) -> *mut ffi::steppersyncmgr {
        self.ptr.as_ptr()
    }
    /// One per MCU (klippy: motion_queuing._lookup_steppersync).
    pub fn alloc_steppersync(&self) -> StepperSync<'_> {
        let p = unsafe { ffi::steppersyncmgr_alloc_steppersync(self.as_ptr()) };
        StepperSync { ptr: nn(p, "steppersyncmgr_alloc_steppersync"), mgr: self }
    }
    /// `steppersyncmgr_gen_steps`: generate steps up to `gen_steps_time`,
    /// send them up to `flush_time` (to the sinks), expire history before
    /// `clear_history_time`. Err: the syncemitter whose step generation
    /// failed (klippy: "Internal error in stepcompress").
    pub fn gen_steps(&self, flush_time: f64, gen_steps_time: f64, clear_history_time: f64)
                     -> Result<(), SyncEmitter<'_>> {
        trace::rec(|r| {
            r.tag('G').f(&[flush_time, gen_steps_time, clear_history_time]);
        });
        let p = unsafe {
            ffi::steppersyncmgr_gen_steps(self.as_ptr(), flush_time, gen_steps_time,
                                          clear_history_time)
        };
        match NonNull::new(p) {
            None => Ok(()),
            Some(ptr) => Err(SyncEmitter { ptr, mgr: self }),
        }
    }
}

impl Default for SteppersyncMgr {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for SteppersyncMgr {
    fn drop(&mut self) {
        unsafe { ffi::steppersyncmgr_free(self.as_ptr()) };
        for k in self.keep.get_mut().drain(..) {
            if let Keep::Sink(sq, sink) = k {
                unsafe {
                    ffi::kiln_sq_free(sq);
                    drop(Box::from_raw(sink));
                }
            }
        }
    }
}

impl<'a> StepperSync<'a> {
    pub fn as_ptr(&self) -> *mut ffi::steppersync {
        self.ptr.as_ptr()
    }
    /// `steppersync_alloc_syncemitter(name, alloc_stepcompress)`; name is
    /// the step thread's name (15 bytes kept). None if C failed.
    pub fn alloc_syncemitter(&self, name: &str, alloc_stepcompress: bool) -> Option<SyncEmitter<'a>> {
        let mut buf = [0 as c_char; 16];
        for (d, s) in buf.iter_mut().zip(name.bytes().take(15)) {
            *d = s as c_char;
        }
        let p = unsafe {
            ffi::steppersync_alloc_syncemitter(self.as_ptr(), buf.as_mut_ptr(),
                                               alloc_stepcompress as c_int)
        };
        NonNull::new(p).map(|ptr| SyncEmitter { ptr, mgr: self.mgr })
    }
    /// `steppersync_setup_movequeue`, with `sink` in place of the serialqueue.
    pub fn setup_movequeue(&self, sink: impl MoveQueueSink + 'static, move_num: usize) {
        let sink: *mut SinkBox = Box::into_raw(Box::new(Box::new(sink)));
        let sq = unsafe { ffi::kiln_sq_alloc(sink_cb, sink as *mut c_void) };
        assert!(!sq.is_null());
        self.mgr.keep.borrow_mut().push(Keep::Sink(sq, sink));
        unsafe { ffi::steppersync_setup_movequeue(self.as_ptr(), sq, move_num as c_int) }
    }
    pub fn set_time(&self, time_offset: f64, mcu_freq: f64) {
        unsafe { ffi::steppersync_set_time(self.as_ptr(), time_offset, mcu_freq) }
    }
}

impl<'a> SyncEmitter<'a> {
    pub fn as_ptr(&self) -> *mut ffi::syncemitter {
        self.ptr.as_ptr()
    }
    pub fn stepcompress(&self) -> Option<StepCompress<'a>> {
        let p = unsafe { ffi::syncemitter_get_stepcompress(self.as_ptr()) };
        NonNull::new(p).map(|ptr| StepCompress { ptr, _mgr: PhantomData })
    }
    /// `syncemitter_set_stepper_kinematics` (kept alive by the manager).
    pub fn set_stepper_kinematics(&self, sk: Option<Rc<StepperKinematics>>) {
        let p = sk.as_ref().map_or(ptr::null_mut(), |s| s.as_ptr());
        unsafe { ffi::syncemitter_set_stepper_kinematics(self.as_ptr(), p) };
        if let Some(sk) = sk {
            self.mgr.keep.borrow_mut().push(Keep::Sk(sk));
        }
    }
    pub fn stepper_kinematics_ptr(&self) -> *mut ffi::stepper_kinematics {
        unsafe { ffi::syncemitter_get_stepper_kinematics(self.as_ptr()) }
    }
    /// `syncemitter_queue_msg`: a command that takes a move queue slot
    /// (e.g. reset_step_clock), encoded as VLQ ints.
    pub fn queue_msg(&self, req_clock: u64, data: &[u32]) {
        let mut d = data.to_vec();
        unsafe { ffi::syncemitter_queue_msg(self.as_ptr(), req_clock, d.as_mut_ptr(), d.len() as c_int) }
    }
}

impl StepCompress<'_> {
    pub fn as_ptr(&self) -> *mut ffi::stepcompress {
        self.ptr.as_ptr()
    }
    pub fn fill(&self, oid: u32, max_error: u32, queue_step_msgtag: i32, set_next_step_dir_msgtag: i32) {
        unsafe {
            ffi::stepcompress_fill(self.as_ptr(), oid, max_error, queue_step_msgtag,
                                   set_next_step_dir_msgtag)
        }
    }
    pub fn set_invert_sdir(&self, invert: bool) {
        unsafe { ffi::stepcompress_set_invert_sdir(self.as_ptr(), invert as u32) }
    }
    pub fn reset(&self, last_step_clock: u64) -> Result<(), ChelperError> {
        check(unsafe { ffi::stepcompress_reset(self.as_ptr(), last_step_clock) })
    }
    pub fn set_last_position(&self, clock: u64, last_position: i64) -> Result<(), ChelperError> {
        check(unsafe { ffi::stepcompress_set_last_position(self.as_ptr(), clock, last_position) })
    }
    pub fn find_past_position(&self, clock: u64) -> i64 {
        unsafe { ffi::stepcompress_find_past_position(self.as_ptr(), clock) }
    }
    /// `stepcompress_extract_old`: up to `max` history entries in [start, end].
    pub fn extract_old(&self, max: usize, start_clock: u64, end_clock: u64) -> Vec<HistorySteps> {
        let mut v = vec![HistorySteps::default(); max];
        let n = unsafe {
            ffi::stepcompress_extract_old(self.as_ptr(), v.as_mut_ptr(), max as c_int,
                                          start_clock, end_clock)
        };
        v.truncate(n.max(0) as usize);
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn build_info_recorded() {
        assert_eq!(KLIPPER_COMMIT.len(), 40);
        assert!(BUILD_INFO.contains("-fwhole-program"));
    }

    #[test]
    fn errorf_goes_to_logger_and_gen_steps_reports_the_emitter() {
        use std::sync::{Arc, Mutex};
        let got = Arc::new(Mutex::new(Vec::<String>::new()));
        let g = got.clone();
        set_logger(move |m| g.lock().unwrap().push(m.to_string()));
        let mgr = SteppersyncMgr::new();
        let ss = mgr.alloc_steppersync();
        let se = ss.alloc_syncemitter("stepper_x", true).unwrap();
        let sc = se.stepcompress().unwrap();
        sc.fill(0, 3600, 22, 21);
        let tq = TrapQ::new();
        let sk = StepperKinematics::cartesian('x');
        se.set_stepper_kinematics(Some(sk.clone()));
        sk.set_trapq(Some(tq.clone()), 0.0125);
        let n = Rc::new(RefCell::new(0usize));
        let n2 = n.clone();
        ss.setup_movequeue(move |b: &[QueuedMessage]| *n2.borrow_mut() += b.len(), 100);
        ss.set_time(0., 144e6);
        tq.append(1., 0.01, 0.08, 0.01, [0.; 3], [1., 0., 0.], 0., 100., 10000.);
        assert!(mgr.gen_steps(2., 2., 0.).is_ok());
        assert!(*n.borrow() > 0);
        assert!(sc.extract_old(10, 0, u64::MAX).len() > 0);
        // a 41 mm position jump: thousands of steps at one clock, which
        // stepcompress refuses (errorf from the step generation thread)
        tq.append(2.5, 0.01, 0.08, 0.01, [50., 0., 0.], [1., 0., 0.], 0., 100., 10000.);
        let err = mgr.gen_steps(3., 3., 0.).err().expect("step generation error");
        assert_eq!(err.as_ptr(), se.as_ptr());
        let log = got.lock().unwrap();
        assert!(log.iter().any(|l| l.starts_with("stepcompress o=0")), "{log:?}");
        assert!(log.iter().any(|l| l == "Error in syncemitter 'stepper_x' step generation"));
    }
}

// --- trdispatch ------------------------------------------------------------

/// trdispatch.c `struct trdispatch` (mcu.py TriggerDispatch's). Freed
/// when dropped (klippy's ffi.gc free), with or after its trdispatch_mcu
/// objects (a finished Printer; nothing dispatches then).
pub struct Trdispatch {
    ptr: NonNull<ffi::trdispatch>,
}

impl Drop for Trdispatch {
    fn drop(&mut self) {
        unsafe { ffi::free(self.ptr.as_ptr() as *mut c_void) };
    }
}

impl Trdispatch {
    /// `trdispatch_alloc()`
    pub fn new() -> Trdispatch {
        init();
        Trdispatch { ptr: nn(unsafe { ffi::trdispatch_alloc() }, "trdispatch_alloc") }
    }
    pub fn as_ptr(&self) -> *mut ffi::trdispatch {
        self.ptr.as_ptr()
    }
    /// `trdispatch_start(td, dispatch_reason)`: registers each MCU's fast
    /// reader
    pub fn start(&self, dispatch_reason: u32) {
        unsafe { ffi::trdispatch_start(self.as_ptr(), dispatch_reason) }
    }
    /// `trdispatch_stop(td)`
    pub fn stop(&self) {
        unsafe { ffi::trdispatch_stop(self.as_ptr()) }
    }
}

impl Default for Trdispatch {
    fn default() -> Self {
        Self::new()
    }
}

/// A fast reader trdispatch registers (its `struct fastreader`)
pub struct FastReaderRef {
    ptr: NonNull<ffi::fastreader>,
    prefix: Vec<u8>,
}

// trdispatch's handle_trsync_state takes the trdispatch lock itself: the
// fast reader may be called from the serial thread
unsafe impl Send for FastReaderRef {}
unsafe impl Sync for FastReaderRef {}

impl FastReaderRef {
    /// The message prefix it matches (msgid and trsync oid)
    pub fn prefix(&self) -> &[u8] {
        &self.prefix
    }
    /// Its identity (for rm_fastreader)
    pub fn id(&self) -> usize {
        self.ptr.as_ptr() as usize
    }
    /// `fr->func(fr, eventtime, data, len)`: a received block
    pub fn call(&self, eventtime: f64, data: &[u8]) {
        let mut buf = data.to_vec();
        unsafe { ffi::kiln_fr_call(self.ptr.as_ptr(), eventtime, buf.as_mut_ptr(), buf.len() as c_int) }
    }
}

/// The serialqueue of a trdispatch_mcu: one MCU's queue and the trsync's
/// command queue
pub trait TrdispatchSerial: Send + Sync {
    /// `serialqueue_add_fastreader`
    fn add_fastreader(&self, fr: FastReaderRef);
    /// `serialqueue_rm_fastreader` (by [`FastReaderRef::id`])
    fn rm_fastreader(&self, id: usize);
    /// `serialqueue_get_clock_est`: (conv_clock, conv_time, est_freq)
    fn clock_est(&self) -> (u64, f64, f64);
    /// `serialqueue_send_one` on the trsync's command queue
    fn send_one(&self, msg: &[u8], min_clock: u64, req_clock: u64);
}

type TrdBox = Box<dyn TrdispatchSerial>;

unsafe extern "C" fn trd_add_fastreader(ctx: *mut c_void, fr: *mut ffi::fastreader) {
    let s = unsafe { &*(ctx as *const TrdBox) };
    let mut prefix = vec![0u8; 64];
    let n = unsafe { ffi::kiln_fr_prefix(fr, prefix.as_mut_ptr()) };
    prefix.truncate(n.max(0) as usize);
    s.add_fastreader(FastReaderRef { ptr: nn(fr, "fastreader"), prefix });
}

unsafe extern "C" fn trd_rm_fastreader(ctx: *mut c_void, fr: *mut ffi::fastreader) {
    let s = unsafe { &*(ctx as *const TrdBox) };
    s.rm_fastreader(fr as usize);
}

unsafe extern "C" fn trd_get_clock_est(ctx: *mut c_void, ce: *mut ffi::clock_estimate) {
    let s = unsafe { &*(ctx as *const TrdBox) };
    let (conv_clock, conv_time, est_freq) = s.clock_est();
    unsafe { *ce = ffi::clock_estimate { conv_clock, conv_time, est_freq } };
}

unsafe extern "C" fn trd_send_one(ctx: *mut c_void, m: *const ffi::kiln_sq_msg) {
    let s = unsafe { &*(ctx as *const TrdBox) };
    let m = unsafe { &*m };
    s.send_one(&m.msg[..m.len as usize], m.min_clock, m.req_clock);
}

static TRD_OPS: ffi::kiln_sq_trd = ffi::kiln_sq_trd {
    add_fastreader: trd_add_fastreader,
    rm_fastreader: trd_rm_fastreader,
    get_clock_est: trd_get_clock_est,
    send_one: trd_send_one,
};

/// trdispatch.c `struct trdispatch_mcu` (mcu.py MCU_trsync's). Freed with
/// its serial side when dropped (klippy's ffi.gc free); a finished
/// Printer drops it after its serial link stopped (no fast reader runs),
/// before or after its Trdispatch (nothing walks the list then).
pub struct TrdispatchMcu {
    ptr: NonNull<ffi::trdispatch_mcu>,
    sq: *mut ffi::serialqueue,
    ctx: *mut TrdBox,
}

impl Drop for TrdispatchMcu {
    fn drop(&mut self) {
        unsafe {
            ffi::free(self.ptr.as_ptr() as *mut c_void);
            ffi::kiln_sq_free(self.sq);
            drop(Box::from_raw(self.ctx));
        }
    }
}

impl TrdispatchMcu {
    /// `trdispatch_mcu_alloc(td, sq, cq, trsync_oid, set_timeout_msgtag,
    /// trigger_msgtag, state_msgtag)`, with `serial` as sq and cq
    pub fn new(td: &Trdispatch, serial: Box<dyn TrdispatchSerial>, trsync_oid: u32, set_timeout_msgtag: u32,
               trigger_msgtag: u32, state_msgtag: u32) -> TrdispatchMcu {
        let ctx: *mut TrdBox = Box::into_raw(Box::new(serial));
        let sq = unsafe { ffi::kiln_sq_alloc_trd(&TRD_OPS, ctx as *mut c_void) };
        assert!(!sq.is_null());
        let p = unsafe {
            ffi::trdispatch_mcu_alloc(td.as_ptr(), sq, ptr::null_mut(), trsync_oid, set_timeout_msgtag,
                                      trigger_msgtag, state_msgtag)
        };
        TrdispatchMcu { ptr: nn(p, "trdispatch_mcu_alloc"), sq, ctx }
    }
    /// `trdispatch_mcu_setup(tdm, last_status_clock, expire_clock,
    /// expire_ticks, min_extend_ticks)`
    pub fn setup(&self, last_status_clock: u64, expire_clock: u64, expire_ticks: u64, min_extend_ticks: u64) {
        unsafe {
            ffi::trdispatch_mcu_setup(self.ptr.as_ptr(), last_status_clock, expire_clock, expire_ticks,
                                      min_extend_ticks)
        }
    }
}

#[cfg(test)]
mod trdispatch_tests {
    use super::*;
    use std::sync::{Arc, Mutex};

    #[derive(Default)]
    struct Log {
        readers: Vec<(String, FastReaderRef)>,
        removed: Vec<String>,
        sent: Vec<(String, Vec<u8>, u64)>,
    }

    struct Mock {
        name: &'static str,
        log: Arc<Mutex<Log>>,
    }

    impl TrdispatchSerial for Mock {
        fn add_fastreader(&self, fr: FastReaderRef) {
            self.log.lock().unwrap().readers.push((self.name.into(), fr));
        }
        fn rm_fastreader(&self, id: usize) {
            let mut l = self.log.lock().unwrap();
            assert!(l.readers.iter().any(|(_, r)| r.id() == id));
            l.removed.push(self.name.into());
        }
        fn clock_est(&self) -> (u64, f64, f64) {
            (0, 0., 1000.)
        }
        fn send_one(&self, msg: &[u8], _min_clock: u64, req_clock: u64) {
            self.log.lock().unwrap().sent.push((self.name.into(), msg.to_vec(), req_clock));
        }
    }

    /// a received block: len, seq, the payload, crc and sync (not checked)
    fn block(payload: &[u8]) -> Vec<u8> {
        let mut b = vec![(payload.len() + 5) as u8, 0x10];
        b.extend_from_slice(payload);
        b.extend_from_slice(&[0, 0, 0x7e]);
        b
    }

    // trdispatch.c through the shim: the fast readers' prefixes, a trigger
    // reported by one MCU sent to every MCU, a timeout extension from the
    // clock estimate, the readers removed at stop
    #[test]
    fn trigger_and_timeout() {
        let log = Arc::new(Mutex::new(Log::default()));
        let td = Trdispatch::new();
        let a = TrdispatchMcu::new(&td, Box::new(Mock { name: "a", log: log.clone() }), 4, 10, 11, 12);
        let b = TrdispatchMcu::new(&td, Box::new(Mock { name: "b", log: log.clone() }), 6, 10, 11, 12);
        a.setup(0, 100, 50, 10);
        b.setup(0, 100, 50, 10);
        td.start(2);
        {
            let l = log.lock().unwrap();
            let p: Vec<(&str, &[u8])> = l.readers.iter().map(|(n, r)| (n.as_str(), r.prefix())).collect();
            assert_eq!(p, vec![("a", &[12u8, 4][..]), ("b", &[12u8, 6][..])]);
        }
        // a reports can_trigger=1 at clock 200: b (the oldest status)
        // gets a later timeout: 200 + 50 (from a's status time)
        let ra = { log.lock().unwrap().readers[0].1.ptr };
        let fr_a = FastReaderRef { ptr: ra, prefix: vec![] };
        fr_a.call(0.2, &block(&[12, 4, 1, 0, 0x81, 0x48]));
        assert_eq!(log.lock().unwrap().sent, vec![("b".to_string(), vec![10, 6, 0x81, 0x7a], 250)]);
        // a reports the trigger: trsync_trigger to both, reason 2
        log.lock().unwrap().sent.clear();
        fr_a.call(0.3, &block(&[12, 4, 0, 1, 0]));
        let sent: Vec<(String, Vec<u8>)> = log.lock().unwrap().sent.iter().map(|(n, m, _)| (n.clone(), m.clone())).collect();
        assert_eq!(sent, vec![("a".to_string(), vec![11, 4, 2]), ("b".to_string(), vec![11, 6, 2])]);
        // only once
        fr_a.call(0.4, &block(&[12, 4, 0, 1, 0]));
        assert_eq!(log.lock().unwrap().sent.len(), 2);
        td.stop();
        assert_eq!(log.lock().unwrap().removed, vec!["a", "b"]);
        // a wrong oid is ignored
        td.start(2);
        log.lock().unwrap().sent.clear();
        fr_a.call(0.5, &block(&[12, 5, 0, 1, 0]));
        assert!(log.lock().unwrap().sent.is_empty());
        td.stop();
    }
}
