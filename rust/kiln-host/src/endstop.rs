//! mcu.py's homing objects: `MCU_endstop`, `MCU_trsync` and
//! `TriggerDispatch` (chelper's trdispatch through kiln-chelper), in batch
//! mode as klippy runs them with `-o`: every message they send, the
//! trigger completion completed in `wait_end`, `stop` returning
//! REASON_ENDSTOP_HIT without a trsync query, `home_wait` returning the
//! home end time and `query_endstop` returning 0 (open), both without an
//! endstop query.
//!
//! The objects are made while the config loads, in klippy's creation order
//! (kiln-config's MotionState log: a rail's new endstop makes its
//! MCU_endstop and its first MCU_trsync, TriggerDispatch.add_stepper a
//! trsync per other MCU), and their `_build_config` text goes through
//! mcu.rs like every ported object's (McuObject: `Rc<McuEndstop>`,
//! `Rc<McuTrsync>`, their state in Cells, as S0's pin objects).
//!
//! API for homing and probing moves (extras/homing.rs, the probe):
//! `Host::pkg_m1.endstops[e]` is one endstop; `endstop_steppers(e)` its
//! TriggerDispatch's steppers; `home_start(e, ...)` returns the trigger
//! completion, `home_wait(e, home_end_time)` the trigger time (or an error
//! text), `query_endstop(e, print_time)` the pin state.

use std::cell::{Cell, OnceCell, RefCell};
use std::rc::Rc;
use std::sync::Arc;

use kiln_proto::message::{MessageFormat, Value};
use kiln_serial::mcu::Mcu;
use kiln_serial::serialqueue::CommandQueue;

use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::mcu_pins::py_int;

pub const REASON_ENDSTOP_HIT: i64 = 1;
pub const REASON_HOST_REQUEST: i64 = 2;
pub const REASON_PAST_END_TIME: i64 = 3;
pub const REASON_COMMS_TIMEOUT: i64 = 4;

/// mcu.py TRSYNC_TIMEOUT at Kiln's Klipper pin (the value when the paired
/// klippy's mcu.py can't be read)
pub const TRSYNC_TIMEOUT: f64 = 0.025;
pub const TRSYNC_SINGLE_MCU_TIMEOUT: f64 = 0.250;

/// mcu.py's `TRSYNC_TIMEOUT = VALUE` line in a klippy's source: Kiln may
/// patch it (its Klipper patch 0010, 0.050, since v1.2.0-rc5), and
/// kiln-host follows the klippy it is paired with. None: no such line, or
/// not a plain number.
pub fn parse_trsync_timeout(mcu_py: &str) -> Option<f64> {
    for line in mcu_py.lines() {
        let Some(rest) = line.strip_prefix("TRSYNC_TIMEOUT") else { continue };
        let Some(v) = rest.trim_start().strip_prefix('=') else { continue };
        let v = v.split('#').next().unwrap_or("").trim();
        return kiln_py::parse_float(v).ok().filter(|t| t.is_finite() && *t > 0.);
    }
    None
}

/// The multi-MCU trsync timeout: TRSYNC_TIMEOUT of `KLIPPY_DIR/mcu.py`
/// (the start arg klippy_dir, $KILN_KLIPPY_DIR, else the oracle sandbox's
/// /opt/klipper/klippy: the same dir as the extras' files), read once;
/// the pin's 0.025 when the file or the line isn't there
pub fn trsync_timeout(printer: &kiln_config::printer::Printer) -> f64 {
    static T: std::sync::OnceLock<f64> = std::sync::OnceLock::new();
    *T.get_or_init(|| {
        let path = format!("{}/mcu.py", kiln_config::modules::heaters::klippy_dir(printer));
        std::fs::read_to_string(path).ok().and_then(|s| parse_trsync_timeout(&s)).unwrap_or(TRSYNC_TIMEOUT)
    })
}

/// reactor.completion() as homing uses it: None until complete(result)
pub type Completion = Rc<Cell<Option<bool>>>;

/// The commands MCU_trsync._build_config looks up
pub struct TrsyncCmds {
    start: Arc<MessageFormat>,
    set_timeout: Arc<MessageFormat>,
    trigger: Arc<MessageFormat>,
    stepper_stop: Arc<MessageFormat>,
}

/// mcu.py `MCU_trsync`
pub struct McuTrsync {
    /// index in the host's MCU list
    pub mcu: usize,
    pub oid: Cell<Option<u32>>,
    pub cq: CommandQueue,
    /// add_stepper order (stepper indices)
    pub steppers: RefCell<Vec<usize>>,
    /// its TriggerDispatch's trdispatch
    td: Rc<kiln_chelper::Trdispatch>,
    cmds: OnceCell<TrsyncCmds>,
    /// trdispatch_mcu_alloc's object (made at _build_config)
    tdm: OnceCell<kiln_chelper::TrdispatchMcu>,
    trigger_completion: RefCell<Option<Completion>>,
    home_end_clock: Cell<Option<i64>>,
    /// register_serial_response(_handle_trsync_state) is in place
    response: Cell<bool>,
    // ---- M ----
    /// live mode: the reactor completion behind trigger_completion (its
    /// waiters wake when the trsync handler completes it)
    trigger_rcomp: RefCell<Option<kiln_reactor::Completion<bool>>>,
    // ---- M end ----
}

impl McuObject for McuTrsync {
    /// `_build_config`, the config text ("{oid}" for the oid)
    fn gen_cmd(&self, _mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        Ok(GenCmd::new(
            "trsync",
            "config_trsync oid={oid}".to_string(),
            "trsync_start oid={oid} report_clock=0 report_ticks=0 expire_reason=0".to_string(),
            false,
            0,
        ))
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        self.build_config(mcu)
    }
}

impl McuTrsync {
    /// `MCU_trsync.__init__`
    pub fn new(mcu: usize, td: Rc<kiln_chelper::Trdispatch>) -> McuTrsync {
        McuTrsync {
            mcu,
            oid: Cell::new(None),
            cq: CommandQueue::alloc(),
            steppers: RefCell::new(Vec::new()),
            td,
            cmds: OnceCell::new(),
            tdm: OnceCell::new(),
            trigger_completion: RefCell::new(None),
            home_end_clock: Cell::new(None),
            response: Cell::new(false),
            trigger_rcomp: RefCell::new(None),
        }
    }

    /// `add_stepper(stepper)`
    pub fn add_stepper(&self, stepper: usize) {
        let mut st = self.steppers.borrow_mut();
        if !st.contains(&stepper) {
            st.push(stepper);
        }
    }

    /// `_build_config`, after the MCU's dictionary is known: the command
    /// lookups and trdispatch_mcu_alloc
    fn build_config(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        let mp = mcu.serial.get_msgparser();
        let look = |f: &str| mp.lookup_command(f).map_err(|e| e.0);
        let start = look("trsync_start oid=%c report_clock=%u report_ticks=%u expire_reason=%c")?;
        let set_timeout = look("trsync_set_timeout oid=%c clock=%u")?;
        let trigger = look("trsync_trigger oid=%c reason=%c")?;
        // lookup_query_command("trsync_trigger ...", "trsync_state ...")
        look("trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u")?;
        let stepper_stop = look("stepper_stop_on_trigger oid=%c trsync_oid=%c")?;
        // Create trdispatch_mcu object
        let tag = |f: &str| mp.lookup_msgid(f).map(|t| (t & 0xffffffff) as u32).map_err(|e| e.0);
        let set_timeout_tag = tag("trsync_set_timeout oid=%c clock=%u")?;
        let trigger_tag = tag("trsync_trigger oid=%c reason=%c")?;
        let state_tag = tag("trsync_state oid=%c can_trigger=%c trigger_reason=%c clock=%u")?;
        let sq = mcu.serial.get_serialqueue().ok_or("no serialqueue")?;
        let scripted = mcu.serial.is_scripted().then(|| mcu.serial.clone());
        let serial = TrdSerial { sq, scripted, cq: self.cq.clone(), readers: Default::default() };
        let oid = self.oid.get().expect("trsync oid");
        let _ = self.tdm.set(kiln_chelper::TrdispatchMcu::new(&self.td, Box::new(serial), oid, set_timeout_tag, trigger_tag, state_tag));
        let _ = self.cmds.set(TrsyncCmds { start, set_timeout, trigger, stepper_stop });
        Ok(())
    }

    fn send(&self, mcu: &Mcu, f: &MessageFormat, args: &[i64], minclock: i64, reqclock: i64) {
        let v: Vec<Value> = args.iter().map(|&a| Value::Int(a)).collect();
        let cmd = f.encode(&v).expect("trsync command encodes");
        mcu.serial.raw_send(&cmd, minclock as u64, reqclock as u64, &self.cq);
    }

    /// `start(print_time, report_offset, trigger_completion,
    /// expire_timeout)`; `stepper_oids`: the steppers' oids
    pub fn start(
        &self,
        mcu: &Mcu,
        stepper_oids: &[u32],
        print_time: f64,
        report_offset: f64,
        trigger_completion: Completion,
        expire_timeout: f64,
    ) -> Result<(), String> {
        *self.trigger_completion.borrow_mut() = Some(trigger_completion);
        self.home_end_clock.set(None);
        let clock = mcu.clocksync.print_time_to_clock(print_time);
        let expire_ticks = mcu.seconds_to_clock(expire_timeout);
        let expire_clock = clock + expire_ticks;
        let report_ticks = mcu.seconds_to_clock(expire_timeout * 0.3);
        let report_clock = clock + py_int(report_ticks as f64 * report_offset + 0.5).map_err(|e| e.msg)?;
        let min_extend_ticks = py_int(report_ticks as f64 * 0.8 + 0.5).map_err(|e| e.msg)?;
        if let Some(tdm) = self.tdm.get() {
            tdm.setup(clock as u64, expire_clock as u64, expire_ticks as u64, min_extend_ticks as u64);
        }
        // register_serial_response(_handle_trsync_state, "trsync_state ...")
        self.response.set(true);
        let oid = self.oid.get().expect("trsync oid") as i64;
        let c = self.cmds.get().expect("trsync built");
        self.send(mcu, &c.start, &[oid, report_clock, report_ticks, REASON_COMMS_TIMEOUT], 0, clock);
        for &s in stepper_oids {
            self.send(mcu, &c.stepper_stop, &[s as i64, oid], 0, 0);
        }
        self.send(mcu, &c.set_timeout, &[oid, expire_clock], 0, clock);
        Ok(())
    }

    /// `set_home_end_time(home_end_time)`
    pub fn set_home_end_time(&self, mcu: &Mcu, home_end_time: f64) {
        self.home_end_clock.set(Some(mcu.clocksync.print_time_to_clock(home_end_time)));
    }

    /// `stop()` in batch mode (is_fileoutput: no trsync query, no
    /// note_homing_end)
    pub fn stop(&self) -> i64 {
        self.response.set(false);
        *self.trigger_completion.borrow_mut() = None;
        REASON_ENDSTOP_HIT
    }

    /// `_shutdown` (klippy:shutdown)
    pub fn shutdown(&self) {
        if let Some(tc) = self.trigger_completion.borrow_mut().take() {
            tc.set(Some(false));
        }
        if let Some(rc) = self.trigger_rcomp.borrow_mut().take() {
            rc.complete(false);
        }
    }

    // ---- M ----
    /// `_handle_trsync_state(params)` (live mode, a delivered response)
    pub fn handle_trsync_state(&self, mcu: &Mcu, p: &kiln_serial::serialhdl::Params) {
        if p.int("can_trigger") == Some(0) {
            let tc = self.trigger_completion.borrow_mut().take();
            if let Some(tc) = tc {
                let reason = p.int("trigger_reason").unwrap_or(0);
                let is_failure = reason >= REASON_COMMS_TIMEOUT;
                // reactor.async_complete(tc, is_failure)
                tc.set(Some(is_failure));
                if let Some(rc) = self.trigger_rcomp.borrow_mut().take() {
                    rc.complete(is_failure);
                }
            }
        } else if let Some(home_end_clock) = self.home_end_clock.get() {
            let clock = p.ext_clock.map(|c| c as i64).unwrap_or_else(|| mcu.clocksync.clock32_to_clock64(p.int("clock").unwrap_or(0) as u32) as i64);
            if clock >= home_end_clock {
                self.home_end_clock.set(None);
                self.send_trigger(mcu, REASON_PAST_END_TIME);
            }
        }
    }
    // ---- M end ----

    /// `_trsync_trigger_cmd` (for _handle_trsync_state; no reply arrives
    /// in batch mode)
    pub fn send_trigger(&self, mcu: &Mcu, reason: i64) {
        let c = self.cmds.get().expect("trsync built");
        self.send(mcu, &c.trigger, &[self.oid.get().expect("oid") as i64, reason], 0, 0);
    }
}

/// mcu.py `TriggerDispatch`
pub struct TriggerDispatch {
    pub mcu: usize,
    pub trsyncs: RefCell<Vec<Rc<McuTrsync>>>,
    pub td: Rc<kiln_chelper::Trdispatch>,
    trigger_completion: RefCell<Option<Completion>>,
    /// live mode: the reactor completion behind trigger_completion
    trigger_rcomp: RefCell<Option<kiln_reactor::Completion<bool>>>,
}

impl TriggerDispatch {
    /// `TriggerDispatch.__init__` (the first MCU_trsync, on the endstop's
    /// MCU)
    pub fn new(mcu: usize) -> TriggerDispatch {
        let td = Rc::new(kiln_chelper::Trdispatch::new());
        let first = Rc::new(McuTrsync::new(mcu, td.clone()));
        TriggerDispatch { mcu, trsyncs: RefCell::new(vec![first]), td, trigger_completion: RefCell::new(None), trigger_rcomp: RefCell::new(None) }
    }

    /// TriggerDispatch.add_stepper's new MCU_trsync on another MCU
    pub fn new_trsync(&self, mcu: usize) -> Rc<McuTrsync> {
        let t = Rc::new(McuTrsync::new(mcu, self.td.clone()));
        self.trsyncs.borrow_mut().push(t.clone());
        t
    }

    /// `get_steppers()`
    pub fn get_steppers(&self) -> Vec<usize> {
        self.trsyncs.borrow().iter().flat_map(|t| t.steppers.borrow().clone()).collect()
    }

    /// `add_stepper(stepper)` once its trsync exists (the multi-MCU check
    /// is kiln-config's, at config time)
    pub fn add_stepper(&self, stepper_mcu: usize, stepper: usize) {
        if let Some(t) = self.trsyncs.borrow().iter().find(|t| t.mcu == stepper_mcu) {
            t.add_stepper(stepper);
        }
    }
}

/// mcu.py `MCU_endstop`
pub struct McuEndstop {
    pub mcu: usize,
    pub pin: String,
    pub pullup: i64,
    pub invert: bool,
    pub oid: Cell<Option<u32>>,
    rest_ticks: Cell<i64>,
    pub dispatch: TriggerDispatch,
    home_cmd: OnceCell<Arc<MessageFormat>>,
}

/// An endstop as a rail holds it: an MCU pin, or another chip's endstop
/// (probe:z_virtual_endstop, a TMC virtual endstop), not ported
#[derive(Clone)]
pub enum Endstop {
    Mcu(Rc<McuEndstop>),
    /// batch hw: probe.HomingViaProbeHelper (probe:z_virtual_endstop): G28
    /// homes through the probe (homing.rs's home_z_via_probe)
    Probe,
    /// batch hw: trigger_analog.MCU_trigger_analog (probe_eddy_current's
    /// sensor, trigger_analog.rs)
    Analog(Rc<crate::extras::trigger_analog::TriggerAnalog>),
    Other(String),
}

impl McuObject for McuEndstop {
    /// `_build_config`, the config text
    fn gen_cmd(&self, _mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        Ok(GenCmd::new(
            &format!("endstop {}", self.pin),
            format!("config_endstop oid={{oid}} pin={} pull_up={}", self.pin, self.pullup),
            "endstop_home oid={oid} clock=0 sample_ticks=0 sample_count=0 rest_ticks=0 pin_value=0 trsync_oid=0 trigger_reason=0"
                .to_string(),
            false,
            0,
        ))
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        self.build_config(mcu)
    }
}

impl McuEndstop {
    /// `MCU_endstop.__init__(mcu, pin_params)`
    pub fn new(mcu: usize, pin: &str, pullup: i64, invert: bool) -> McuEndstop {
        McuEndstop {
            mcu,
            pin: pin.to_string(),
            pullup,
            invert,
            oid: Cell::new(None),
            rest_ticks: Cell::new(0),
            dispatch: TriggerDispatch::new(mcu),
            home_cmd: OnceCell::new(),
        }
    }

    /// `_build_config`, the command lookups
    fn build_config(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        let mp = mcu.serial.get_msgparser();
        let look = |f: &str| mp.lookup_command(f).map_err(|e| e.0);
        let _ = self.home_cmd.set(look(
            "endstop_home oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u pin_value=%c trsync_oid=%c trigger_reason=%c",
        )?);
        // lookup_query_command("endstop_query_state oid=%c", "endstop_state ...")
        look("endstop_query_state oid=%c")?;
        look("endstop_state oid=%c homing=%c next_clock=%u pin_value=%c")?;
        Ok(())
    }

    fn send_home(&self, mcu: &Mcu, args: &[i64], reqclock: i64) {
        let v: Vec<Value> = args.iter().map(|&a| Value::Int(a)).collect();
        let cmd = self.home_cmd.get().expect("endstop built").encode(&v).expect("endstop_home encodes");
        // on the dispatch's command queue (its first trsync's)
        mcu.serial.raw_send(&cmd, 0, reqclock as u64, &self.dispatch.trsyncs.borrow()[0].cq);
    }
}

/// trdispatch's serial side: kiln-serial's serialqueue of the trsync's MCU
/// and the trsync's command queue (a scripted session, the live replay:
/// the reader's fast reader calls)
struct TrdSerial {
    sq: Arc<kiln_serial::serialqueue::SerialQueue>,
    scripted: Option<Arc<kiln_serial::serialhdl::SerialReader>>,
    cq: CommandQueue,
    readers: std::sync::Mutex<Vec<(usize, Arc<kiln_serial::serialqueue::FastReader>)>>,
}

impl kiln_chelper::TrdispatchSerial for TrdSerial {
    fn add_fastreader(&self, fr: kiln_chelper::FastReaderRef) {
        let id = fr.id();
        let r = Arc::new(kiln_serial::serialqueue::FastReader {
            prefix: fr.prefix().to_vec(),
            func: Box::new(move |eventtime, data| fr.call(eventtime, data)),
        });
        self.readers.lock().unwrap().push((id, r.clone()));
        match &self.scripted {
            Some(s) => s.add_fastreader(r),
            None => self.sq.add_fastreader(r),
        }
    }
    fn rm_fastreader(&self, id: usize) {
        let mut rs = self.readers.lock().unwrap();
        if let Some(i) = rs.iter().position(|(k, _)| *k == id) {
            let (_, r) = rs.remove(i);
            match &self.scripted {
                Some(s) => s.rm_fastreader(&r),
                None => self.sq.rm_fastreader(&r),
            }
        }
    }
    fn clock_est(&self) -> (u64, f64, f64) {
        let ce = match &self.scripted {
            Some(s) => s.fast_clock_est(),
            None => self.sq.get_clock_est(),
        };
        (ce.conv_clock, ce.conv_time, ce.est_freq)
    }
    fn send_one(&self, msg: &[u8], min_clock: u64, req_clock: u64) {
        if let Some(s) = &self.scripted {
            s.fast_send(&self.cq, msg, min_clock, req_clock);
            return;
        }
        let mut qm = kiln_serial::serialqueue::QueueMessage::fill(msg);
        qm.min_clock = min_clock;
        qm.req_clock = req_clock;
        self.sq.send_batch(&self.cq, vec![qm]);
    }
}

// ---- the calls on the host's endstops (MCUs and steppers are the host's) ----

impl crate::printer::Host {
    pub fn mcu_arc(&self, m: usize) -> Arc<Mcu> {
        self.w.borrow().mcus[m].mcu.clone().expect("MCU connected")
    }

    /// The MCU_endstop of endstop e (Err: another chip's endstop)
    pub fn mcu_endstop(&self, e: usize) -> Result<Rc<McuEndstop>, String> {
        match &self.pkg_m1.endstops[e] {
            Endstop::Mcu(m) => Ok(m.clone()),
            Endstop::Other(what) => Err(format!("kiln-host: homing with {what} is not ported")),
            Endstop::Analog(_) => Err("kiln-host: a trigger_analog endstop has no MCU_endstop".to_string()),
            // HomingViaProbeHelper._raise_error
            Endstop::Probe => Err("Internal error. Can't home via HomingViaProbeHelper.".to_string()),
        }
    }

    /// `mcu_endstop.get_steppers()` (TriggerDispatch's, trsync order)
    pub fn endstop_steppers(&self, e: usize) -> Vec<usize> {
        match &self.pkg_m1.endstops[e] {
            Endstop::Mcu(m) => m.dispatch.get_steppers(),
            Endstop::Analog(a) => a.dispatch.get_steppers(),
            Endstop::Other(_) | Endstop::Probe => Vec::new(),
        }
    }

    /// `MCU_endstop.home_start(print_time, sample_time, sample_count,
    /// rest_time, triggered)`: the trigger completion
    pub fn home_start(
        &mut self,
        e: usize,
        print_time: f64,
        sample_time: f64,
        sample_count: i64,
        rest_time: f64,
        triggered: bool,
    ) -> Result<Completion, String> {
        if let Endstop::Analog(a) = &self.pkg_m1.endstops[e] {
            let a = a.clone();
            return self.ta_home_start(&a, print_time);
        }
        let es = self.mcu_endstop(e)?;
        let mcu = self.mcu_arc(es.mcu);
        let clock = mcu.clocksync.print_time_to_clock(print_time);
        let rest_ticks = mcu.clocksync.print_time_to_clock(print_time + rest_time) - clock;
        es.rest_ticks.set(rest_ticks);
        let trigger_completion = self.dispatch_start(&es.dispatch, print_time)?;
        let args = [
            es.oid.get().expect("endstop oid") as i64,
            clock,
            mcu.seconds_to_clock(sample_time),
            sample_count,
            rest_ticks,
            (triggered ^ es.invert) as i64,
            es.dispatch.trsyncs.borrow()[0].oid.get().expect("trsync oid") as i64,
            REASON_ENDSTOP_HIT,
        ];
        es.send_home(&mcu, &args, clock);
        Ok(trigger_completion)
    }

    /// live mode: the reactor completion of endstop e's trigger (set by
    /// home_start)
    pub fn trigger_rcomp(&self, e: usize) -> Option<kiln_reactor::Completion<bool>> {
        if let Endstop::Analog(a) = &self.pkg_m1.endstops[e] {
            return a.dispatch.trigger_rcomp.borrow().clone();
        }
        self.mcu_endstop(e).ok()?.dispatch.trigger_rcomp.borrow().clone()
    }

    /// `TriggerDispatch.start(print_time)`
    pub fn dispatch_start(&mut self, d: &TriggerDispatch, print_time: f64) -> Result<Completion, String> {
        let tc: Completion = Rc::new(Cell::new(None));
        *d.trigger_completion.borrow_mut() = Some(tc.clone());
        let trsyncs = d.trsyncs.borrow().clone();
        // ---- M ----
        // live mode: one reactor completion shared by the trsyncs (as
        // their shared trigger_completion), and each trsync's
        // register_serial_response(_handle_trsync_state)
        if crate::extras::live_m::is_live(self) {
            let rc = self.reactor.completion::<bool>();
            *d.trigger_rcomp.borrow_mut() = Some(rc.clone());
            for trsync in &trsyncs {
                *trsync.trigger_rcomp.borrow_mut() = Some(rc.clone());
                let m = self.mcu_arc(trsync.mcu);
                let oid = trsync.oid.get().expect("trsync oid") as i64;
                let (t2, m2) = (trsync.clone(), m.clone());
                let handler: crate::live::mcu::RespFn = Rc::new(move |_h, p| t2.handle_trsync_state(&m2, p));
                let pre = crate::extras::live_m::clock_hook(&m, "clock");
                crate::extras::live_m::register_response(self, trsync.mcu, "trsync_state", Some(oid), Some(pre), handler);
            }
        }
        // ---- M end ----
        let mut expire_timeout = trsync_timeout(&self.printer);
        if trsyncs.len() == 1 {
            expire_timeout = TRSYNC_SINGLE_MCU_TIMEOUT;
        }
        let n = trsyncs.len();
        for (i, trsync) in trsyncs.iter().enumerate() {
            let report_offset = i as f64 / n as f64;
            let oids: Vec<u32> = {
                let w = self.w.borrow();
                trsync.steppers.borrow().iter().map(|&s| w.steppers[s].oid.expect("stepper oid")).collect()
            };
            let mcu = self.mcu_arc(trsync.mcu);
            trsync.start(&mcu, &oids, print_time, report_offset, tc.clone(), expire_timeout)?;
        }
        d.td.start(REASON_HOST_REQUEST as u32);
        Ok(tc)
    }

    /// `MCU_endstop.home_wait(home_end_time)`: the trigger time, 0 if not
    /// triggered; Err: the command error's text
    pub fn home_wait(&mut self, e: usize, home_end_time: f64) -> Result<f64, String> {
        if let Endstop::Analog(a) = &self.pkg_m1.endstops[e] {
            let a = a.clone();
            return self.ta_home_wait(&a, home_end_time);
        }
        let es = self.mcu_endstop(e)?;
        let mcu = self.mcu_arc(es.mcu);
        let live = crate::extras::live_m::is_live(self);
        let d = &es.dispatch;
        self.dispatch_wait_end(d, home_end_time);
        let oid = es.oid.get().expect("endstop oid") as i64;
        es.send_home(&mcu, &[oid, 0, 0, 0, 0, 0, 0, 0], 0);
        let res = self.dispatch_stop(d)?;
        if res >= REASON_COMMS_TIMEOUT {
            return Err("Communication timeout during homing".into());
        }
        if res != REASON_ENDSTOP_HIT {
            return Ok(0.);
        }
        if !live {
            // is_fileoutput: the home end time, no endstop_query_state
            return Ok(home_end_time);
        }
        let params = self.endstop_query_state(&es, 0)?;
        let next_clock = mcu.clocksync.clock32_to_clock64(params.int("next_clock").unwrap_or(0) as u32) as i64;
        Ok(mcu.clocksync.clock_to_print_time((next_clock - es.rest_ticks.get()) as f64))
    }

    /// `TriggerDispatch.wait_end(end_time)`
    pub fn dispatch_wait_end(&mut self, d: &TriggerDispatch, home_end_time: f64) {
        let mcu = self.mcu_arc(d.mcu);
        let live = crate::extras::live_m::is_live(self);
        d.trsyncs.borrow()[0].set_home_end_time(&mcu, home_end_time);
        if live {
            // self._trigger_completion.wait()
            let rc = d.trigger_rcomp.borrow().clone();
            let tc = d.trigger_completion.borrow().clone();
            if let (Some(rc), Some(tc)) = (rc, tc) {
                while tc.get().is_none() {
                    if let Err(e) = rc.wait(self, kiln_reactor::NEVER) {
                        crate::printer::not_ported_pause_pub(&e);
                    }
                    if rc.test() {
                        break;
                    }
                }
            }
        } else if let Some(tc) = d.trigger_completion.borrow().as_ref() {
            // is_fileoutput: complete(True), then wait() returns at once
            tc.set(Some(true));
        }
    }

    /// `TriggerDispatch.stop()`: the trigger reason
    pub fn dispatch_stop(&mut self, d: &TriggerDispatch) -> Result<i64, String> {
        let live = crate::extras::live_m::is_live(self);
        d.td.stop();
        let res: Vec<i64> = if live {
            let trsyncs = d.trsyncs.borrow().clone();
            let mut res = Vec::new();
            for t in trsyncs {
                res.push(self.trsync_stop_live(&t)?);
            }
            res
        } else {
            d.trsyncs.borrow().iter().map(|t| t.stop()).collect()
        };
        Ok(match res.iter().find(|&&r| r >= REASON_COMMS_TIMEOUT) {
            Some(&r) => r,
            None => res[0],
        })
    }

    // ---- M ----
    /// `MCU_trsync.stop()` in live mode: the response unregistered, the
    /// trsync query, each stepper's note_homing_end; the trigger reason
    fn trsync_stop_live(&mut self, t: &Rc<McuTrsync>) -> Result<i64, String> {
        let oid = t.oid.get().expect("trsync oid") as i64;
        if t.response.get() {
            crate::extras::live_m::unregister_response(self, t.mcu, "trsync_state", Some(oid));
        }
        t.response.set(false);
        *t.trigger_completion.borrow_mut() = None;
        *t.trigger_rcomp.borrow_mut() = None;
        let m = self.mcu_arc(t.mcu);
        let cmd = crate::extras::live_m::encode(&m, "trsync_trigger oid=%c reason=%c", &[oid, REASON_HOST_REQUEST])?;
        let params = crate::extras::live_m::query(self, t.mcu, vec![cmd], "trsync_state", Some(oid), Some(&t.cq), 0, 0)?;
        let steppers = t.steppers.borrow().clone();
        for s in steppers {
            self.stepper_note_homing_end(s)?;
        }
        Ok(params.int("trigger_reason").unwrap_or(0))
    }

    /// The endstop's `_query_cmd.send([oid], minclock)` (live mode)
    fn endstop_query_state(&mut self, es: &McuEndstop, minclock: i64) -> Result<kiln_serial::serialhdl::Params, String> {
        let m = self.mcu_arc(es.mcu);
        let oid = es.oid.get().expect("endstop oid") as i64;
        let cmd = crate::extras::live_m::encode(&m, "endstop_query_state oid=%c", &[oid])?;
        let cq = es.dispatch.trsyncs.borrow()[0].cq.clone();
        crate::extras::live_m::query(self, es.mcu, vec![cmd], "endstop_state", Some(oid), Some(&cq), minclock as u64, 0)
    }
    // ---- M end ----

    /// `MCU_endstop.query_endstop(print_time)`: batch mode answers 0
    /// without a query
    pub fn query_endstop(&mut self, e: usize, print_time: f64) -> Result<i64, String> {
        if matches!(self.pkg_m1.endstops[e], Endstop::Probe) {
            // HomingViaProbeHelper.query_endstop: the probe's query_endstop
            // (probe_eddy_current's has no query_endstop_cb: False)
            let pe = self.probe_endstop();
            if matches!(self.pkg_m1.endstops[pe], Endstop::Analog(_)) {
                return Ok(0);
            }
            return self.query_endstop(pe, print_time);
        }
        let es = self.mcu_endstop(e)?;
        let mcu = self.mcu_arc(es.mcu);
        let clock = mcu.clocksync.print_time_to_clock(print_time);
        if !crate::extras::live_m::is_live(self) {
            // is_fileoutput: 0 without a query
            return Ok(0);
        }
        let params = self.endstop_query_state(&es, clock)?;
        Ok(params.int("pin_value").unwrap_or(0) ^ es.invert as i64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // mcu.py's line at the pin, with Kiln's 50 ms patch applied, and what
    // isn't a plain number (the pin's value then)
    #[test]
    fn trsync_timeout_from_mcu_py() {
        let pin = "class MCU_trsync:\n    pass\n\nTRSYNC_TIMEOUT = 0.025\nTRSYNC_SINGLE_MCU_TIMEOUT = 0.250\n";
        assert_eq!(parse_trsync_timeout(pin), Some(0.025));
        let patch = include_str!("../../../data/klipper-patches/0010-mcu-multi-MCU-homing-sync-timeout-50-ms-as-stock.patch");
        let new = patch.lines().find_map(|l| l.strip_prefix("+TRSYNC_TIMEOUT")).expect("the patch's + line");
        let patched = pin.replace("TRSYNC_TIMEOUT = 0.025", &format!("TRSYNC_TIMEOUT{new}"));
        assert_eq!(parse_trsync_timeout(&patched), Some(0.050));
        assert_eq!(parse_trsync_timeout("TRSYNC_TIMEOUT = 0.05  # comment\n"), Some(0.05));
        assert_eq!(parse_trsync_timeout("TRSYNC_SINGLE_MCU_TIMEOUT = 0.250\n"), None);
        assert_eq!(parse_trsync_timeout("TRSYNC_TIMEOUT = 25 / 1000.\n"), None);
        assert_eq!(parse_trsync_timeout(""), None);
    }
}
