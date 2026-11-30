//! State the toolhead's callbacks reach into while it runs (klippy objects
//! the planner calls back): the steppers, their enable lines
//! (stepper_enable.py), the trapqs, motion_queuing's flush callbacks
//! (stepper.py `_check_active`), the lookahead callbacks (extruder.py's
//! pressure advance change) and the boards. Plus the four trait objects
//! kiln-motion's ToolHead takes: the chelper sink, the reactor (its clock
//! and the planner's timers; the toolhead pauses through the Host), the
//! MCU clock and the observer.


pub use kiln_reactor::guard::Guarded;
use std::collections::HashMap;
use std::rc::Rc;
use std::sync::Arc;

use kiln_chelper::{QueuedMessage, StepperKinematics, SteppersyncMgr, StepperSync, TrapQ};
use kiln_motion::reactor::{McuClock, Reactor, TimerCell};
use kiln_motion::sink::{MoveSink, TrapqId, TrapqMove};
use kiln_motion::toolhead::ToolheadObserver;
use kiln_serial::mcu::Mcu;
use kiln_serial::serialqueue::{CommandQueue, QueueMessage, SerialQueue};

use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::mcu_pins::McuDigitalOut;
use crate::printer::Host;
use crate::stepper::McuStepper;

/// kiln-host's reactor (kiln-reactor with the Host as its root)
pub type HostReactor = kiln_reactor::Reactor<Host>;

/// stepper.py `MCU_stepper`'s config callback (`_build_config`): the
/// config text at connect, the oid, then stepcompress_fill with the
/// command tags
pub struct StepperGen {
    pub w: Rc<Guarded<Shared>>,
    pub stepper: usize,
}

impl McuObject for StepperGen {
    fn gen_cmd(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        let mut w = self.w.borrow_mut();
        let s = &mut w.steppers[self.stepper];
        let (c, r) = s.build_config_text(&|n| mcu.constant_or_0(n), mcu.freq);
        Ok(GenCmd::new(&s.name, c, r, false, 0))
    }
    fn set_oid(&self, oid: u32) {
        self.w.borrow_mut().steppers[self.stepper].oid = Some(oid);
    }
    /// `_build_config`'s chelper part (stepcompress_fill) and the command
    /// lookups it makes
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        let w = self.w.borrow();
        let s = &w.steppers[self.stepper];
        let mp = mcu.serial.get_msgparser();
        let tag = |f: &str| mp.lookup_msgid(f).map(|t| (t & 0xffffffff) as i32).map_err(|e| e.0);
        let step_tag = tag("queue_step oid=%c interval=%u count=%hu add=%hi")?;
        let dir_tag = tag("set_next_step_dir oid=%c dir=%c")?;
        tag("reset_step_clock oid=%c clock=%u")?;
        tag("stepper_get_position oid=%c")?;
        s.fill(w.mcus[s.mcu].freq, step_tag, dir_tag);
        Ok(())
    }
}

/// stepper_enable.py `StepperEnablePin` + `EnableTracking`
pub struct EnableLine {
    pub stepper: usize,
    /// None: no enable line (always enabled, enable_count 9999)
    pub pin: Option<usize>,
    pub is_enabled: bool,
}

pub struct EnablePin {
    pub out: Rc<McuDigitalOut>,
    pub enable_count: i32,
    pub is_dedicated: bool,
}

/// One board at runtime.
pub struct McuRt {
    pub name: String,
    pub freq: f64,
    pub mcu: Option<Arc<Mcu>>,
    /// motion_queuing's steppersync for this MCU (allocated at its first
    /// stepper, as _lookup_steppersync)
    pub ss: Option<StepperSync<'static>>,
}

pub struct Shared {
    pub mgr: &'static SteppersyncMgr,
    pub mcus: Vec<McuRt>,
    pub steppers: Vec<McuStepper>,
    /// stepper_enable.enable_lines, in registration order
    pub enable_lines: Vec<EnableLine>,
    pub enable_pins: Vec<EnablePin>,
    /// motion_queuing.flush_callbacks after the toolhead's: the steppers
    /// with a registered `_check_active`, in list order
    pub active_cbs: Vec<usize>,
    /// motion_queuing.trapqs (TrapqId order)
    pub trapqs: Vec<Rc<TrapQ>>,
    /// register_lookahead_callback(id) -> extruder_set_pressure_advance
    pub pa_cbs: HashMap<u64, (Rc<StepperKinematics>, f64, f64)>,
    pub next_cb_id: u64,
    /// the planner's internal error (a shutdown)
    pub shutdown_msg: Option<String>,
    /// the toolhead:sync_print_time handlers (idle_timeout), sent from
    /// inside the planner without a context
    pub sync_print_time: Vec<kiln_config::printer::CtxHandler>,
}

impl Shared {
    pub fn stepper_by_name(&self, name: &str) -> Option<usize> {
        self.steppers.iter().position(|s| s.name == name)
    }

    pub fn enable_line(&self, stepper: usize) -> usize {
        self.enable_lines.iter().position(|e| e.stepper == stepper).expect("enable line")
    }

    /// `MCU_digital_out.set_digital(print_time, value)` of an enable pin
    fn set_digital(&mut self, pin: usize, print_time: f64, value: bool) {
        let out = &self.enable_pins[pin].out;
        let mcu = self.mcus[out.mcu].mcu.as_deref().expect("MCU connected");
        // the toolhead's print times are finite
        out.set_digital(mcu, print_time, value).expect("enable pin: set_digital");
    }

    /// StepperEnablePin.set_enable
    fn pin_set_enable(&mut self, pin: Option<usize>, print_time: f64) {
        let Some(p) = pin else { return };
        if self.enable_pins[p].enable_count == 0 {
            self.set_digital(p, print_time, true);
        }
        self.enable_pins[p].enable_count += 1;
    }

    /// StepperEnablePin.set_disable
    fn pin_set_disable(&mut self, pin: Option<usize>, print_time: f64) {
        let Some(p) = pin else { return };
        self.enable_pins[p].enable_count -= 1;
        if self.enable_pins[p].enable_count == 0 {
            self.set_digital(p, print_time, false);
        }
    }

    /// EnableTracking.motor_enable(print_time)
    pub fn motor_enable(&mut self, line: usize, print_time: f64, reactor: &HostReactor) {
        if self.enable_lines[line].is_enabled {
            return;
        }
        let s = self.enable_lines[line].stepper;
        // callbacks: tmc.py _handle_stepper_enable
        if self.steppers[s].has_tmc {
            tmc_enable_callback(reactor, s, true);
        }
        self.pin_set_enable(self.enable_lines[line].pin, print_time);
        self.enable_lines[line].is_enabled = true;
    }

    /// EnableTracking.motor_disable(print_time)
    pub fn motor_disable(&mut self, line: usize, print_time: f64, reactor: &HostReactor) {
        if !self.enable_lines[line].is_enabled {
            return;
        }
        let s = self.enable_lines[line].stepper;
        if self.steppers[s].has_tmc {
            tmc_enable_callback(reactor, s, false);
        }
        self.pin_set_disable(self.enable_lines[line].pin, print_time);
        self.enable_lines[line].is_enabled = false;
        // Enable stepper on future stepper movement
        self.add_active_callback(s);
    }

    /// MCU_stepper.add_active_callback (the callback is always the enable
    /// line's motor_enable): register `_check_active` at the end of
    /// motion_queuing's flush callbacks
    pub fn add_active_callback(&mut self, stepper: usize) {
        if !self.active_cbs.contains(&stepper) {
            self.active_cbs.push(stepper);
        }
    }

    /// The flush callbacks `_check_active` of every stepper waiting for
    /// activity, over a snapshot of the list as Python iterates it.
    pub fn check_active_all(&mut self, max_step_gen_time: f64, reactor: &HostReactor) {
        let snapshot = self.active_cbs.clone();
        for s in snapshot {
            let ret = self.steppers[s].check_active(max_step_gen_time);
            if ret == 0. {
                // Stepper motor still not active
                continue;
            }
            // Motor is active, disable future checking
            self.active_cbs.retain(|&x| x != s);
            let line = self.enable_line(s);
            self.motor_enable(line, ret, reactor);
        }
    }
}

// ---- the ToolHead's trait objects ----

/// chelper: trapq.c, steppersync (rust/kiln-chelper)
pub struct ChelperSink {
    pub w: Rc<Guarded<Shared>>,
}

impl MoveSink for ChelperSink {
    fn trapq_alloc(&mut self, id: TrapqId) {
        let mut w = self.w.borrow_mut();
        assert_eq!(id.0, w.trapqs.len(), "trapq ids in allocation order");
        w.trapqs.push(TrapQ::new());
    }
    fn trapq_append(&mut self, tq: TrapqId, m: &TrapqMove) {
        let w = self.w.borrow();
        w.trapqs[tq.0].append(
            m.print_time, m.accel_t, m.cruise_t, m.decel_t, m.start_pos, m.axes_r, m.start_v, m.cruise_v,
            m.accel,
        );
    }
    fn trapq_set_position(&mut self, tq: TrapqId, print_time: f64, pos: [f64; 3]) {
        self.w.borrow().trapqs[tq.0].set_position(print_time, pos);
    }
    fn trapq_finalize_moves(&mut self, tq: TrapqId, print_time: f64, clear_history_time: f64) {
        self.w.borrow().trapqs[tq.0].finalize_moves(print_time, clear_history_time);
    }
    fn gen_steps(&mut self, flush_time: f64, step_gen_time: f64, clear_history_time: f64) -> Result<(), String> {
        let w = self.w.borrow();
        match w.mgr.gen_steps(flush_time, step_gen_time, clear_history_time) {
            Ok(()) => Ok(()),
            Err(se) => {
                let name = w
                    .steppers
                    .iter()
                    .find(|s| s.se.as_ptr() == se.as_ptr())
                    .map(|s| s.name.clone())
                    .unwrap_or_else(|| "?".into());
                Err(name)
            }
        }
    }
    /// motion_queuing.check_step_generation_scan_windows: every
    /// syncemitter (allocation order) whose kinematics has a trapq
    fn scan_windows(&self) -> Vec<(f64, f64)> {
        let w = self.w.borrow();
        let mut v = Vec::new();
        for s in &w.steppers {
            let sk = s.se.stepper_kinematics_ptr();
            if sk.is_null() {
                continue;
            }
            let tq = unsafe { kiln_chelper::ffi::itersolve_get_trapq(sk) };
            if tq.is_null() {
                continue;
            }
            unsafe {
                v.push((
                    kiln_chelper::ffi::itersolve_get_gen_steps_pre_active(sk),
                    kiln_chelper::ffi::itersolve_get_gen_steps_post_active(sk),
                ));
            }
        }
        v
    }
}

/// tmc.py `_handle_stepper_enable`: `reactor.register_callback(
/// enable_disable_cb)` (extras/tmc.rs runs it)
fn tmc_enable_callback(reactor: &HostReactor, stepper: usize, is_enable: bool) {
    reactor.register_callback("enable_disable_cb", move |h: &mut Host, _| h.tmc_enable_disable_cb(stepper, is_enable), kiln_reactor::NOW);
}

/// The reactor as the toolhead sees it: the clock and the priming timer.
/// The toolhead's pauses go through the Host (kiln_motion::toolhead's
/// functions over ThHost), never through here.
pub struct PlannerReactor {
    pub reactor: HostReactor,
    pub priming: Option<kiln_reactor::Timer<Host>>,
}

impl Reactor for PlannerReactor {
    fn monotonic(&mut self) -> f64 {
        self.reactor.monotonic()
    }
    fn pause(&mut self, waketime: f64) -> f64 {
        panic!("kiln-host: the toolhead paused inside &mut ToolHead (until {waketime}); its pauses go through the Host")
    }
    fn register_priming_timer(&mut self, waketime: TimerCell) {
        let t = self.reactor.register_timer_cell(
            "_priming_handler",
            Rc::new(|h: &mut Host, eventtime| h.mh.th.priming_timer_callback(eventtime)),
            waketime.0,
        );
        self.priming = Some(t);
    }
    fn unregister_priming_timer(&mut self) {
        if let Some(t) = self.priming.take() {
            self.reactor.unregister_timer(&t);
        }
    }
}

/// mcu.py in batch mode: estimated_print_time 0, file output
pub struct BatchClock;

impl McuClock for BatchClock {
    fn estimated_print_time(&self, _eventtime: f64) -> f64 {
        0.
    }
    fn is_fileoutput(&self) -> bool {
        true
    }
}

/// klippy events the toolhead sends, and its lookahead callbacks
pub struct HostObserver {
    pub w: Rc<Guarded<Shared>>,
}

impl ToolheadObserver for HostObserver {
    /// printer.send_event("toolhead:sync_print_time", curtime,
    /// est_print_time, print_time)
    fn sync_print_time(&mut self, curtime: f64, est_print_time: f64, print_time: f64) {
        let hs = self.w.borrow().sync_print_time.clone();
        if hs.is_empty() {
            return;
        }
        use kiln_config::printer::EventArg::Val;
        use kiln_config::PyVal::Float;
        let args = [Val(Float(curtime)), Val(Float(est_print_time)), Val(Float(print_time))];
        for h in hs {
            if let Err(e) = h(&mut (), &args) {
                kiln_serial::log::error(&format!("toolhead:sync_print_time: {}", e.msg));
            }
        }
    }
    fn lookahead_callback(&mut self, id: u64, print_time: f64) {
        let cb = self.w.borrow_mut().pa_cbs.remove(&id);
        if let Some((sk, pa, smooth)) = cb {
            sk.set_pressure_advance(print_time, pa, smooth);
        }
    }
    fn shutdown(&mut self, msg: &str) {
        kiln_serial::log::error(&format!("Transition to shutdown state: {msg}"));
        self.w.borrow_mut().shutdown_msg = Some(msg.to_string());
    }
}

/// steppersync's batches to the MCU's serialqueue (serialqueue_send_batch
/// on steppersync's own command queue)
pub fn movequeue_sink(sq: Arc<SerialQueue>) -> impl FnMut(&[QueuedMessage]) + 'static {
    let cq = CommandQueue::alloc();
    move |msgs: &[QueuedMessage]| {
        let v: Vec<QueueMessage> = msgs
            .iter()
            .map(|m| {
                let mut qm = QueueMessage::fill(m.bytes());
                qm.min_clock = m.min_clock;
                qm.req_clock = m.req_clock;
                qm
            })
            .collect();
        sq.send_batch(&cq, v);
    }
}
