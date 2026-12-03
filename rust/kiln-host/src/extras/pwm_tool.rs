//! extras/pwm_tool.py (stage 15): MCU_queued_pwm (a PWM pin whose
//! updates go through a syncemitter of the MCU's steppersync, in step
//! order with the motion, and are resent before maximum_mcu_duration
//! runs out from motion_queuing's flush callback) and its
//! PrinterOutputPin with SET_PIN. The config is kiln-config's shape
//! (modules/optional.rs pwm_tool_config); the object lives in package
//! O's runtime (pkg_o.rs Rt.pwm_tools).

use std::cell::{Cell, OnceCell};
use std::rc::Rc;
use std::sync::Arc;

use kiln_chelper::SyncEmitter;
use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::optional as sopt;
use kiln_config::printer::{Object, Printer};
use kiln_config::Error;
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::motion_queuing::ActivityNotes;
use kiln_motion::py;
use kiln_motion::CommandError;
use kiln_serial::mcu::Mcu;

use super::pkg_o::{self, Lookahead, Obj};
use crate::gcode::CResult;
use crate::load;
use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::mcu_pins::{py_int, McuIo};
use crate::printer::Host;
use crate::pyval::PyVal;

/// pwm_tool.MCU_queued_pwm
pub struct McuQueuedPwm {
    pub mcu: usize,
    pub pin: String,
    pub invert: bool,
    pub hardware_pwm: bool,
    pub cycle_time: f64,
    pub max_duration: f64,
    pub start_value: f64,
    pub shutdown_value: f64,
    pub oid: Cell<Option<u32>>,
    pub last_clock: Cell<i64>,
    pub last_value: Cell<i64>,
    /// _default_value: a float with hardware PWM (shutdown * PWM_MAX),
    /// an int with software PWM
    pub default_value: Cell<f64>,
    pub duration_ticks: Cell<i64>,
    pub pwm_max: Cell<f64>,
    pub set_cmd_tag: Cell<Option<i64>>,
    pub set_cmd_format: OnceCell<&'static str>,
    pub se: SyncEmitter<'static>,
}

impl McuQueuedPwm {
    // MCU_queued_pwm._build_config
    fn build_config(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        if py::truthy(self.max_duration) && self.start_value != self.shutdown_value {
            return Err(Error::config("Pin with max duration must have start value equal to shutdown value"));
        }
        // curtime = reactor.monotonic(); printtime = estimated_print_time
        self.last_clock.set(mcu.print_time_to_clock(mcu.print_time + 0.200)?);
        let cycle_ticks = mcu.seconds_to_clock(self.cycle_time)?;
        if cycle_ticks >= 1 << 31 {
            return Err(Error::config("PWM pin cycle time too large"));
        }
        self.duration_ticks.set(mcu.seconds_to_clock(self.max_duration)?);
        if self.duration_ticks.get() >= 1 << 31 {
            return Err(Error::config("PWM pin max duration too large"));
        }
        // (duration_ticks: motion_queuing.register_flush_callback, at
        // klippy:connect in kiln-host: load_config_prefix)
        let what = format!("pwm_tool {}", self.pin);
        if self.hardware_pwm {
            let pwm_max = mcu.get_constant_float("PWM_MAX")?;
            self.pwm_max.set(pwm_max);
            self.default_value.set(self.shutdown_value * pwm_max);
            // "%d" of the floats: int()
            let config = format!(
                "config_pwm_out oid={{oid}} pin={} cycle_ticks={} value={} default_value={} max_duration={}",
                self.pin,
                cycle_ticks,
                py_int(self.start_value * pwm_max)?,
                py_int(self.default_value.get())?,
                self.duration_ticks.get()
            );
            self.last_value.set(py_int(self.start_value * pwm_max + 0.5)?);
            let restart = format!("queue_pwm_out oid={{oid}} clock={} value={}", self.last_clock.get(), self.last_value.get());
            let _ = self.set_cmd_format.set("queue_pwm_out oid=%c clock=%u value=%hu");
            return Ok(GenCmd::new(&what, config, restart, false, 0));
        }
        // Software PWM
        if !(self.shutdown_value == 0. || self.shutdown_value == 1.) {
            return Err(Error::config("shutdown value must be 0.0 or 1.0 on soft pwm"));
        }
        let mut g = GenCmd::new(
            &what,
            format!(
                "config_digital_out oid={{oid}} pin={} value={} default_value={} max_duration={}",
                self.pin,
                (self.start_value >= 1.0) as i32,
                (self.shutdown_value >= 0.5) as i32,
                self.duration_ticks.get()
            ),
            String::new(),
            false,
            0,
        );
        self.default_value.set(((self.shutdown_value >= 0.5) as i64 * cycle_ticks) as f64);
        g.config.push(format!("set_digital_out_pwm_cycle oid={{oid}} cycle_ticks={cycle_ticks}"));
        self.pwm_max.set(cycle_ticks as f64);
        self.last_value.set(py_int(self.start_value * self.pwm_max.get() + 0.5)?);
        g.restart = Vec::new();
        g.init = vec![format!("queue_digital_out oid={{oid}} clock={} on_ticks={}", self.last_clock.get(), self.last_value.get())];
        let _ = self.set_cmd_format.set("queue_digital_out oid=%c clock=%u on_ticks=%u");
        Ok(g)
    }

    // MCU_queued_pwm._send_update(clock, val)
    fn send_update(&self, io: &dyn McuIo, notes: &ActivityNotes, clock: i64, val: i64) {
        let clock = self.last_clock.get().max(clock);
        self.last_clock.set(clock);
        self.last_value.set(val);
        let tag = self.set_cmd_tag.get().expect("pwm_tool: connected");
        let oid = self.oid.get().expect("pwm_tool: no oid");
        let data = [(tag & 0xffffffff) as u32, oid, (clock & 0xffffffff) as u32, val as u32];
        self.se.queue_msg(clock as u64, &data);
        // Notify toolhead so that it will flush this update
        let mut wakeclock = clock;
        if self.last_value.get() as f64 != self.default_value.get() {
            // Continue flushing to resend time
            wakeclock += self.duration_ticks.get();
        }
        let wake_print_time = io.clock_to_print_time(wakeclock as f64);
        notes.note(wake_print_time);
    }

    // MCU_queued_pwm._gen_intermediate_updates(clock)
    fn gen_intermediate_updates(&self, io: &dyn McuIo, notes: &ActivityNotes, clock: i64) {
        if self.last_value.get() as f64 == self.default_value.get() {
            return;
        }
        while clock >= self.last_clock.get() + self.duration_ticks.get() {
            self.send_update(io, notes, self.last_clock.get() + self.duration_ticks.get(), self.last_value.get());
        }
    }

    // MCU_queued_pwm.set_pwm(print_time, value)
    pub fn set_pwm(&self, io: &dyn McuIo, notes: &ActivityNotes, print_time: f64, mut value: f64) -> Result<(), CommandError> {
        py_int(print_time).map_err(|e| crate::gcode::internal(e.msg))?;
        let clock = io.print_time_to_clock(print_time);
        if self.invert {
            value = 1. - value;
        }
        let v = py_int(py::max2(0., py::min2(1., value)) * self.pwm_max.get() + 0.5).map_err(|e| crate::gcode::internal(e.msg))?;
        if py::truthy(self.duration_ticks.get() as f64) {
            self.gen_intermediate_updates(io, notes, clock - 1);
        }
        self.send_update(io, notes, clock, v);
        Ok(())
    }

    // MCU_queued_pwm._flush_notification(must_flush_time, max_step_gen_time)
    pub fn flush_notification(&self, io: &dyn McuIo, notes: &ActivityNotes, must_flush_time: f64) {
        let clock = io.print_time_to_clock(must_flush_time);
        self.gen_intermediate_updates(io, notes, clock);
    }
}

impl McuObject for McuQueuedPwm {
    fn gen_cmd(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        self.build_config(mcu)
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    // the command tag _build_config looks up (lookup_command(...,
    // cq=cmd_queue).get_command_tag())
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        let Some(f) = self.set_cmd_format.get() else { return Ok(()) };
        let tag = mcu.serial.get_msgparser().lookup_msgid(f).map_err(|e| e.0)?;
        self.set_cmd_tag.set(Some(tag));
        Ok(())
    }
}

/// pwm_tool.PrinterOutputPin (Rt.pwm_tools)
pub struct PwmTool {
    pub pin_name: String,
    pub mcu: usize,
    pub mcu_pin: Rc<McuQueuedPwm>,
    pub scale: f64,
    pub last_print_time: f64,
    pub last_value: f64,
}

impl PwmTool {
    // PrinterOutputPin.get_status
    pub fn get_status(&self) -> PyVal {
        PyVal::dict(vec![("value", PyVal::Float(self.last_value))])
    }

    // PrinterOutputPin._set_pin(print_time, value)
    pub fn set_pin(&mut self, io: &dyn McuIo, notes: &ActivityNotes, print_time: f64, value: f64) -> Result<(), CommandError> {
        if value == self.last_value {
            return Ok(());
        }
        let print_time = py::max2(print_time, self.last_print_time);
        self.mcu_pin.set_pwm(io, notes, print_time, value)?;
        self.last_value = value;
        self.last_print_time = print_time;
        Ok(())
    }
}

// pwm_tool.load_config_prefix (PrinterOutputPin.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sopt::pwm_tool_config(p, config)?;
    let mcu = load::mcu_index(p, &c.mcu)?;
    // MCU_queued_pwm.__init__: motion_queuing.allocate_syncemitter(mcu,
    // config.get_name(), alloc_stepcompress=False), after the steppers
    // made so far
    let se = {
        let b = load::build(p);
        let mut b = b.borrow_mut();
        b.sync_steppers(p)?;
        let mut w = b.w.borrow_mut();
        let mgr = w.mgr;
        if w.mcus[mcu].ss.is_none() {
            w.mcus[mcu].ss = Some(mgr.alloc_steppersync());
        }
        let ss = w.mcus[mcu].ss.unwrap();
        ss.alloc_syncemitter(config.get_name(), false).ok_or_else(|| load::not_ported("steppersync_alloc_syncemitter failed"))?
    };
    let (mut start, mut shutdown) = (c.last_value, c.shutdown_value);
    if c.invert {
        start = 1. - start;
        shutdown = 1. - shutdown;
    }
    let o = Rc::new(McuQueuedPwm {
        mcu,
        pin: c.pin.clone(),
        invert: c.invert,
        hardware_pwm: c.hardware_pwm,
        cycle_time: c.cycle_time,
        max_duration: c.max_mcu_duration,
        start_value: py::max2(0., py::min2(1., start)),
        shutdown_value: py::max2(0., py::min2(1., shutdown)),
        oid: Cell::new(None),
        last_clock: Cell::new(0),
        last_value: Cell::new(0),
        default_value: Cell::new(0.),
        duration_ticks: Cell::new(0),
        pwm_max: Cell::new(0.),
        set_cmd_tag: Cell::new(None),
        set_cmd_format: OnceCell::new(),
        se,
    });
    load::register_gen(p, mcu, o.clone());
    let rt = pkg_o::rt(p);
    let i = {
        let mut r = rt.borrow_mut();
        let i = r.pwm_tools.len();
        r.pwm_tools.push(PwmTool { pin_name: c.pin_name.clone(), mcu, mcu_pin: o, scale: c.scale, last_print_time: 0., last_value: c.last_value });
        r.objs.push((config.get_name().to_string(), Obj::PwmTool(i)));
        i
    };
    p.gcode.set_mux_handler("SET_PIN", &kiln_config::PyVal::Str(c.pin_name.clone()), kiln_config::gcode_commands::Cmd::Ported("SET_PIN pwm_tool"))?;
    // the lookahead hook (package O's connect); the flush callback
    // _build_config registers when the pin has a maximum duration
    load::on_with(p, "klippy:connect", move |h, _| {
        pkg_o::connect(h);
        let rt = h.pkg_o.rt.clone();
        if rt.borrow().pwm_tools[i].mcu_pin.duration_ticks.get() != 0 {
            h.mh.th.flush_callbacks.push(Box::new(move |must_flush_time, _max_step_gen_time| {
                let r = rt.borrow();
                let t = &r.pwm_tools[i];
                t.mcu_pin.flush_notification(&*r.mcus[t.mcu], &r.notes, must_flush_time);
            }));
        }
        Ok(())
    });
    Ok(Rc::new(c))
}

/// PrinterOutputPin.cmd_SET_PIN
pub fn cmd_set_pin(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let (i, scale) = {
        let r = h.pkg_o.rt.borrow();
        let i = pkg_o::mux_index(h, &r.pwm_tools, |o| &o.pin_name)?;
        (i, r.pwm_tools[i].scale)
    };
    // Read requested value
    let check = Check { minval: Some(Num::F(0.)), maxval: Some(Num::F(scale)), ..Check::NONE };
    let value = gcmd.get_float("VALUE", None, check)?.unwrap_or(0.);
    let value = value / scale;
    // Obtain print_time and apply requested settings
    pkg_o::register_lookahead_callback(h, Lookahead::PwmTool { i, value });
    Ok(())
}
