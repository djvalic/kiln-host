//! extras/pwm_cycle_time.py (stage 15): MCU_pwm_cycle (a software PWM
//! pin whose cycle time SET_PIN can change) and PrinterOutputPWMCycle
//! with its SET_PIN. The config is kiln-config's shape
//! (modules/optional.rs pwm_cycle_time_config); the object lives in
//! package O's runtime (pkg_o.rs Rt.pwm_cycles), SET_PIN's lookahead
//! callback calls `_set_pin` at the move's print time as klippy's lambda.

use std::cell::{Cell, OnceCell};
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::optional as sopt;
use kiln_config::printer::{Object, Printer};
use kiln_config::Error;
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;
use kiln_motion::CommandError;
use kiln_serial::mcu::Mcu;
use kiln_serial::serialqueue::CommandQueue;

use super::pkg_o::{self, Lookahead, Obj, MIN_SCHEDULE_TIME};
use crate::gcode::{cerr, CResult};
use crate::load;
use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::mcu_pins::{py_int, McuCommand, McuIo};
use crate::printer::Host;
use crate::pyval::PyVal;

/// mcu.MAX_NOMINAL_DURATION (MCU.max_nominal_duration())
const MAX_NOMINAL_DURATION: f64 = 3.0;

/// pwm_cycle_time.MCU_pwm_cycle
pub struct McuPwmCycle {
    pub mcu: usize,
    pub pin: String,
    pub invert: bool,
    pub cycle_time: f64,
    pub start_value: f64,
    pub shutdown_value: f64,
    pub oid: Cell<Option<u32>>,
    pub last_clock: Cell<i64>,
    pub cycle_ticks: Cell<i64>,
    /// the MCU's CLOCK_FREQ (seconds_to_clock), from `_build_config`
    pub mcu_freq: Cell<f64>,
    /// `_set_cmd`, `_set_cycle_ticks`: one command queue
    /// (alloc_command_queue)
    pub set_cmd: OnceCell<McuCommand>,
    pub set_cycle_ticks: OnceCell<McuCommand>,
}

impl McuPwmCycle {
    // MCU_pwm_cycle.__init__(pin_params, cycle_time, start_value,
    // shutdown_value)
    pub fn new(mcu: usize, pin: &str, invert: bool, cycle_time: f64, mut start_value: f64, mut shutdown_value: f64) -> Rc<McuPwmCycle> {
        if invert {
            start_value = 1. - start_value;
            shutdown_value = 1. - shutdown_value;
        }
        Rc::new(McuPwmCycle {
            mcu,
            pin: pin.to_string(),
            invert,
            cycle_time,
            start_value: py::max2(0., py::min2(1., start_value)),
            shutdown_value: py::max2(0., py::min2(1., shutdown_value)),
            oid: Cell::new(None),
            last_clock: Cell::new(0),
            cycle_ticks: Cell::new(0),
            mcu_freq: Cell::new(0.),
            set_cmd: OnceCell::new(),
            set_cycle_ticks: OnceCell::new(),
        })
    }

    // MCU_pwm_cycle._build_config
    fn build_config(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        self.mcu_freq.set(mcu.freq);
        // curtime = reactor.monotonic(); printtime = estimated_print_time
        self.last_clock.set(mcu.print_time_to_clock(mcu.print_time + 0.200)?);
        let cycle_ticks = mcu.seconds_to_clock(self.cycle_time)?;
        if !(self.shutdown_value == 0. || self.shutdown_value == 1.) {
            return Err(Error::config("shutdown value must be 0.0 or 1.0 on soft pwm"));
        }
        if cycle_ticks >= 1 << 31 {
            return Err(Error::config("PWM pin cycle time too large"));
        }
        let config = vec![
            format!(
                "config_digital_out oid={{oid}} pin={} value={} default_value={} max_duration={}",
                self.pin,
                (self.start_value >= 1.0) as i32,
                (self.shutdown_value >= 0.5) as i32,
                0
            ),
            format!("set_digital_out_pwm_cycle oid={{oid}} cycle_ticks={cycle_ticks}"),
        ];
        self.cycle_ticks.set(cycle_ticks);
        let svalue = py_int(self.start_value * cycle_ticks as f64 + 0.5)?;
        let init = vec![format!("queue_digital_out oid={{oid}} clock={} on_ticks={}", self.last_clock.get(), svalue)];
        let cq = CommandQueue::alloc();
        let _ = self.set_cmd.set(McuCommand::with_cq("queue_digital_out oid=%c clock=%u on_ticks=%u", cq.clone()));
        let _ = self.set_cycle_ticks.set(McuCommand::with_cq("set_digital_out_pwm_cycle oid=%c cycle_ticks=%u", cq));
        let mut g = GenCmd::new(&format!("pwm_cycle {}", self.pin), String::new(), String::new(), true, 1);
        g.config = config;
        g.restart = Vec::new();
        g.init = init;
        Ok(g)
    }

    // MCU_pwm_cycle.set_pwm_cycle(print_time, value, cycle_time)
    pub fn set_pwm_cycle(&self, io: &dyn McuIo, print_time: f64, mut value: f64, cycle_time: f64) -> Result<(), CommandError> {
        py_int(print_time).map_err(|e| crate::gcode::internal(e.msg))?;
        let clock = io.print_time_to_clock(print_time);
        let minclock = self.last_clock.get();
        let oid = self.oid.get().expect("pwm_cycle: no oid (MCU not configured)") as i64;
        // Send updated cycle_time if necessary
        let cycle_ticks = py_int(cycle_time * self.mcu_freq.get()).map_err(|e| crate::gcode::internal(e.msg))?;
        if cycle_ticks != self.cycle_ticks.get() {
            if cycle_ticks >= 1 << 31 {
                return Err(cerr("PWM cycle time too large"));
            }
            let cmd = self.set_cycle_ticks.get().expect("pwm_cycle: not configured");
            io.send(cmd, &[oid, cycle_ticks], minclock as u64, clock as u64);
            self.cycle_ticks.set(cycle_ticks);
        }
        // Send pwm update
        if self.invert {
            value = 1. - value;
        }
        let v = py_int(py::max2(0., py::min2(1., value)) * self.cycle_ticks.get() as f64 + 0.5).map_err(|e| crate::gcode::internal(e.msg))?;
        let cmd = self.set_cmd.get().expect("pwm_cycle: not configured");
        io.send(cmd, &[oid, clock, v], self.last_clock.get() as u64, clock as u64);
        self.last_clock.set(clock);
        Ok(())
    }
}

impl McuObject for McuPwmCycle {
    fn gen_cmd(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        self.build_config(mcu)
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        for c in [self.set_cmd.get(), self.set_cycle_ticks.get()].into_iter().flatten() {
            c.lookup(mcu)?;
        }
        Ok(())
    }
}

/// pwm_cycle_time.PrinterOutputPWMCycle (Rt.pwm_cycles)
pub struct PwmCycle {
    pub pin_name: String,
    pub mcu: usize,
    pub mcu_pin: Rc<McuPwmCycle>,
    pub scale: f64,
    pub last_print_time: f64,
    pub last_value: f64,
    pub last_cycle_time: f64,
    pub default_cycle_time: f64,
}

impl PwmCycle {
    // PrinterOutputPWMCycle.get_status
    pub fn get_status(&self) -> PyVal {
        PyVal::dict(vec![("value", PyVal::Float(self.last_value))])
    }

    // PrinterOutputPWMCycle._set_pin(print_time, value, cycle_time)
    pub fn set_pin(&mut self, io: &dyn McuIo, print_time: f64, value: f64, cycle_time: f64) -> Result<(), CommandError> {
        if value == self.last_value && cycle_time == self.last_cycle_time {
            return Ok(());
        }
        let min_sched_time = MIN_SCHEDULE_TIME;
        let print_time = py::max2(print_time, self.last_print_time + min_sched_time);
        self.mcu_pin.set_pwm_cycle(io, print_time, value, cycle_time)?;
        self.last_value = value;
        self.last_cycle_time = cycle_time;
        self.last_print_time = print_time;
        Ok(())
    }
}

// pwm_cycle_time.load_config_prefix (PrinterOutputPWMCycle.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sopt::pwm_cycle_time_config(p, config)?;
    let mcu = load::mcu_index(p, &c.mcu)?;
    let o = McuPwmCycle::new(mcu, &c.pin, c.invert, c.cycle_time, c.last_value, c.shutdown_value);
    load::register_gen(p, mcu, o.clone());
    let rt = pkg_o::rt(p);
    {
        let mut r = rt.borrow_mut();
        let i = r.pwm_cycles.len();
        r.pwm_cycles.push(PwmCycle {
            pin_name: c.pin_name.clone(),
            mcu,
            mcu_pin: o,
            scale: c.scale,
            last_print_time: 0.,
            last_value: c.last_value,
            last_cycle_time: c.cycle_time,
            default_cycle_time: c.cycle_time,
        });
        r.objs.push((config.get_name().to_string(), Obj::PwmCycle(i)));
    }
    p.gcode.set_mux_handler("SET_PIN", &kiln_config::PyVal::Str(c.pin_name.clone()), kiln_config::gcode_commands::Cmd::Ported("SET_PIN pwm_cycle_time"))?;
    // the lookahead hook (package O's connect)
    load::on(p, "klippy:connect", |h, _| {
        pkg_o::connect(h);
        Ok(())
    });
    Ok(Rc::new(c))
}

/// PrinterOutputPWMCycle.cmd_SET_PIN
pub fn cmd_set_pin(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let (i, scale, default_cycle_time) = {
        let r = h.pkg_o.rt.borrow();
        let i = pkg_o::mux_index(h, &r.pwm_cycles, |o| &o.pin_name)?;
        (i, r.pwm_cycles[i].scale, r.pwm_cycles[i].default_cycle_time)
    };
    // Read requested value
    let check = Check { minval: Some(Num::F(0.)), maxval: Some(Num::F(scale)), ..Check::NONE };
    let value = gcmd.get_float("VALUE", None, check)?.unwrap_or(0.);
    let value = value / scale;
    let max_duration = MAX_NOMINAL_DURATION;
    let check = Check { above: Some(Num::F(0.)), maxval: Some(Num::F(max_duration)), ..Check::NONE };
    let cycle_time = gcmd.get_float("CYCLE_TIME", Some(Some(default_cycle_time)), check)?.unwrap_or(default_cycle_time);
    // Obtain print_time and apply requested settings
    pkg_o::register_lookahead_callback(h, Lookahead::PwmCycle { i, value, cycle_time });
    Ok(())
}
