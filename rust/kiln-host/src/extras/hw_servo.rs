//! Batch hw: extras/servo.py's PrinterServo (SET_SERVO). The config reads
//! and the angle and width maths are kiln-config's (modules/hw.rs
//! `servo_config`, `Servo::pwm_from_*`); the object lives in package O's
//! runtime (pkg_o.rs Rt.servos), as its GCodeRequestQueue's callback
//! `_set_pwm` runs inside the planner's flush.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::hw::{self as shape, SERVO_SIGNAL_PERIOD};
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::CommandError;

use super::output_pin::{mcu_pins, new_pwm, new_queue, queue_gcode_request, register_gens};
use super::pkg_o::{self, Action, Obj, Owner};
use crate::gcode::CResult;
use crate::load;
use crate::mcu_pins::{McuIo, McuPwm};
use crate::printer::Host;
use crate::pyval::PyVal;

/// servo.RESCHEDULE_SLACK
const RESCHEDULE_SLACK: f64 = 0.000500;

/// servo.PrinterServo
pub struct Servo {
    /// the config shape (widths, angle maths)
    pub cfg: Rc<shape::Servo>,
    pub mcu: usize,
    pub mcu_servo: Rc<McuPwm>,
    pub last_value: f64,
    pub q: usize,
}

impl Servo {
    // PrinterServo.get_status
    #[optimize(size)]
    pub fn get_status(&self) -> PyVal {
        PyVal::dict(vec![("value", PyVal::Float(self.last_value))])
    }

    // PrinterServo._set_pwm(print_time, value)
    #[optimize(size)]
    pub fn set_pwm(&mut self, io: &dyn McuIo, print_time: f64, value: f64) -> Result<Option<(Action, f64)>, CommandError> {
        if value == self.last_value {
            return Ok(Some((Action::Discard, 0.)));
        }
        let aligned_ptime = self.mcu_servo.next_aligned_print_time(io, print_time, RESCHEDULE_SLACK)?;
        if aligned_ptime > print_time + RESCHEDULE_SLACK {
            return Ok(Some((Action::Reschedule, aligned_ptime)));
        }
        self.last_value = value;
        self.mcu_servo.set_pwm(io, aligned_ptime, value)?;
        Ok(None)
    }
}

// servo.load_config_prefix (PrinterServo.__init__)
#[optimize(size)]
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = Rc::new(shape::servo_config(p, config)?);
    let Some((pins, multi)) = mcu_pins(p, &c.mcu_pin, config.get_name())? else {
        return Ok(c);
    };
    let mcu = pins[0].0;
    // ppins.setup_pin('pwm', ...) and its setup calls
    let o = new_pwm(&pins, multi);
    o.setup_max_duration(0.);
    o.setup_cycle_time(SERVO_SIGNAL_PERIOD, false);
    o.setup_start_value(c.initial_pwm, 0.);
    register_gens(p, o.gens());
    let rt = pkg_o::rt(p);
    let mut r = rt.borrow_mut();
    let i = r.servos.len();
    let q = new_queue(&mut r, mcu, Owner::Servo(i));
    r.servos.push(Servo { cfg: c.clone(), mcu, mcu_servo: o, last_value: 0., q });
    r.objs.push((config.get_name().to_string(), Obj::Servo(i)));
    drop(r);
    p.gcode.set_mux_handler("SET_SERVO", &kiln_config::PyVal::Str(c.servo_name.clone()), Cmd::Ported("SET_SERVO"))?;
    // GCodeRequestQueue._handle_connect
    load::on(p, "klippy:connect", |h, _| {
        pkg_o::connect(h);
        Ok(())
    });
    Ok(c)
}

/// PrinterServo.cmd_SET_SERVO
#[optimize(size)]
pub fn cmd_set_servo(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let (cfg, q) = {
        let r = h.pkg_o.rt.borrow();
        let i = pkg_o::mux_index(h, &r.servos, |s| &s.cfg.servo_name)?;
        (r.servos[i].cfg.clone(), r.servos[i].q)
    };
    let value = match gcmd.get_float("WIDTH", Some(None), Check::NONE)? {
        Some(width) => cfg.pwm_from_pulse_width(width),
        None => {
            let angle = gcmd.get_float("ANGLE", None, Check::NONE)?.unwrap();
            cfg.pwm_from_angle(angle)
        }
    };
    queue_gcode_request(h, q, value);
    Ok(())
}

// static_pwm_clock.load_config_prefix (PrinterClockOutputPin.__init__):
// a hardware PWM pin at 50% from the config on; the frequency check is
// kiln-config's (connect_checks StaticPwmClock)
#[optimize(size)]
pub fn static_pwm_clock_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = Rc::new(shape::static_pwm_clock_config(p, config)?);
    let Some((pins, multi)) = mcu_pins(p, &c.mcu_pin, config.get_name())? else {
        return Ok(c);
    };
    let o = new_pwm(&pins, multi);
    o.setup_cycle_time(1. / c.frequency, true);
    o.setup_max_duration(0.);
    o.setup_start_value(0.5, 0.5);
    register_gens(p, o.gens());
    Ok(c)
}
