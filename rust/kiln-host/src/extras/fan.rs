//! extras/fan.py: Fan (the PWM pin, kick start, off_below, max_power, the
//! enable pin, the shutdown speed, gcode:request_restart), FanTachometer
//! (its status; batch mode gets no counter reports: frequency 0) and
//! PrinterFan ([fan]: M106/M107).

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::heaters_fan::{self, Fan as FanConfig};
use kiln_config::printer::{EventArg, Object, Printer};
use kiln_config::PyVal as CPyVal;
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::py;
use kiln_motion::CommandError;

use super::output_pin;
use super::pkg_o::{self, Action, Obj, Owner};
use crate::gcode::CResult;
use crate::load;
use crate::mcu_pins::{McuDigitalOut, McuIo, McuPwm};
use crate::printer::Host;
use crate::pyval::PyVal;

/// fan.Fan
pub struct Fan {
    pub mcu: usize,
    pub last_fan_value: f64,
    pub last_req_value: f64,
    pub max_power: f64,
    pub kick_start_time: f64,
    pub off_below: f64,
    pub mcu_fan: Rc<McuPwm>,
    pub enable_pin: Option<Rc<McuDigitalOut>>,
    pub q: usize,
    /// FanTachometer: tachometer_ppr when a tachometer_pin is set
    pub tachometer_ppr: Option<i64>,
}

// fan.Fan.__init__ (the config through kiln-config's shape `fan_new`):
// the pins where setup_pin made them, the request queue, the restart
// handler. Returns the fan's index, None when its pin is not an MCU's (a
// limit).
pub fn fan_new(p: &mut Printer, c: &FanConfig, what: &str) -> kiln_config::Result<Option<usize>> {
    fan_new_marked(p, c, what, None)
}

/// fan_new with the pins' config callbacks at `marks` (load::gen_marks
/// taken before the shape ran): a module whose shape set up more pins
/// after its Fan (temperature_fan's sensor)
pub fn fan_new_marked(p: &mut Printer, c: &FanConfig, what: &str, mut marks: Option<&mut Vec<usize>>) -> kiln_config::Result<Option<usize>> {
    let mut reg = |p: &Printer, mcu: usize, obj: Rc<dyn crate::mcu::McuObject>| match marks.as_deref_mut() {
        Some(m) => load::register_gen_at(p, mcu, m, obj),
        None => load::register_gen(p, mcu, obj),
    };
    let Some((pins, multi)) = output_pin::mcu_pins(p, &c.mcu_fan, what)? else { return Ok(None) };
    let mcu = pins[0].0;
    let mcu_fan = output_pin::new_pwm(&pins, multi);
    mcu_fan.setup_max_duration(0.);
    mcu_fan.setup_cycle_time(c.cycle_time, c.hardware_pwm);
    mcu_fan.setup_start_value(0., c.shutdown_power);
    for (m, g) in mcu_fan.gens() {
        reg(p, m, g);
    }
    let mut enable_pin = None;
    if let Some(e) = &c.mcu_enable {
        let Some((epins, emulti)) = output_pin::mcu_pins(p, e, what)? else { return Ok(None) };
        let en = if emulti { McuDigitalOut::multi(&epins) } else { McuDigitalOut::new(epins[0].0, &epins[0].1, epins[0].2) };
        en.setup_max_duration(0.);
        for (m, g) in en.gens() {
            reg(p, m, g);
        }
        enable_pin = Some(en);
    }
    let rt = pkg_o::rt(p);
    let i = {
        let mut r = rt.borrow_mut();
        let i = r.fans.len();
        // Create gcode request queue
        let q = output_pin::new_queue(&mut r, mcu, Owner::Fan(i));
        r.fans.push(Fan {
            mcu,
            last_fan_value: 0.,
            last_req_value: 0.,
            max_power: c.max_power,
            kick_start_time: c.kick_start_time,
            off_below: c.off_below,
            mcu_fan,
            enable_pin,
            q,
            tachometer_ppr: c.tachometer_pin.as_ref().map(|_| c.tachometer_ppr),
        });
        i
    };
    // GCodeRequestQueue._handle_connect
    load::on(p, "klippy:connect", |h, _| {
        pkg_o::connect(h);
        Ok(())
    });
    // Register callbacks: _handle_request_restart(print_time)
    load::on_with(p, "gcode:request_restart", move |h, args| {
        let print_time = match args.first() {
            Some(EventArg::Val(CPyVal::Float(t))) => *t,
            _ => return Err(kiln_config::Error::internal("TypeError", "gcode:request_restart without a print time")),
        };
        set_speed(h, i, 0., Some(print_time)).map_err(load::cmd_err)
    });
    Ok(Some(i))
}

impl Fan {
    // Fan._apply_speed(print_time, value)
    pub fn apply_speed(&mut self, io: &dyn McuIo, print_time: f64, mut value: f64) -> Result<Option<(Action, f64)>, CommandError> {
        if value < self.off_below {
            value = 0.;
        }
        value = py::max2(0., py::min2(self.max_power, value * self.max_power));
        if value == self.last_fan_value {
            return Ok(Some((Action::Discard, 0.)));
        }
        if let Some(en) = &self.enable_pin {
            if value > 0. && self.last_fan_value == 0. {
                en.set_digital(io, print_time, true)?;
            } else if value == 0. && self.last_fan_value > 0. {
                en.set_digital(io, print_time, false)?;
            }
        }
        if py::truthy(value)
            && py::truthy(self.kick_start_time)
            && (!py::truthy(self.last_fan_value) || value - self.last_fan_value > 0.5)
        {
            // Run fan at full speed for specified kick_start_time
            self.last_req_value = value;
            self.last_fan_value = self.max_power;
            self.mcu_fan.set_pwm(io, print_time, self.max_power)?;
            return Ok(Some((Action::Repeat, print_time + self.kick_start_time)));
        }
        self.last_fan_value = value;
        self.last_req_value = value;
        self.mcu_fan.set_pwm(io, print_time, value)?;
        Ok(None)
    }

    // Fan.get_status (FanTachometer.get_status: FrequencyCounter's
    // frequency stays 0. without counter reports)
    pub fn get_status(&self, _eventtime: f64) -> PyVal {
        let rpm = match self.tachometer_ppr {
            Some(ppr) => PyVal::Float(0. * 30. / ppr as f64),
            None => PyVal::None,
        };
        PyVal::dict(vec![("speed", PyVal::Float(self.last_req_value)), ("rpm", rpm)])
    }
}

/// Fan.set_speed(value, print_time=None)
pub fn set_speed(h: &mut Host, fan: usize, value: f64, print_time: Option<f64>) -> CResult {
    let q = h.pkg_o.rt.borrow().fans[fan].q;
    output_pin::send_async_request(h, q, value, print_time)
}

/// Fan.set_speed_from_command(value)
pub fn set_speed_from_command(h: &mut Host, fan: usize, value: f64) {
    let q = h.pkg_o.rt.borrow().fans[fan].q;
    output_pin::queue_gcode_request(h, q, value);
}

// fan.load_config (PrinterFan.__init__)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = heaters_fan::fan_config(p, config)?;
    if let Some(i) = fan_new(p, &c, config.get_name())? {
        let rt = pkg_o::rt(p);
        let mut r = rt.borrow_mut();
        r.printer_fan = Some(i);
        r.objs.push((config.get_name().to_string(), Obj::Fan(i)));
        drop(r);
        load::ported(p, &["M106", "M107"])?;
    }
    Ok(Rc::new(c))
}

/// PrinterFan.cmd_M106
pub fn cmd_m106(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    // Set fan speed
    let value = gcmd.get_float("S", Some(Some(255.)), Check::minval(0.))?.unwrap() / 255.;
    let fan = h.pkg_o.rt.borrow().printer_fan.expect("[fan]");
    set_speed_from_command(h, fan, value);
    Ok(())
}

/// PrinterFan.cmd_M107
pub fn cmd_m107(h: &mut Host) -> CResult {
    // Turn fan off
    let fan = h.pkg_o.rt.borrow().printer_fan.expect("[fan]");
    set_speed_from_command(h, fan, 0.);
    Ok(())
}
