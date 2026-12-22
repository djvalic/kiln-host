//! extras/output_pin.py (Kiln's patched version): GCodeRequestQueue (the
//! requests per print time, flushed with the motion), the template
//! evaluator's checks (PrinterTemplateEvaluator.set_template), and
//! PrinterOutputPin with SET_PIN.
//!
//! Templates: SET_PIN/SET_FAN_SPEED/SET_LED_TEMPLATE TEMPLATE=NAME are
//! checked as klippy does (unknown template, its parameters); rendering a
//! valid one (the 0.5 s render timer, Jinja) is stage 5 and fails as not
//! ported. No template is ever active, so an empty TEMPLATE= (removing
//! one) changes nothing.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::core::McuPin;
use kiln_config::modules::display::PrinterDisplayTemplate;
use kiln_config::modules::heaters_fan;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;
use kiln_motion::CommandError;

use super::pkg_o::{self, Action, Lookahead, Obj, Owner, Rt, MIN_SCHEDULE_TIME};
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::mcu_pins::{McuDigitalOut, McuIo, McuPwm};
use crate::printer::Host;
use crate::pyval::{self, LitErr, PyVal};

// ----------------------------------------------------------------------
// G-Code request queuing helper
// ----------------------------------------------------------------------

/// output_pin.GCodeRequestQueue
pub struct GCodeRequestQueue {
    /// the MCU (self.mcu)
    pub mcu: usize,
    pub owner: Owner,
    pub rqueue: Vec<(f64, f64)>,
    pub next_min_flush_time: f64,
}

// GCodeRequestQueue.__init__ (its flush callback and toolhead lookup are
// installed at klippy:connect, pkg_o::connect)
pub fn new_queue(rt: &mut Rt, mcu: usize, owner: Owner) -> usize {
    rt.queues.push(GCodeRequestQueue { mcu, owner, rqueue: Vec::new(), next_min_flush_time: 0. });
    rt.queues.len() - 1
}

impl Rt {
    /// GCodeRequestQueue._flush_notification(must_flush_time,
    /// max_step_gen_time)
    pub fn flush_notification(&mut self, q: usize, must_flush_time: f64, _max_step_gen_time: f64) -> Result<(), String> {
        let min_sched_time = MIN_SCHEDULE_TIME;
        while !self.queues[q].rqueue.is_empty() {
            let gq = &self.queues[q];
            let next_time = py::max2(gq.rqueue[0].0, gq.next_min_flush_time);
            if next_time > must_flush_time {
                return Ok(());
            }
            // Skip requests that have been overridden with a following request
            let mut pos: isize = 0;
            while ((pos + 1) as usize) < gq.rqueue.len() && gq.rqueue[(pos + 1) as usize].0 <= next_time {
                pos += 1;
            }
            let (_req_pt, req_val) = gq.rqueue[pos as usize];
            let mut next_time = next_time;
            if !self.is_fileoutput {
                // Kiln OS: after a host stall, send late instead of in the
                // past ("Timer too close")
                let m = self.live_mcus.get(gq.mcu).ok_or("kiln-host: the request queue's MCU is not connected")?;
                let systime = self.reactor.as_ref().map(|r| r.monotonic()).unwrap_or(0.);
                next_time = py::max2(next_time, min_sched_time + m.estimated_print_time(systime));
            }
            // Invoke callback for the request
            let owner = self.queues[q].owner;
            let ret = self.request_callback(owner, next_time, req_val)?;
            let gq = &mut self.queues[q];
            if let Some((action, next_min_time)) = ret {
                // Handle special cases
                gq.next_min_flush_time = py::max2(gq.next_min_flush_time, next_min_time);
                match action {
                    Action::Discard => {
                        gq.rqueue.drain(..(pos + 1) as usize);
                        continue;
                    }
                    Action::Reschedule => {
                        gq.rqueue.drain(..pos as usize);
                        continue;
                    }
                    Action::Repeat => pos -= 1,
                }
            }
            gq.rqueue.drain(..(pos + 1) as usize);
            gq.next_min_flush_time = py::max2(gq.next_min_flush_time, next_time + min_sched_time);
            // Ensure following queue items are flushed
            self.notes.note(gq.next_min_flush_time);
        }
        Ok(())
    }

    /// GCodeRequestQueue._queue_request(print_time, value)
    pub fn queue_request(&mut self, q: usize, print_time: f64, value: f64) {
        self.queues[q].rqueue.push((print_time, value));
        self.notes.note(print_time);
    }

    /// GCodeRequestQueue.send_async_request(value, print_time); `print_time`
    /// None: estimated_print_time(monotonic() + min_schedule_time), given
    /// as `est` of that systime. Not in batch mode, Kiln patch 0003's
    /// clamp: not before estimated_print_time(monotonic()) + 0.1
    pub fn send_async_request(&mut self, q: usize, value: f64, print_time: Option<f64>, est: &dyn Fn(f64) -> f64, systime: f64) -> Result<(), String> {
        let min_sched_time = MIN_SCHEDULE_TIME;
        let print_time = match print_time {
            Some(t) => t,
            None => est(systime + min_sched_time),
        };
        loop {
            let mut next_time = py::max2(print_time, self.queues[q].next_min_flush_time);
            if !self.is_fileoutput {
                // Kiln OS: the same for the requests sent at once
                // (heater_fan, temperature_fan, controller_fan; Klipper
                // PR #7447); no reactor (unit tests): the caller's systime
                let now = self.reactor.as_ref().map(|r| r.monotonic()).unwrap_or(systime);
                next_time = py::max2(next_time, min_sched_time + est(now));
            }
            // Invoke callback for the request
            let mut action = None;
            let owner = self.queues[q].owner;
            let ret = self.request_callback(owner, next_time, value)?;
            let gq = &mut self.queues[q];
            if let Some((a, next_min_time)) = ret {
                // Handle special cases
                action = Some(a);
                gq.next_min_flush_time = py::max2(gq.next_min_flush_time, next_min_time);
                if a == Action::Discard {
                    break;
                }
                if a == Action::Reschedule {
                    continue;
                }
            }
            gq.next_min_flush_time = py::max2(gq.next_min_flush_time, next_time + min_sched_time);
            if action != Some(Action::Repeat) {
                break;
            }
        }
        Ok(())
    }
}

/// GCodeRequestQueue.queue_gcode_request(value)
pub fn queue_gcode_request(h: &mut Host, q: usize, value: f64) {
    pkg_o::register_lookahead_callback(h, Lookahead::Request { q, value });
}

/// GCodeRequestQueue.send_async_request(value, print_time) from a Host
/// context
pub fn send_async_request(h: &mut Host, q: usize, value: f64, print_time: Option<f64>) -> CResult {
    let systime = pkg_o::monotonic(h);
    // self.mcu.estimated_print_time (live mode: the queue's board)
    let live = {
        let r = h.pkg_o.rt.borrow();
        r.live_mcus.get(r.queues[q].mcu).cloned()
    };
    let clock = &h.mh.th.mcu;
    let est = |t: f64| match &live {
        Some(m) => m.estimated_print_time(t),
        None => clock.estimated_print_time(t),
    };
    let r = h.pkg_o.rt.borrow_mut().send_async_request(q, value, print_time, &est, systime);
    r.map_err(internal)
}

// ----------------------------------------------------------------------
// Template evaluation helper
// ----------------------------------------------------------------------

// output_pin.lookup_template_eval(config): the display templates' names
// and params (PrinterTemplateEvaluator.__init__), once
pub fn lookup_template_eval(p: &Printer, rt: &mut Rt) -> kiln_config::Result<()> {
    if rt.templates.is_some() {
        return Ok(());
    }
    let dt = p.lookup::<PrinterDisplayTemplate>("display_template")?;
    rt.templates = Some(dt.display_templates.iter().map(|(n, t)| (n.clone(), t.params.clone())).collect());
    Ok(())
}

/// PrinterTemplateEvaluator.set_template(gcmd, callback, flush_callback):
/// klippy's checks, then the activation (batch hw: hw_template.rs)
pub fn set_template(h: &mut Host, gcmd: &GCodeCommand, cb: super::hw_template::TCallback, flush: Option<usize>) -> CResult {
    let tpl_name = gcmd.get("TEMPLATE", None)?.unwrap_or_default();
    if !tpl_name.is_empty() {
        let rt = h.pkg_o.rt.borrow();
        let templates = rt.templates.as_deref().unwrap_or(&[]);
        let Some((_, tparams)) = templates.iter().find(|(n, _)| *n == tpl_name) else {
            return Err(cerr(format!("Unknown display_template '{tpl_name}'")));
        };
        for (p, v) in gcmd.get_command_parameters().iter() {
            if !p.starts_with("PARAM_") {
                continue;
            }
            let p = p.to_lowercase();
            if !tparams.contains(&p) {
                return Err(cerr(format!("Invalid display_template parameter: {p}")));
            }
            match pyval::literal_eval(v) {
                Ok(_) => {}
                Err(LitErr::Value(_)) => return Err(cerr(format!("Unable to parse '{v}' as a literal"))),
                Err(LitErr::Syntax(m)) => return Err(internal(format!("SyntaxError: {m}"))),
                Err(LitErr::Unsupported(m)) => return Err(cerr(format!("kiln-host: literal {m} is not ported yet"))),
            }
        }
        drop(rt);
        // _activate_template + _activate_timer: the 0.5 s render timer
        return h.template_activate(cb, Some((tpl_name, super::hw_template::lparams(gcmd))), flush);
    }
    // _activate_template(callback, None): the callback's template removed
    h.template_activate(cb, None, flush)
}

// ----------------------------------------------------------------------
// Main output pin handling
// ----------------------------------------------------------------------

/// A pin of an MCU: (MCU index, pin, invert); None (a limit recorded)
/// when the pin's chip is not an MCU
pub fn mcu_pin(p: &Printer, o: &Object, what: &str) -> kiln_config::Result<Option<(usize, String, bool)>> {
    let Some(mp) = o.downcast_ref::<McuPin>() else {
        load::build(p).borrow_mut().limits.push(format!("{what} on a chip that is not an MCU"));
        return Ok(None);
    };
    Ok(Some((load::mcu_index(p, &mp.mcu)?, mp.pin.clone(), mp.invert != 0)))
}

/// The MCU pins of a setup_pin object: one MCU pin, or a multi_pin's
/// pins (multi true); None (a limit recorded) when one is on a chip that
/// is not an MCU
pub fn mcu_pins(p: &Printer, o: &Object, what: &str) -> kiln_config::Result<Option<(Vec<(usize, String, bool)>, bool)>> {
    if let Some(m) = o.downcast_ref::<kiln_config::modules::optional::MultiPin>() {
        let mut l = Vec::new();
        for po in m.mcu_pins() {
            let Some(x) = mcu_pin(p, &po, what)? else { return Ok(None) };
            l.push(x);
        }
        if l.is_empty() {
            load::build(p).borrow_mut().limits.push(format!("{what} on a multi_pin without pins"));
            return Ok(None);
        }
        return Ok(Some((l, true)));
    }
    Ok(mcu_pin(p, o, what)?.map(|x| (vec![x], false)))
}

/// A pwm pin: MCU_pwm, or multi_pin's PrinterMultiPin over MCU_pwm pins
pub fn new_pwm(pins: &[(usize, String, bool)], multi: bool) -> Rc<McuPwm> {
    if multi {
        McuPwm::multi(pins)
    } else {
        McuPwm::new(pins[0].0, &pins[0].1, pins[0].2)
    }
}

/// `register_gen` of every config callback of a pin object (multi_pin:
/// each of its pins)
pub fn register_gens(p: &Printer, gens: Vec<(usize, Rc<dyn crate::mcu::McuObject>)>) {
    for (m, g) in gens {
        load::register_gen(p, m, g);
    }
}

/// output_pin's MCU pin
pub enum PinOut {
    Digital(Rc<McuDigitalOut>),
    Pwm(Rc<McuPwm>),
    /// batch hw2: an SX1509's pin (hw2_sx.rs)
    Sx(Rc<super::hw2_sx::SxOut>),
}

/// output_pin.PrinterOutputPin
pub struct OutputPin {
    pub name: String,
    pub pin_name: String,
    pub mcu: usize,
    pub is_pwm: bool,
    pub mcu_pin: PinOut,
    pub scale: f64,
    pub last_value: f64,
    pub q: usize,
}

impl OutputPin {
    // PrinterOutputPin.get_status
    pub fn get_status(&self) -> PyVal {
        PyVal::dict(vec![("value", PyVal::Float(self.last_value))])
    }

    // PrinterOutputPin._set_pin(print_time, value)
    pub fn set_pin(&mut self, io: &dyn McuIo, print_time: f64, value: f64) -> Result<Option<(Action, f64)>, CommandError> {
        if value == self.last_value {
            return Ok(Some((Action::Discard, 0.)));
        }
        self.last_value = value;
        match &self.mcu_pin {
            PinOut::Pwm(p) => p.set_pwm(io, print_time, value)?,
            // (not not value)
            PinOut::Digital(d) => d.set_digital(io, print_time, py::truthy(value))?,
            PinOut::Sx(x) => x.set(io, print_time, value)?,
        }
        Ok(None)
    }
}

// output_pin.load_config_prefix (PrinterOutputPin.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = heaters_fan::output_pin_config(p, config)?;
    let (mcu, mcu_pin) = if let Some(x) = super::hw2_sx::SxOut::of(&c.mcu_pin) {
        // batch hw2: an SX1509 pin (its setup calls are kiln-config's)
        (x.mcu(), PinOut::Sx(x))
    } else {
        let Some((pins, multi)) = mcu_pins(p, &c.mcu_pin, config.get_name())? else {
            return Ok(Rc::new(c));
        };
        let mcu = pins[0].0;
        // ppins.setup_pin('pwm' or 'digital_out', ...) and its setup calls
        let mcu_pin = if c.is_pwm {
            let o = new_pwm(&pins, multi);
            o.setup_cycle_time(c.cycle_time, c.hardware_pwm);
            o.setup_max_duration(0.);
            o.setup_start_value(c.last_value, c.shutdown_value);
            register_gens(p, o.gens());
            PinOut::Pwm(o)
        } else {
            let o = if multi { McuDigitalOut::multi(&pins) } else { McuDigitalOut::new(mcu, &pins[0].1, pins[0].2) };
            o.setup_max_duration(0.);
            o.setup_start_value(py::truthy(c.last_value), py::truthy(c.shutdown_value));
            register_gens(p, o.gens());
            PinOut::Digital(o)
        };
        (mcu, mcu_pin)
    };
    let rt = pkg_o::rt(p);
    let mut r = rt.borrow_mut();
    let i = r.pins.len();
    let q = new_queue(&mut r, mcu, Owner::Pin(i));
    lookup_template_eval(p, &mut r)?;
    r.pins.push(OutputPin {
        name: config.get_name().to_string(),
        pin_name: c.pin_name.clone(),
        mcu,
        is_pwm: c.is_pwm,
        mcu_pin,
        scale: c.scale,
        last_value: c.last_value,
        q,
    });
    r.objs.push((config.get_name().to_string(), Obj::Pin(i)));
    drop(r);
    p.gcode.set_mux_handler("SET_PIN", &kiln_config::PyVal::Str(c.pin_name.clone()), kiln_config::gcode_commands::Cmd::Ported("SET_PIN"))?;
    // GCodeRequestQueue._handle_connect
    load::on(p, "klippy:connect", |h, _| {
        pkg_o::connect(h);
        Ok(())
    });
    Ok(Rc::new(c))
}

/// PrinterOutputPin.cmd_SET_PIN
pub fn cmd_set_pin(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let (i, scale, is_pwm, q) = {
        let r = h.pkg_o.rt.borrow();
        let i = pkg_o::mux_index(h, &r.pins, |o| &o.pin_name)?;
        let pin = &r.pins[i];
        (i, pin.scale, pin.is_pwm, pin.q)
    };
    let check = Check { minval: Some(Num::F(0.)), maxval: Some(Num::F(scale)), ..Check::NONE };
    let value = gcmd.get_float("VALUE", Some(None), check)?;
    let template = gcmd.get_command_parameters().get("TEMPLATE").cloned();
    if value.is_none() == template.is_none() {
        return Err(cerr("SET_PIN command must specify VALUE or TEMPLATE"));
    }
    // Check for template setting
    if template.is_some() {
        return set_template(h, gcmd, super::hw_template::TCallback::Pin(i), None);
    }
    // Read requested value
    let value = value.unwrap() / scale;
    if !is_pwm && !(value == 0. || value == 1.) {
        return Err(cerr("Invalid pin value"));
    }
    // Queue requested value
    queue_gcode_request(h, q, value);
    Ok(())
}
