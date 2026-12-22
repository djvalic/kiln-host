//! extras/led.py (Kiln's patched version): LEDHelper (SET_LED,
//! SET_LED_TEMPLATE's checks, the colour state, the transmit through a
//! reactor callback) and PrinterPWMLED ([led NAME]: one PWM pin per
//! colour).
//!
//! The transmit callback (`reactor.register_callback(reactor_cb)`) is a
//! reactor timer at NOW: kiln-host runs the ones registered before a timer
//! pass right after the pass's flush timer (printer.rs, pkg_o.rs
//! `run_callbacks`), in registration order, as klippy's pass after the
//! fd event does.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::heaters_fan;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;
use kiln_serial::log;

use super::output_pin;
use super::pkg_o::{self, Lookahead, Obj, Rt, MIN_SCHEDULE_TIME};
use crate::gcode::CResult;
use crate::mcu_pins::McuPwm;
use crate::printer::Host;
use crate::pyval::PyVal;

/// led.LEDHelper
pub struct LedHelper {
    pub name: String,
    pub led_count: usize,
    pub need_transmit: bool,
    /// [(red, green, blue, white)] * led_count
    pub led_state: Vec<[f64; 4]>,
}

impl LedHelper {
    // LEDHelper.__init__ (the config through kiln-config's shape)
    pub fn new(c: &heaters_fan::LedColor, led_count: usize) -> LedHelper {
        LedHelper {
            name: c.name.clone(),
            led_count,
            need_transmit: false,
            led_state: vec![[c.red, c.green, c.blue, c.white]; led_count],
        }
    }

    // LEDHelper.get_status
    pub fn get_status(&self) -> PyVal {
        let data = self.led_state.iter().map(|c| PyVal::Tuple(c.iter().map(|&v| PyVal::Float(v)).collect())).collect();
        PyVal::dict(vec![("color_data", PyVal::List(data))])
    }

    // LEDHelper._set_color(index, color)
    pub fn set_color(&mut self, index: Option<usize>, color: [f64; 4]) {
        match index {
            None => {
                if self.led_state.iter().all(|c| *c == color) {
                    return;
                }
                for c in self.led_state.iter_mut() {
                    *c = color;
                }
            }
            Some(index) => {
                if self.led_state[index - 1] == color {
                    return;
                }
                self.led_state[index - 1] = color;
            }
        }
        self.need_transmit = true;
    }
}

/// led.PrinterPWMLED
pub struct PwmLed {
    /// (colour index, pin) for each configured colour
    pub pins: Vec<(usize, Rc<McuPwm>)>,
    pub mcu: usize,
    pub last_print_time: f64,
    pub prev_color: [f64; 4],
    pub helper: LedHelper,
    /// batch hw: a neopixel or dotstar chain (hw_led.rs; no pins)
    pub chain: Option<usize>,
}

impl Rt {
    /// cmd_SET_LED's lookahead_bgfunc(print_time)
    pub fn led_bgfunc(&mut self, led: usize, index: Option<usize>, color: [f64; 4], transmit: bool, print_time: Option<f64>) {
        self.leds[led].helper.set_color(index, color);
        if transmit {
            self.check_transmit(led, print_time);
        }
    }

    /// LEDHelper._check_transmit(print_time)
    pub fn check_transmit(&mut self, led: usize, print_time: Option<f64>) {
        let helper = &mut self.leds[led].helper;
        if !helper.need_transmit {
            return;
        }
        // Just avoid any race conditions
        let led_state = helper.led_state.clone();
        helper.need_transmit = false;
        match &self.reactor {
            Some(r) => {
                r.register_callback("reactor_cb", move |h: &mut Host, _| reactor_cb(h, led, &led_state, print_time), kiln_reactor::NOW);
            }
            None => self.reactor_cbs.push((led, led_state, print_time)),
        }
    }
}

/// _check_transmit's reactor_cb(eventtime): `with self.mutex:
/// self.update_func(led_state, print_time)` (the mutex is never
/// contended in batch mode)
pub fn reactor_cb(h: &mut Host, led: usize, led_state: &[[f64; 4]], print_time: Option<f64>) {
    if let Err(e) = update_leds(h, led, led_state, print_time) {
        // only command errors are caught ("led update transmit error");
        // a pin's error is an exception of the reactor callback
        log::error(&format!("led update transmit error: {}", e.0));
    }
}

/// PrinterPWMLED.update_leds(led_state, print_time)
pub fn update_leds(h: &mut Host, led: usize, led_state: &[[f64; 4]], print_time: Option<f64>) -> CResult {
    // batch hw: PrinterNeoPixel / PrinterDotstar.update_leds
    let chain = h.pkg_o.rt.borrow().leds[led].chain;
    if let Some(ci) = chain {
        return h.update_chain(ci, led_state, print_time);
    }
    let min_sched_time = MIN_SCHEDULE_TIME;
    let eventtime = pkg_o::monotonic(h);
    // mcu = self.pins[0][1].get_mcu() (live mode: that board's clock)
    let pin_mcu = h.pkg_o.rt.borrow().leds[led].pins.first().map(|(_, p)| p.mcu);
    let live_est = pin_mcu.and_then(|m| h.pkg_o.rt.borrow().live_mcus.get(m).cloned()).map(|m| m.estimated_print_time(eventtime));
    let min_print_time = live_est.unwrap_or_else(|| pkg_o::estimated_print_time(h, eventtime)) + min_sched_time;
    let mut r = h.pkg_o.rt.borrow_mut();
    let Rt { is_fileoutput, mcus, leds, .. } = &mut *r;
    let is_fileoutput = *is_fileoutput;
    let l = &mut leds[led];
    let mut print_time = match print_time {
        None => min_print_time,
        // Kiln OS: a host stall between SET_LED and this send can leave
        // print_time in the past ("Timer too close"); send late instead
        Some(t) if !is_fileoutput => py::max2(t, min_print_time),
        Some(t) => t,
    };
    print_time = py::max2(print_time, l.last_print_time + min_sched_time);
    let color = led_state[0];
    let mut res = Ok(());
    for (idx, mcu_pin) in &l.pins {
        if l.prev_color[*idx] != color[*idx] {
            if let Err(e) = mcu_pin.set_pwm(&*mcus[mcu_pin.mcu], print_time, color[*idx]) {
                res = Err(e);
                break;
            }
            l.last_print_time = print_time;
        }
    }
    if res.is_ok() {
        l.prev_color = color;
    }
    res
}

// led.load_config_prefix (PrinterPWMLED.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = heaters_fan::led_config(p, config)?;
    // Configure pwm pins: setup_pin('pwm', pin_name) for each colour
    let mut pins = Vec::new();
    for (i, o) in &c.mcu_pins {
        let Some((l, multi)) = output_pin::mcu_pins(p, o, config.get_name())? else { return Ok(Rc::new(c)) };
        let mcu_pin = output_pin::new_pwm(&l, multi);
        mcu_pin.setup_max_duration(0.);
        mcu_pin.setup_cycle_time(c.cycle_time, c.hardware_pwm);
        output_pin::register_gens(p, mcu_pin.gens());
        pins.push((*i, mcu_pin));
    }
    // Initialize color data
    let helper = LedHelper::new(&c.color, 1);
    let color = helper.led_state[0];
    for (idx, mcu_pin) in &pins {
        mcu_pin.setup_start_value(color[*idx], 0.);
    }
    let mcu = pins[0].1.mcu;
    let rt = pkg_o::rt(p);
    let mut r = rt.borrow_mut();
    // Support setting an led template
    output_pin::lookup_template_eval(p, &mut r)?;
    let i = r.leds.len();
    r.leds.push(PwmLed { pins, mcu, last_print_time: 0., prev_color: color, helper, chain: None });
    r.objs.push((config.get_name().to_string(), Obj::Led(i)));
    drop(r);
    // Register commands
    let name = kiln_config::PyVal::Str(c.color.name.clone());
    p.gcode.set_mux_handler("SET_LED", &name, Cmd::Ported("SET_LED"))?;
    p.gcode.set_mux_handler("SET_LED_TEMPLATE", &name, Cmd::Ported("SET_LED_TEMPLATE"))?;
    Ok(Rc::new(c))
}

fn led_index(h: &Host) -> Result<(usize, usize), kiln_motion::CommandError> {
    let r = h.pkg_o.rt.borrow();
    let i = pkg_o::mux_index(h, &r.leds, |l| &l.helper.name)?;
    Ok((i, r.leds[i].helper.led_count))
}

fn unit(name: &str, gcmd: &GCodeCommand) -> Result<f64, kiln_motion::CommandError> {
    let check = Check { minval: Some(Num::F(0.)), maxval: Some(Num::F(1.)), ..Check::NONE };
    Ok(gcmd.get_float(name, Some(Some(0.)), check)?.unwrap())
}

/// LEDHelper.cmd_SET_LED
pub fn cmd_set_led(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let (led, led_count) = led_index(h)?;
    // Parse parameters
    let red = unit("RED", gcmd)?;
    let green = unit("GREEN", gcmd)?;
    let blue = unit("BLUE", gcmd)?;
    let white = unit("WHITE", gcmd)?;
    let check = Check { minval: Some(Num::I(1)), maxval: Some(Num::I(led_count as i128)), ..Check::NONE };
    let index = gcmd.get_int("INDEX", Some(None), check)?.map(|i| i as usize);
    let transmit = gcmd.get_int("TRANSMIT", Some(Some(1)), Check::NONE)?.unwrap() != 0;
    let sync = gcmd.get_int("SYNC", Some(Some(1)), Check::NONE)?.unwrap() != 0;
    let color = [red, green, blue, white];
    // Update and transmit data
    if sync {
        //Sync LED Update with print time and send
        pkg_o::register_lookahead_callback(h, Lookahead::Led { led, index, color, transmit });
    } else {
        //Send update now (so as not to wake toolhead and reset idle_timeout)
        h.pkg_o.rt.borrow_mut().led_bgfunc(led, index, color, transmit, None);
    }
    Ok(())
}

/// LEDHelper.cmd_SET_LED_TEMPLATE
pub fn cmd_set_led_template(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let (led, led_count) = led_index(h)?;
    let check = Check { minval: Some(Num::I(1)), maxval: Some(Num::I(led_count as i128)), ..Check::NONE };
    let index = gcmd.get_int("INDEX", Some(None), check)?;
    let cb = |i: usize| super::hw_template::TCallback::Led(led, i);
    if let Some(index) = index {
        output_pin::set_template(h, gcmd, cb(index as usize), Some(led))
    } else {
        for i in 1..=led_count {
            output_pin::set_template(h, gcmd, cb(i), Some(led))?;
        }
        Ok(())
    }
}
