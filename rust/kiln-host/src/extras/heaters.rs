//! heaters.py at runtime: Heater (temperature_callback, smoothing,
//! set_pwm, set_temp, get_temp, stats, get_status), ControlBangBang,
//! ControlPID, and PrinterHeaters' commands (TURN_OFF_HEATERS, M105,
//! SET_HEATER_TEMPERATURE, TEMPERATURE_WAIT, set_temperature with the
//! batch-mode wait return).
//!
//! The config is the shape's (kiln-config modules/heaters.rs): its
//! setup_heater calls kiln-host's hooks where the Python makes the MCU
//! objects (setup_pin: MCU_adc, MCU_pwm) and after the heater is made.
//! The runtime state is package H's (pkg_h::State); the ADC callback gets
//! it from the response's context.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::core::McuPin;
use kiln_config::modules::heaters::{self as sheaters, Control as ControlConfig, Heater as HeaterConfig, Hooks};
use kiln_config::printer::{Object, Printer};
use kiln_config::{PyVal as CPyVal, Result};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;
use kiln_motion::CommandError;

use super::adc_temperature::AdcSensor;
use super::spi_temperature::{SpiSensor, Target};
use super::pkg_h::{self, SensorRef, State, Trace};
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::mcu_pins::{McuAdc, McuIo, McuPwm};
use crate::printer::Host;
use crate::pyval::PyVal;

pub const KELVIN_TO_CELSIUS: f64 = -273.15;
pub const MAX_HEAT_TIME: f64 = 3.0;
pub const AMBIENT_TEMP: f64 = 25.;
pub const MAX_MAINTHREAD_TIME: f64 = 5.0;
pub const QUELL_STALE_TIME: f64 = 7.0;
pub const MIN_PWM_CHANGE_RATIO: f64 = 0.05;
pub const PID_SETTLE_DELTA: f64 = 1.;
pub const PID_SETTLE_SLOPE: f64 = 0.1;

// ----------------------------------------------------------------------
// Heater
// ----------------------------------------------------------------------

/// Heater's output side: MCU_pwm and the pwm caching
pub struct PwmOut {
    pub mcu_pwm: Rc<McuPwm>,
    pub pwm_delay: f64,
    pub min_pwm_change: f64,
    pub verify_mainthread_time: f64,
    pub next_pwm_time: f64,
    pub last_pwm_value: f64,
}

impl PwmOut {
    // heaters.Heater.set_pwm
    fn set_pwm(&mut self, io: &dyn McuIo, trace: Option<&dyn Trace>, name: &str, target_temp: f64, read_time: f64, mut value: f64) -> CResult {
        if target_temp <= 0. || read_time > self.verify_mainthread_time {
            value = 0.;
        }
        if (read_time < self.next_pwm_time || !py::truthy(self.last_pwm_value)) && (value - self.last_pwm_value).abs() < self.min_pwm_change {
            // No significant change in value - can suppress update
            return Ok(());
        }
        let pwm_time = read_time + self.pwm_delay;
        self.next_pwm_time = pwm_time + MAX_HEAT_TIME - (3. * self.pwm_delay + 0.001);
        self.last_pwm_value = value;
        if let Some(t) = trace {
            t.set_pwm(name, pwm_time, value);
        }
        self.mcu_pwm.set_pwm(io, pwm_time, value)
    }
}

/// heaters.ControlBangBang
pub struct ControlBangBang {
    pub heater_max_power: f64,
    pub max_delta: f64,
    pub heating: bool,
}

impl ControlBangBang {
    // ControlBangBang.temperature_update
    fn temperature_update(&mut self, read_time: f64, temp: f64, target_temp: f64, set_pwm: &mut dyn FnMut(f64, f64) -> CResult) -> CResult {
        if self.heating && temp >= target_temp + self.max_delta {
            self.heating = false;
        } else if !self.heating && temp <= target_temp - self.max_delta {
            self.heating = true;
        }
        if self.heating { set_pwm(read_time, self.heater_max_power) } else { set_pwm(read_time, 0.) }
    }

    // ControlBangBang.check_busy
    fn check_busy(&self, smoothed_temp: f64, target_temp: f64) -> bool {
        smoothed_temp < target_temp - self.max_delta
    }
}

/// heaters.ControlPID
pub struct ControlPID {
    pub heater_max_power: f64,
    pub kp: f64,
    pub ki: f64,
    pub kd: f64,
    pub min_deriv_time: f64,
    pub temp_integ_max: f64,
    pub prev_temp: f64,
    pub prev_temp_time: f64,
    pub prev_temp_deriv: f64,
    pub prev_temp_integ: f64,
}

impl ControlPID {
    // ControlPID.__init__ (Kp, Ki, Kd already / PID_PARAM_BASE: the shape)
    fn new(kp: f64, ki: f64, kd: f64, max_power: f64, smooth_time: f64) -> ControlPID {
        let mut temp_integ_max = 0.;
        if py::truthy(ki) {
            temp_integ_max = max_power / ki;
        }
        ControlPID {
            heater_max_power: max_power,
            kp,
            ki,
            kd,
            min_deriv_time: smooth_time,
            temp_integ_max,
            prev_temp: AMBIENT_TEMP,
            prev_temp_time: 0.,
            prev_temp_deriv: 0.,
            prev_temp_integ: 0.,
        }
    }

    // ControlPID.temperature_update
    fn temperature_update(&mut self, read_time: f64, temp: f64, target_temp: f64, set_pwm: &mut dyn FnMut(f64, f64) -> CResult) -> CResult {
        let time_diff = read_time - self.prev_temp_time;
        // Calculate change of temperature
        let temp_diff = temp - self.prev_temp;
        let temp_deriv = if time_diff >= self.min_deriv_time {
            temp_diff / time_diff
        } else {
            (self.prev_temp_deriv * (self.min_deriv_time - time_diff) + temp_diff) / self.min_deriv_time
        };
        // Calculate accumulated temperature "error"
        let temp_err = target_temp - temp;
        let temp_integ = self.prev_temp_integ + temp_err * time_diff;
        let temp_integ = py::max2(0., py::min2(self.temp_integ_max, temp_integ));
        // Calculate output
        let co = self.kp * temp_err + self.ki * temp_integ - self.kd * temp_deriv;
        let bounded_co = py::max2(0., py::min2(self.heater_max_power, co));
        set_pwm(read_time, bounded_co)?;
        // Store state for next measurement
        self.prev_temp = temp;
        self.prev_temp_time = read_time;
        self.prev_temp_deriv = temp_deriv;
        if co == bounded_co {
            self.prev_temp_integ = temp_integ;
        }
        Ok(())
    }

    // ControlPID.check_busy
    fn check_busy(&self, smoothed_temp: f64, target_temp: f64) -> bool {
        let temp_diff = target_temp - smoothed_temp;
        temp_diff.abs() > PID_SETTLE_DELTA || self.prev_temp_deriv.abs() > PID_SETTLE_SLOPE
    }
}

pub enum Control {
    BangBang(ControlBangBang),
    Pid(ControlPID),
    /// pid_calibrate.ControlAutoTune (set_control, stage 7 U2)
    AutoTune(Box<super::pid_calibrate::ControlAutoTune>),
    /// ad5x_setup.HeaterOff (stage 7 S: the wizard's abort): the heater
    /// held off and reported settled. A PID_CALIBRATE's calibration it
    /// replaced stays here for that command (Python's local reference)
    Off(Option<Box<super::pid_calibrate::ControlAutoTune>>),
}

/// The heater as ControlAutoTune sees it (its alter_target and set_pwm
/// calls during temperature_update)
struct TuneIo<'a> {
    target_temp: &'a mut f64,
    min_temp: f64,
    max_temp: f64,
    out: &'a mut PwmOut,
    io: &'a dyn McuIo,
    trace: Option<&'a dyn Trace>,
    name: &'a str,
}

impl super::pid_calibrate::TuneHeater for TuneIo<'_> {
    // Heater.alter_target
    fn alter_target(&mut self, target_temp: f64) {
        let mut target_temp = target_temp;
        if py::truthy(target_temp) {
            target_temp = py::max2(self.min_temp, py::min2(self.max_temp, target_temp));
        }
        *self.target_temp = target_temp;
    }

    // Heater.set_pwm (with the target alter_target may have changed)
    fn set_pwm(&mut self, read_time: f64, value: f64) -> CResult {
        self.out.set_pwm(self.io, self.trace, self.name, *self.target_temp, read_time, value)
    }

    fn get_pwm_delay(&self) -> f64 {
        self.out.pwm_delay
    }

    fn log_info(&self, msg: &str) {
        pkg_h::log_to(self.trace, "INFO", msg);
    }
}

/// A heater's sensor: an ADC sensor, or (stage 17) an SPI chip of
/// spi_temperature
pub enum HeaterSensor {
    Adc(AdcSensor),
    Spi(Rc<SpiSensor>),
    /// batch hw: an I2C or 1-wire sensor (hw_sensors.rs)
    Bus(Rc<super::hw_sensors::BusRt>),
    /// batch hw: temperature_host or temperature_combined (sensors.rs),
    /// package H's sensors index
    Other(usize),
}

impl HeaterSensor {
    pub fn adc(&self) -> Option<&AdcSensor> {
        match self {
            HeaterSensor::Adc(a) => Some(a),
            HeaterSensor::Spi(_) | HeaterSensor::Bus(_) | HeaterSensor::Other(_) => None,
        }
    }
}

/// heaters.Heater
pub struct Heater {
    /// config.get_name()
    pub name: String,
    pub short_name: String,
    pub sensor: HeaterSensor,
    pub min_temp: f64,
    pub max_temp: f64,
    pub min_extrude_temp: f64,
    pub can_extrude: bool,
    pub max_power: f64,
    pub smooth_time: f64,
    pub inv_smooth_time: f64,
    pub last_temp: f64,
    pub smoothed_temp: f64,
    pub target_temp: f64,
    pub last_temp_time: f64,
    pub control: Control,
    pub out: PwmOut,
}

impl Heater {
    // heaters.Heater.__init__ (the runtime part; the config reads are the
    // shape's)
    fn new(c: &HeaterConfig, sensor: HeaterSensor, mcu_pwm: Rc<McuPwm>, is_fileoutput: bool) -> Heater {
        let control = match c.control {
            ControlConfig::Watermark { max_delta } => Control::BangBang(ControlBangBang { heater_max_power: c.max_power, max_delta, heating: false }),
            ControlConfig::Pid { kp, ki, kd } => Control::Pid(ControlPID::new(kp, ki, kd, c.max_power, c.smooth_time)),
        };
        Heater {
            name: c.name.clone(),
            short_name: c.short_name.clone(),
            sensor,
            min_temp: c.min_temp,
            max_temp: c.max_temp,
            min_extrude_temp: c.min_extrude_temp,
            can_extrude: c.min_extrude_temp <= 0. || is_fileoutput,
            max_power: c.max_power,
            smooth_time: c.smooth_time,
            inv_smooth_time: 1. / c.smooth_time,
            last_temp: 0.,
            smoothed_temp: 0.,
            target_temp: 0.,
            last_temp_time: 0.,
            control,
            out: PwmOut {
                mcu_pwm,
                pwm_delay: c.pwm_delay,
                min_pwm_change: c.max_power * MIN_PWM_CHANGE_RATIO,
                verify_mainthread_time: -999.,
                next_pwm_time: 0.,
                last_pwm_value: 0.,
            },
        }
    }

    // Heater.temperature_callback
    pub fn temperature_callback(&mut self, io: &dyn McuIo, trace: Option<&dyn Trace>, read_time: f64, temp: f64) -> CResult {
        let time_diff = read_time - self.last_temp_time;
        self.last_temp = temp;
        self.last_temp_time = read_time;
        let target_temp = self.target_temp;
        let (out, name) = (&mut self.out, self.name.as_str());
        match &mut self.control {
            Control::BangBang(c) => {
                let mut set_pwm = |rt: f64, v: f64| out.set_pwm(io, trace, name, target_temp, rt, v);
                c.temperature_update(read_time, temp, target_temp, &mut set_pwm)?
            }
            Control::Pid(c) => {
                let mut set_pwm = |rt: f64, v: f64| out.set_pwm(io, trace, name, target_temp, rt, v);
                c.temperature_update(read_time, temp, target_temp, &mut set_pwm)?
            }
            Control::AutoTune(c) => {
                let mut th = TuneIo {
                    target_temp: &mut self.target_temp,
                    min_temp: self.min_temp,
                    max_temp: self.max_temp,
                    out,
                    io,
                    trace,
                    name,
                };
                c.temperature_update(read_time, temp, target_temp, &mut th)?
            }
            // HeaterOff.temperature_update: alter_target(0.), set_pwm(read_time, 0.)
            Control::Off(_) => {
                self.target_temp = 0.;
                out.set_pwm(io, trace, name, 0., read_time, 0.)?
            }
        }
        let temp_diff = temp - self.smoothed_temp;
        let adj_time = py::min2(time_diff * self.inv_smooth_time, 1.);
        self.smoothed_temp += temp_diff * adj_time;
        self.can_extrude = self.smoothed_temp >= self.min_extrude_temp;
        Ok(())
    }

    // Heater._handle_shutdown
    pub fn handle_shutdown(&mut self) {
        self.out.verify_mainthread_time = -999.;
    }

    // Heater.set_temp
    pub fn set_temp(&mut self, degrees: f64) -> CResult {
        if py::truthy(degrees) && (degrees < self.min_temp || degrees > self.max_temp) {
            return Err(cerr(format!(
                "Requested temperature ({}) out of range ({}:{})",
                py::fmt_f(degrees, 1),
                py::fmt_f(self.min_temp, 1),
                py::fmt_f(self.max_temp, 1)
            )));
        }
        self.target_temp = degrees;
        Ok(())
    }

    // Heater.get_temp (est_print_time: the heater's MCU's
    // estimated_print_time(eventtime))
    pub fn get_temp(&self, est_print_time: f64) -> (f64, f64) {
        let quell_time = est_print_time - QUELL_STALE_TIME;
        if self.last_temp_time < quell_time {
            return (0., self.target_temp);
        }
        (self.smoothed_temp, self.target_temp)
    }

    // Heater.check_busy
    pub fn check_busy(&self) -> bool {
        match &self.control {
            Control::BangBang(c) => c.check_busy(self.smoothed_temp, self.target_temp),
            Control::Pid(c) => c.check_busy(self.smoothed_temp, self.target_temp),
            Control::AutoTune(c) => c.check_busy(0., self.smoothed_temp, self.target_temp),
            // HeaterOff.check_busy
            Control::Off(_) => false,
        }
    }

    // Heater.set_control
    pub fn set_control(&mut self, control: Control) -> Control {
        let old_control = std::mem::replace(&mut self.control, control);
        self.target_temp = 0.;
        old_control
    }

    // Heater.stats
    pub fn stats(&mut self, est_print_time: f64, is_shutdown: bool) -> (bool, String) {
        if !is_shutdown {
            self.out.verify_mainthread_time = est_print_time + MAX_MAINTHREAD_TIME;
        }
        let (target_temp, last_temp, last_pwm_value) = (self.target_temp, self.last_temp, self.out.last_pwm_value);
        let is_active = py::truthy(target_temp) || last_temp > 50.;
        let msg = format!(
            "{}: target={} temp={} pwm={}",
            self.short_name,
            py::fmt_f(target_temp, 0),
            py::fmt_f(last_temp, 1),
            py::fmt_f(last_pwm_value, 3)
        );
        (is_active, msg)
    }

    // Heater.get_status
    pub fn get_status(&self) -> PyVal {
        PyVal::dict(vec![
            ("temperature", PyVal::Float(py::round_ndigits(self.smoothed_temp, 2))),
            ("target", PyVal::Float(self.target_temp)),
            ("power", PyVal::Float(self.out.last_pwm_value)),
        ])
    }
}

// ----------------------------------------------------------------------
// The config hooks and the module
// ----------------------------------------------------------------------

/// The runtime package state while the config loads
fn with_state<R>(p: &Printer, f: impl FnOnce(&mut State) -> R) -> R {
    let b = load::build(p);
    let mut b = b.borrow_mut();
    f(&mut b.x.pkg_h)
}

fn limit(p: &Printer, msg: String) {
    load::build(p).borrow_mut().limits.push(msg);
}

// mcu.MCUConfigHelper.setup_pin for heaters.py's pins: MCU_adc
// (adc_temperature.PrinterADCtoTemperature) or MCU_pwm (Heater), made and
// registered as the MCU's config callback where the Python constructs them
fn hook_setup_pin(p: &mut Printer, pin_type: &str, pin: &Object) -> Result<Option<Object>> {
    // multi_pin: a heater pin over several MCU pins (its pins were set up
    // inside the multi_pin's setup_pin, here in their order)
    if pin_type != "adc" && pin.downcast_ref::<kiln_config::modules::optional::MultiPin>().is_some() {
        let Some((pins, _)) = super::output_pin::mcu_pins(p, pin, "heater_pin")? else { return Ok(None) };
        let pwm = McuPwm::multi(&pins);
        super::output_pin::register_gens(p, pwm.gens());
        return Ok(Some(pwm));
    }
    // batch hw2: an adc_scaled pin (its MCU_adc, scaled)
    if let Some(sp) = pin.downcast_ref::<kiln_config::modules::hw2::ScaledAdcPin>() {
        return super::hw2_adc::scaled_setup_pin(p, sp).map(|a| a.map(|a| a as Object));
    }
    // batch hw2: an ads1x1x input
    if let Some(ap) = pin.downcast_ref::<kiln_config::modules::hw2::AdsPin>() {
        return super::hw2_adc::ads_setup_pin(p, ap).map(|a| a.map(|a| a as Object));
    }
    let Some(mp) = pin.downcast_ref::<McuPin>() else {
        // a pin on a chip that is not an MCU: the heater hook reports it
        return Ok(None);
    };
    let mcu = load::mcu_index(p, &mp.mcu)?;
    Ok(Some(match pin_type {
        "adc" => {
            let adc = McuAdc::new(mcu, &mp.pin);
            load::register_gen(p, mcu, adc.clone());
            adc
        }
        _ => {
            let pwm = McuPwm::new(mcu, &mp.pin, mp.invert != 0);
            load::register_gen(p, mcu, pwm.clone());
            pwm
        }
    }))
}

// PrinterHeaters.setup_heater's Heater, at runtime: the Heater.__init__
// calls on its sensor and pin (setup_minmax, setup_callback,
// setup_cycle_time, setup_max_duration), SET_HEATER_TEMPERATURE and
// register_sensor's TEMPERATURE_WAIT, the shutdown handler, the
// extruder's M104/M109
fn hook_heater(p: &mut Printer, config: &ConfigWrapper, c: &Rc<HeaterConfig>) -> Result<()> {
    let spi = c.sensor.runtime.clone().and_then(|o| o.downcast::<SpiSensor>().ok());
    let bus = c.sensor.runtime.clone().and_then(|o| o.downcast::<super::hw_sensors::BusRt>().ok());
    // batch hw: temperature_host, temperature_combined (their setup_minmax
    // is load_other's)
    let other = match &c.sensor.convert {
        kiln_config::modules::heaters::Convert::Host { .. } | kiln_config::modules::heaters::Convert::Combined { .. } => {
            match super::temperature_sensor::load_heater_other(p, config, &c.sensor, c.min_temp, c.max_temp) {
                Some(r) => Some(r?),
                None => None,
            }
        }
        _ => None,
    };
    let sensor = match (spi, AdcSensor::of(&c.sensor)) {
        _ if other.is_some() => HeaterSensor::Other(other.unwrap()),
        _ if bus.is_some() => HeaterSensor::Bus(bus.unwrap()),
        (Some(s), _) => HeaterSensor::Spi(s),
        (None, Some(a)) => HeaterSensor::Adc(a),
        (None, None) => {
            limit(p, format!("temperature sensor type '{}' (heater {})", c.sensor.sensor_type, c.name));
            return Ok(());
        }
    };
    let Some(mcu_pwm) = c.runtime.clone().and_then(|o| o.downcast::<McuPwm>().ok()) else {
        limit(p, format!("heater_pin '{}' not on an MCU (heater {})", c.heater_pin, c.name));
        return Ok(());
    };
    match &sensor {
        HeaterSensor::Adc(a) => a.setup_minmax(&c.sensor, c.min_temp, c.max_temp)?,
        HeaterSensor::Spi(s) => s.setup_minmax(c.min_temp, c.max_temp)?,
        HeaterSensor::Bus(s) => s.setup_minmax(c.min_temp, c.max_temp),
        HeaterSensor::Other(_) => {}
    }
    mcu_pwm.setup_cycle_time(c.pwm_cycle_time, false);
    mcu_pwm.setup_max_duration(MAX_HEAT_TIME);
    let fileoutput = p.start_args.contains_key("debugoutput");
    let heater = Heater::new(c, sensor, mcu_pwm, fileoutput);
    let i = with_state(p, |st| {
        st.heaters.push(heater);
        st.heaters.len() - 1
    });
    // sensor.setup_callback(self.temperature_callback)
    let adc = with_state(p, |st| match &st.heaters[i].sensor {
        HeaterSensor::Adc(a) => Some(a.mcu_adc.clone()),
        HeaterSensor::Spi(s) => {
            s.target.set(Some(Target::Sensor(SensorRef::Heater(i))));
            None
        }
        HeaterSensor::Bus(s) => {
            s.target.set(Some(Target::Sensor(SensorRef::Heater(i))));
            None
        }
        HeaterSensor::Other(_) => None,
    });
    if let Some(si) = other {
        super::temperature_sensor::heater_attached(p, si, i);
    }
    if let Some(adc) = adc { adc.setup_adc_callback(Rc::new(move |cx, samples| {
        pkg_h::state_of(cx).sensor_callback(SensorRef::Heater(i), samples);
        // PrinterExtruder.check_move reads heater.can_extrude (stage 7 S:
        // the motion extruder's flag had no writer, so cold extrusion was
        // never refused in live mode)
        if let Some(h) = cx.downcast_mut::<Host>() {
            h.sync_can_extrude(i);
        }
    })); }
    p.gcode.set_mux_handler("SET_HEATER_TEMPERATURE", &CPyVal::Str(c.short_name.clone()), Cmd::Ported("SET_HEATER_TEMPERATURE"))?;
    p.gcode.set_mux_handler("TEMPERATURE_WAIT", &CPyVal::Str(config.get_name().to_string()), Cmd::Ported("TEMPERATURE_WAIT"))?;
    pkg_h::on_state(p, "klippy:shutdown", move |_, st, _| {
        st.heaters[i].handle_shutdown();
        Ok(())
    });
    if c.name == "extruder" {
        // PrinterExtruder.__init__ registers M104/M109 after its heater
        // (the extruder shape): marked ported before any connect handler
        // (gcode_macro's renames) runs
        pkg_h::on_host(p, "klippy:mcu_identify", |h| {
            h.printer.gcode.set_handler("M104", Cmd::Ported("M104"))?;
            h.printer.gcode.set_handler("M109", Cmd::Ported("M109"))
        });
    }
    Ok(())
}

// heaters.load_config (PrinterHeaters.__init__)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = (p.registry.shape("heaters").load_config.unwrap())(p, config)?;
    if let Some(ph) = o.downcast_ref::<sheaters::Heaters>() {
        ph.borrow_mut().hooks = Some(Hooks {
            setup_pin: hook_setup_pin,
            heater: hook_heater,
            spi_sensor: super::spi_temperature::hook_spi_sensor,
            bus_sensor: super::hw_sensors::hook_bus_sensor,
            host_sensor: super::sensors::hook_host_sensor,
        });
    }
    let fileoutput = p.start_args.contains_key("debugoutput");
    with_state(p, |st| st.fileoutput = fileoutput);
    pkg_h::on_state(p, "klippy:ready", |p, st, _| {
        // _handle_ready, and the shape's lists (fixed after the config)
        st.has_started = true;
        st.ready_lists(p)
    });
    pkg_h::on_state(p, "gcode:request_restart", |_, st, _| {
        st.turn_off_all_heaters();
        Ok(())
    });
    // the boards' send side for the heaters' MCU_pwm (after mcu.py's
    // connect, which is registered first)
    pkg_h::on_host(p, "klippy:connect", |h| {
        // (batch mode's BatchHost or live mode's boards: the runtime's MCUs)
        let ios = h.w.borrow().mcus.iter().map(|m| m.mcu.clone().map(|m| m as std::sync::Arc<dyn McuIo>)).collect();
        h.pkg_h.ios = ios;
        Ok(())
    });
    // ---- M ----
    // live mode: the boards' clocks, and the package's timers on the
    // reactor (verify_heater registers its check timer at its connect)
    pkg_h::on_host(p, "klippy:mcu_identify", |h| {
        // the boards' send side as soon as they are identified (live
        // mode): a board's ADC reports start once its own config is sent
        // (MCU._connect), while other boards and the connect handlers
        // before heaters.py's still run; klippy's MCU_pwm has its MCU from
        // the start, so those readings count (live-replay l69)
        let ios: Vec<_> = h.w.borrow().mcus.iter().map(|m| m.mcu.clone().map(|m| m as std::sync::Arc<dyn McuIo>)).collect();
        if ios.iter().any(Option::is_some) {
            h.pkg_h.ios = ios;
        }
        if !crate::extras::live_m::is_live(h) {
            return Ok(());
        }
        h.pkg_h.live_mcus = h.w.borrow().mcus.iter().map(|m| m.mcu.clone()).collect();
        let r = h.reactor.clone();
        h.pkg_h.live_reactor = Some(r.clone());
        h.pkg_h.live_timer = Some(Rc::new(move |i: usize, name: &str, waketime: f64| {
            r.register_timer(name, Rc::new(move |h: &mut Host, eventtime| h.pkg_h_timer(i, eventtime)), waketime)
        }));
        Ok(())
    // ---- M end ----
    });
    load::ported(p, &["TURN_OFF_HEATERS", "M105"])?;
    Ok(o)
}

// ----------------------------------------------------------------------
// PrinterHeaters' commands
// ----------------------------------------------------------------------

impl State {
    // PrinterHeaters.turn_off_all_heaters
    pub fn turn_off_all_heaters(&mut self) {
        for heater in &mut self.heaters {
            // set_temp(0.) never raises
            let _ = heater.set_temp(0.);
        }
    }

    // PrinterHeaters._get_temp: "Tn:XXX /YYY B:XXX /YYY"
    pub fn get_temp_text(&self, eventtime: f64) -> String {
        let mut out = Vec::new();
        if self.has_started {
            for (gcode_id, sensor) in &self.gcode_ids {
                let (cur, target) = self.sensor_get_temp(*sensor, eventtime);
                out.push(format!("{gcode_id}:{} /{}", py::fmt_f(cur, 1), py::fmt_f(target, 1)));
            }
        }
        if out.is_empty() {
            return "T:0".into();
        }
        out.join(" ")
    }

    /// sensor.get_temp(eventtime) of a heater or a generic sensor
    pub fn sensor_get_temp(&self, s: SensorRef, eventtime: f64) -> (f64, f64) {
        match s {
            SensorRef::Heater(i) => self.heaters[i].get_temp(self.estimated_print_time_of(self.heaters[i].out.mcu_pwm.mcu, eventtime)),
            SensorRef::Generic(i) => self.sensors[i].get_temp(),
        }
    }

    /// A heater by its short name (PrinterHeaters.heaters[name])
    pub fn heater_index(&self, short_name: &str) -> Option<usize> {
        self.heaters.iter().position(|h| h.short_name == short_name)
    }

    /// A heater by its object name ("extruder", "heater_bed")
    pub fn heater_by_name(&self, name: &str) -> Option<usize> {
        self.heaters.iter().position(|h| h.name == name)
    }
}

impl Host {
    /// The heater's can_extrude into the motion extruder of the same name
    /// (the AD5X's one extruder: its heater is "extruder")
    pub fn sync_can_extrude(&mut self, heater: usize) {
        let (name, can) = {
            let h = &self.pkg_h.heaters[heater];
            (h.name.clone(), h.can_extrude)
        };
        for ea in self.mh.th.extra_axes.iter_mut() {
            if let Some(e) = ea.as_any_mut().downcast_mut::<kiln_motion::extruder::PrinterExtruder>()
                && e.name == name
            {
                e.can_extrude = can;
            }
        }
    }

    // PrinterHeaters.set_temperature
    pub fn heaters_set_temperature(&mut self, heater: usize, temp: f64, wait: bool) -> CResult {
        // toolhead.register_lookahead_callback((lambda pt: None)): an id
        // with no callback behind it
        let id = {
            let mut w = self.w.borrow_mut();
            let id = w.next_cb_id;
            w.next_cb_id += 1;
            id
        };
        self.mh.th.register_lookahead_callback(id);
        self.pkg_h.heaters[heater].set_temp(temp)?;
        if wait && py::truthy(temp) {
            self.wait_for_temperature(heater)?;
        }
        Ok(())
    }

    // PrinterHeaters._wait_for_temperature
    fn wait_for_temperature(&mut self, heater: usize) -> CResult {
        // Helper to wait on heater.check_busy() and report M105 temperatures
        if self.pkg_h.fileoutput {
            return Ok(());
        }
        let mut eventtime = self.monotonic();
        while !self.is_shutdown() && self.pkg_h.heaters[heater].check_busy() {
            let _print_time = self.mh.th.get_last_move_time();
            let msg = self.pkg_h.get_temp_text(eventtime);
            self.respond_raw(&msg);
            eventtime = self.pause(eventtime + 1.);
        }
        Ok(())
    }

    // PrinterHeaters.cmd_M105
    pub fn cmd_m105(&mut self) -> CResult {
        // Get Extruder Temperature
        let eventtime = self.monotonic();
        let msg = self.pkg_h.get_temp_text(eventtime);
        let did_ack = self.ack(Some(&msg));
        if !did_ack {
            self.respond_raw(&msg);
        }
        Ok(())
    }

    // Heater.cmd_SET_HEATER_TEMPERATURE
    pub fn cmd_set_heater_temperature(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let temp = gcmd.get_float("TARGET", Some(Some(0.)), Check::NONE)?.unwrap();
        let name = self.mux_value.clone().unwrap_or_default();
        let i = self.pkg_h.heater_index(&name).ok_or_else(|| internal(format!("kiln-host: no heater {name}")))?;
        self.heaters_set_temperature(i, temp, false)
    }

    // PrinterHeaters.cmd_TEMPERATURE_WAIT
    pub fn cmd_temperature_wait(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let sensor_name = gcmd.get("SENSOR", None)?.unwrap();
        let min_temp = gcmd.get_float("MINIMUM", Some(Some(f64::NEG_INFINITY)), Check::NONE)?.unwrap();
        let max_temp = gcmd.get_float("MAXIMUM", Some(Some(f64::INFINITY)), Check::above(min_temp))?.unwrap();
        if min_temp == f64::NEG_INFINITY && max_temp == f64::INFINITY {
            return Err(gcmd.error("Error on 'TEMPERATURE_WAIT': missing MINIMUM or MAXIMUM.".into()));
        }
        if self.pkg_h.fileoutput {
            return Ok(());
        }
        let sensor = if let Some(i) = self.pkg_h.heater_index(&sensor_name) {
            SensorRef::Heater(i)
        } else if let Some(i) = self.pkg_h.heater_by_name(&sensor_name) {
            // printer.lookup_object(sensor_name): a heater's object
            // ("heater_generic chamber", stage 17)
            SensorRef::Heater(i)
        } else if let Some(i) = self.pkg_h.sensors.iter().position(|s| s.full_name == sensor_name) {
            SensorRef::Generic(i)
        } else {
            // printer.lookup_object(sensor_name)
            return Err(gcmd.error(format!("Unknown config object '{sensor_name}'")));
        };
        let mut eventtime = self.monotonic();
        while !self.is_shutdown() {
            let (temp, _target) = self.pkg_h.sensor_get_temp(sensor, eventtime);
            if temp >= min_temp && temp <= max_temp {
                return Ok(());
            }
            let _print_time = self.mh.th.get_last_move_time();
            let msg = self.pkg_h.get_temp_text(eventtime);
            self.respond_raw(&msg);
            eventtime = self.pause(eventtime + 1.);
        }
        Ok(())
    }

    // PrinterExtruder.cmd_M104 (and cmd_M109: wait)
    pub fn cmd_m104(&mut self, gcmd: &mut GCodeCommand, wait: bool) -> CResult {
        // Set Extruder Temperature
        let temp = gcmd.get_float("S", Some(Some(0.)), Check::NONE)?.unwrap();
        let index = gcmd.get_int("T", Some(None), Check { minval: Some(Num::I(0)), ..Check::NONE })?;
        let section = match index {
            Some(0) => "extruder".to_string(),
            Some(i) => format!("extruder{i}"),
            // toolhead.get_extruder(): kiln-host has one extruder
            None => "extruder".to_string(),
        };
        let Some(heater) = self.pkg_h.heater_by_name(&section) else {
            if index.is_some() {
                if temp <= 0. {
                    return Ok(());
                }
                return Err(gcmd.error("Extruder not configured".into()));
            }
            return Err(internal("kiln-host: the extruder's heater is not built"));
        };
        self.heaters_set_temperature(heater, temp, wait)
    }

    // PrinterHeaterBed.cmd_M140 (and cmd_M190: wait)
    pub fn cmd_m140(&mut self, gcmd: &mut GCodeCommand, wait: bool) -> CResult {
        // Set Bed Temperature
        let temp = gcmd.get_float("S", Some(Some(0.)), Check::NONE)?.unwrap();
        let heater = self.pkg_h.heater_by_name("heater_bed").ok_or_else(|| internal("kiln-host: the bed heater is not built"))?;
        self.heaters_set_temperature(heater, temp, wait)
    }

    /// PrinterExtruder.get_status: the heater's, can_extrude, the
    /// extruder stepper's
    pub fn extruder_status(&self, i: usize) -> PyVal {
        let h = &self.pkg_h.heaters[i];
        let PyVal::Dict(mut d) = h.get_status() else { unreachable!() };
        d.push((PyVal::str("can_extrude"), PyVal::Bool(h.can_extrude)));
        if let Some(es) = &self.extruder {
            // ExtruderStepper.get_status
            d.push((PyVal::str("pressure_advance"), PyVal::Float(es.pressure_advance)));
            d.push((PyVal::str("smooth_time"), PyVal::Float(es.smooth_time)));
            d.push((PyVal::str("motion_queue"), PyVal::opt_str(&es.motion_queue)));
        }
        PyVal::Dict(d)
    }
}

impl Host {
    // ---- M ----
    /// A package H timer's callback in live mode (verify_heater's
    /// check_event; a fault shuts the printer down)
    pub fn pkg_h_timer(&mut self, i: usize, eventtime: f64) -> f64 {
        let pkg_h::Timer::Check(c) = self.pkg_h.timers[i].0;
        match self.pkg_h.check_event(c, eventtime) {
            super::verify_heater::Check::Next(w) => {
                self.pkg_h.timers[i].1 = w;
                w
            }
            super::verify_heater::Check::Fault(msg) => {
                self.invoke_shutdown(&msg);
                pkg_h::NEVER
            }
        }
    }
    // ---- M end ----
}

/// An error of a heaters.py function called from a timer or callback
pub fn callback_error(e: CommandError) -> String {
    e.0.trim_start_matches(crate::gcode::INTERNAL).to_string()
}

#[cfg(test)]
mod tests {
    use super::*;
    use kiln_config::modules::heaters::Convert;

    fn heater(control: ControlConfig) -> Heater {
        let c = HeaterConfig {
            name: "extruder".into(),
            short_name: "extruder".into(),
            sensor: kiln_config::modules::heaters::Sensor {
                name: "extruder".into(),
                sensor_type: "Generic 3950".into(),
                sensor_pin: None,
                report_time_delta: 0.300,
                convert: Convert::None,
                runtime: None,
            },
            min_temp: 0.,
            max_temp: 350.,
            min_extrude_temp: 170.,
            max_power: 1.,
            smooth_time: 1.,
            control,
            heater_pin: "PA8".into(),
            pwm_cycle_time: 0.1,
            pwm_delay: 0.3,
            runtime: None,
        };
        let sensor = AdcSensor {
            convert: Convert::None,
            mcu_adc: McuAdc::new(1, "PA0"),
            mcu_cal: std::cell::Cell::new((0., 0.)),
            minmax: std::cell::Cell::new((0., 0.)),
        };
        Heater::new(&c, HeaterSensor::Adc(sensor), McuPwm::new(1, "PA8", false), true)
    }

    // texts as CPython formats them ('%.1f', '%.0f', '%.3f': half-even on
    // the exact value)
    #[test]
    fn texts() {
        let mut h = heater(ControlConfig::Pid { kp: 20.651 / 255., ki: 1.48 / 255., kd: 72.021 / 255. });
        assert_eq!(h.set_temp(400.).unwrap_err().0, "Requested temperature (400.0) out of range (0.0:350.0)");
        assert_eq!(h.set_temp(-5.).unwrap_err().0, "Requested temperature (-5.0) out of range (0.0:350.0)");
        // 0 is never out of range
        h.min_temp = 10.;
        h.set_temp(0.).unwrap();
        h.set_temp(220.5).unwrap();
        h.last_temp = 24.75;
        h.out.last_pwm_value = 0.0625;
        assert_eq!(h.stats(0., false), (true, "extruder: target=220 temp=24.8 pwm=0.062".to_string()));
        assert_eq!(h.out.verify_mainthread_time, MAX_MAINTHREAD_TIME);
        h.target_temp = 221.5;
        h.last_temp = 24.85;
        h.out.last_pwm_value = 0.0005;
        assert_eq!(h.stats(3., true), (true, "extruder: target=222 temp=24.9 pwm=0.001".to_string()));
        assert_eq!(h.out.verify_mainthread_time, MAX_MAINTHREAD_TIME, "not updated after a shutdown");
        h.target_temp = 0.;
        assert!(!h.stats(0., false).0);
        h.last_temp = 50.5;
        assert!(h.stats(0., false).0);
    }

    // Heater.get_temp: 0 once the last reading is older than
    // QUELL_STALE_TIME
    #[test]
    fn get_temp_quell() {
        let mut h = heater(ControlConfig::Watermark { max_delta: 2. });
        h.smoothed_temp = 40.;
        h.target_temp = 60.;
        h.last_temp_time = 10.;
        assert_eq!(h.get_temp(17.), (40., 60.));
        assert_eq!(h.get_temp(17.000001), (0., 60.));
        assert!(h.check_busy());
        h.smoothed_temp = 58.5;
        assert!(!h.check_busy());
    }

    // ControlPID.__init__: no integral limit with Ki 0 (temp_integ_max 0)
    #[test]
    fn pid_integ_max() {
        let h = heater(ControlConfig::Pid { kp: 1., ki: 0., kd: 0. });
        let Control::Pid(c) = &h.control else { panic!() };
        assert_eq!((c.temp_integ_max, c.prev_temp, c.min_deriv_time), (0., AMBIENT_TEMP, 1.));
        let h = heater(ControlConfig::Pid { kp: 1., ki: 0.5, kd: 0. });
        let Control::Pid(c) = &h.control else { panic!() };
        assert_eq!(c.temp_integ_max, 2.);
    }
}
