//! temperature_sensor.py: PrinterSensorGeneric (temperature_callback,
//! get_temp, stats, get_status with measured_min/max). The config is the
//! shape's; the sensor is the ADC sensor kiln-host made at its setup_pin,
//! or (stage 12) temperature_host.py's or temperature_combined.py's
//! (sensors.rs).

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::heaters::PrinterSensorGeneric as SensorConfig;
use kiln_config::printer::{Object, Printer};
use kiln_config::{PyVal as CPyVal, Result};
use kiln_motion::py;

use super::adc_temperature::AdcSensor;
use super::sensors::{self, CombinedSensor, HostSensor};
use super::pkg_h::{self, SensorRef};
use crate::load;
use crate::pyval::PyVal;

/// temperature_sensor.PrinterSensorGeneric
pub struct SensorGeneric {
    /// config.get_name().split()[-1]
    pub name: String,
    /// config.get_name() (the object's and TEMPERATURE_WAIT's name)
    pub full_name: String,
    pub sensor: SensorKind,
    pub min_temp: f64,
    pub max_temp: f64,
    pub last_temp: f64,
    pub measured_min: f64,
    pub measured_max: f64,
    /// stage 12: the temperature_fan this sensor belongs to (Rt.temp_fans;
    /// None: a temperature_sensor) and its target_temp
    pub fan: Option<usize>,
    pub target: f64,
    /// batch hw: the heater whose sensor this is (a temperature_host or
    /// temperature_combined sensor_type of a heater; full_name empty)
    pub heater: Option<usize>,
    /// batch hw2: z_thermal_adjust's or temperature_probe's smoothed
    /// temperature (its callback, get_temp, stats and status)
    pub hw2: Option<Rc<std::cell::RefCell<super::hw2_temp::Smooth>>>,
}

/// The sensor of a temperature_sensor section
pub enum SensorKind {
    Adc(AdcSensor),
    /// temperature_host.Temperature_HOST
    Host(HostSensor),
    /// temperature_combined.PrinterSensorCombined
    Combined(CombinedSensor),
    /// spi_temperature's chips (stage 17)
    Spi(Rc<super::spi_temperature::SpiSensor>),
    /// batch hw: the I2C and 1-wire sensors (hw_sensors.rs)
    Bus(Rc<super::hw_sensors::BusRt>),
}

impl SensorKind {
    pub fn adc(&self) -> Option<&AdcSensor> {
        match self {
            SensorKind::Adc(a) => Some(a),
            _ => None,
        }
    }
}

impl SensorGeneric {
    // PrinterSensorGeneric.temperature_callback; true: a
    // temperature_probe's _check_kick_next to register (kick_next)
    pub fn temperature_callback(&mut self, _read_time: f64, temp: f64) -> Option<&'static str> {
        if let Some(s) = &self.hw2 {
            return s.borrow_mut().temperature_callback(_read_time, temp);
        }
        self.last_temp = temp;
        if py::truthy(temp) {
            self.measured_min = py::min2(self.measured_min, temp);
            self.measured_max = py::max2(self.measured_max, temp);
        }
        None
    }

    // PrinterSensorGeneric.get_temp (TemperatureFan.get_temp: its target)
    pub fn get_temp(&self) -> (f64, f64) {
        if let Some(s) = &self.hw2 {
            return s.borrow().get_temp();
        }
        (self.last_temp, if self.fan.is_some() { self.target } else { 0. })
    }

    // PrinterSensorGeneric.stats
    pub fn stats(&self) -> (bool, String) {
        if let Some(s) = &self.hw2 {
            return s.borrow().stats();
        }
        (false, format!("{}: temp={}", self.name, py::fmt_f(self.last_temp, 1)))
    }

    // PrinterSensorGeneric.get_status
    pub fn get_status(&self) -> PyVal {
        if let Some(s) = &self.hw2 {
            return s.borrow().get_status();
        }
        PyVal::dict(vec![
            ("temperature", PyVal::Float(py::round_ndigits(self.last_temp, 2))),
            ("measured_min_temp", PyVal::Float(py::round_ndigits(self.measured_min, 2))),
            ("measured_max_temp", PyVal::Float(py::round_ndigits(self.measured_max, 2))),
        ])
    }
}

// temperature_sensor.load_config_prefix (PrinterSensorGeneric.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = (p.registry.shape("temperature_sensor").load_config_prefix.unwrap())(p, config)?;
    let c = o.clone().downcast::<SensorConfig>().map_err(|_| load::not_ported("temperature_sensor object"))?;
    if attach(p, config, &c.sensor, &c.name, c.min_temp, c.max_temp, None)?.is_some() {
        // pheaters.register_sensor(config, self)
        p.gcode.set_mux_handler("TEMPERATURE_WAIT", &CPyVal::Str(config.get_name().to_string()), Cmd::Ported("TEMPERATURE_WAIT"))?;
    }
    Ok(o)
}

/// pheaters.setup_sensor's sensor, setup_minmax and setup_callback for
/// the object of `config` (a temperature_sensor, or with `fan` a
/// temperature_fan: Rt.temp_fans' index): its entry in package H's
/// sensors. None: a sensor type kiln-host has no runtime for (a limit).
pub fn attach(
    p: &mut Printer,
    config: &ConfigWrapper,
    cfg: &kiln_config::modules::heaters::Sensor,
    name: &str,
    min_temp: f64,
    max_temp: f64,
    fan: Option<usize>,
) -> Result<Option<usize>> {
    if let Some(r) = sensors::load_other(p, config, cfg, name, min_temp, max_temp) {
        let kind = r?;
        let i = push(p, name, config, min_temp, max_temp, kind, fan);
        sensors::after_load(p, i);
        return Ok(Some(i));
    }
    // stage 17: an spi_temperature chip (setup_minmax, setup_callback)
    if let Some(s) = cfg.runtime.clone().and_then(|o| o.downcast::<super::spi_temperature::SpiSensor>().ok()) {
        s.setup_minmax(min_temp, max_temp)?;
        let i = push(p, name, config, min_temp, max_temp, SensorKind::Spi(s.clone()), fan);
        use super::spi_temperature::Target;
        s.target.set(Some(match fan {
            Some(_) => Target::Fan(i),
            None => Target::Sensor(SensorRef::Generic(i)),
        }));
        return Ok(Some(i));
    }
    // batch hw: an I2C or 1-wire sensor
    if let Some(s) = cfg.runtime.clone().and_then(|o| o.downcast::<super::hw_sensors::BusRt>().ok()) {
        s.setup_minmax(min_temp, max_temp);
        let i = push(p, name, config, min_temp, max_temp, SensorKind::Bus(s.clone()), fan);
        use super::spi_temperature::Target;
        s.target.set(Some(match fan {
            Some(_) => Target::Fan(i),
            None => Target::Sensor(SensorRef::Generic(i)),
        }));
        return Ok(Some(i));
    }
    let Some(sensor) = AdcSensor::of(cfg) else {
        load::build(p).borrow_mut().limits.push(format!("temperature sensor type '{}' ({})", cfg.sensor_type, config.get_name()));
        return Ok(None);
    };
    // self.sensor.setup_minmax(self.min_temp, self.max_temp)
    sensor.setup_minmax(cfg, min_temp, max_temp)?;
    let adc = sensor.mcu_adc.clone();
    let i = push(p, name, config, min_temp, max_temp, SensorKind::Adc(sensor), fan);
    if let kiln_config::modules::heaters::Convert::Mcu { .. } = cfg.convert {
        if p.start_args.contains_key("debugoutput") {
            // PrinterTemperatureMCU.__init__ in batch mode: the plain
            // sampling, no mcu_identify handler
            use super::adc_temperature::{REPORT_TIME, SAMPLE_COUNT, SAMPLE_TIME};
            adc.setup_adc_sample(REPORT_TIME, SAMPLE_TIME, SAMPLE_COUNT, 1, 0., 1., 0);
        } else {
            load::on_with(p, "klippy:mcu_identify", move |h, _| h.temperature_mcu_identify(i));
        }
    }
    // self.sensor.setup_callback(self.temperature_callback)
    if fan.is_some() {
        // temperature_fan's callback drives its fan: the Host's
        adc.setup_adc_callback(Rc::new(move |cx, samples| load::host_of(cx).sensor_adc_report(i, samples)));
    } else {
        adc.setup_adc_callback(Rc::new(move |cx, samples| pkg_h::state_of(cx).sensor_callback(SensorRef::Generic(i), samples)));
    }
    Ok(Some(i))
}

/// batch hw: a heater's temperature_host or temperature_combined sensor
/// (the factory's object, made before Heater.__init__): its entry in
/// package H's sensors, without a name (None: another sensor type).
/// `heater_attached` then sets the heater.
pub fn load_heater_other(p: &mut Printer, config: &ConfigWrapper, cfg: &kiln_config::modules::heaters::Sensor, min_temp: f64, max_temp: f64) -> Option<Result<usize>> {
    let name = config.get_name().split(kiln_config::py::isspace).filter(|w| !w.is_empty()).last().unwrap_or("").to_string();
    let kind = match sensors::load_other(p, config, cfg, &name, min_temp, max_temp)? {
        Ok(k) => k,
        Err(e) => return Some(Err(e)),
    };
    let i = push(p, &name, config, min_temp, max_temp, kind, None);
    load::build(p).borrow_mut().x.pkg_h.sensors[i].full_name = String::new();
    Some(Ok(i))
}

/// The heater of sensor `i` (load_heater_other's), then the sensor's
/// event handlers
pub fn heater_attached(p: &mut Printer, i: usize, heater: usize) {
    load::build(p).borrow_mut().x.pkg_h.sensors[i].heater = Some(heater);
    sensors::after_load(p, i);
}

/// The SensorGeneric of a loaded section in package H's list: its index
fn push(p: &Printer, name: &str, config: &ConfigWrapper, min_temp: f64, max_temp: f64, sensor: SensorKind, fan: Option<usize>) -> usize {
    let s = SensorGeneric {
        name: name.to_string(),
        full_name: config.get_name().to_string(),
        sensor,
        min_temp,
        max_temp,
        last_temp: 0.,
        measured_min: 99999999.,
        measured_max: 0.,
        fan,
        target: 0.,
        heater: None,
        hw2: None,
    };
    let b = load::build(p);
    let mut b = b.borrow_mut();
    b.x.pkg_h.sensors.push(s);
    b.x.pkg_h.sensors.len() - 1
}

impl crate::printer::Host {
    /// An MCU_adc report of a temperature_fan's sensor (the sensor's
    /// adc_callback, then TemperatureFan.temperature_callback); an
    /// exception is logged, as a serial callback's
    pub fn sensor_adc_report(&mut self, i: usize, samples: &[(f64, f64)]) {
        let r = match self.pkg_h.sensors[i].sensor.adc() {
            Some(a) => a.adc_callback(samples),
            None => return,
        };
        match r {
            Ok((read_time, temp)) => self.sensor_temperature_callback(i, read_time, temp),
            Err(e) => self.pkg_h.log("ERROR", &format!("Exception in serial callback: {e}")),
        }
    }

    /// The temperature callback of package H's sensor `i`: a
    /// temperature_sensor's, or a temperature_fan's (its control)
    pub fn sensor_temperature_callback(&mut self, i: usize, read_time: f64, temp: f64) {
        if let Some(hi) = self.pkg_h.sensors[i].heater {
            // Heater.temperature_callback
            self.pkg_h.sensor_temperature(SensorRef::Heater(hi), read_time, temp);
            self.sync_can_extrude(hi);
            return;
        }
        match self.pkg_h.sensors[i].fan {
            None => {
                if let Some(n) = self.pkg_h.sensors[i].temperature_callback(read_time, temp) {
                    super::pkg_h::kick_next(&self.reactor, i, n);
                }
            }
            Some(j) => {
                // TemperatureFan.temperature_callback
                self.pkg_h.sensors[i].last_temp = temp;
                if let Err(e) = super::temperature_fan::control_callback(self, j, read_time, temp) {
                    self.pkg_h.log("ERROR", &format!("Exception in serial callback: {}", e.0));
                }
            }
        }
    }
}
