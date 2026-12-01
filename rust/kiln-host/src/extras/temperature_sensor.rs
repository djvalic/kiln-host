//! temperature_sensor.py: PrinterSensorGeneric (temperature_callback,
//! get_temp, stats, get_status with measured_min/max). The config is the
//! shape's; the ADC sensor kiln-host made at its setup_pin.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::heaters::PrinterSensorGeneric as SensorConfig;
use kiln_config::printer::{Object, Printer};
use kiln_config::{PyVal as CPyVal, Result};
use kiln_motion::py;

use super::adc_temperature::AdcSensor;
use super::pkg_h::{self, SensorRef};
use crate::load;
use crate::pyval::PyVal;

/// temperature_sensor.PrinterSensorGeneric
pub struct SensorGeneric {
    /// config.get_name().split()[-1]
    pub name: String,
    /// config.get_name() (the object's and TEMPERATURE_WAIT's name)
    pub full_name: String,
    pub sensor: AdcSensor,
    pub min_temp: f64,
    pub max_temp: f64,
    pub last_temp: f64,
    pub measured_min: f64,
    pub measured_max: f64,
}

impl SensorGeneric {
    // PrinterSensorGeneric.temperature_callback
    pub fn temperature_callback(&mut self, _read_time: f64, temp: f64) {
        self.last_temp = temp;
        if py::truthy(temp) {
            self.measured_min = py::min2(self.measured_min, temp);
            self.measured_max = py::max2(self.measured_max, temp);
        }
    }

    // PrinterSensorGeneric.get_temp
    pub fn get_temp(&self) -> (f64, f64) {
        (self.last_temp, 0.)
    }

    // PrinterSensorGeneric.stats
    pub fn stats(&self) -> (bool, String) {
        (false, format!("{}: temp={}", self.name, py::fmt_f(self.last_temp, 1)))
    }

    // PrinterSensorGeneric.get_status
    pub fn get_status(&self) -> PyVal {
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
    let Some(sensor) = AdcSensor::of(&c.sensor) else {
        load::build(p).borrow_mut().limits.push(format!("temperature sensor type '{}' ({})", c.sensor.sensor_type, config.get_name()));
        return Ok(o);
    };
    // self.sensor.setup_minmax(self.min_temp, self.max_temp)
    sensor.setup_minmax(&c.sensor, c.min_temp, c.max_temp)?;
    let adc = sensor.mcu_adc.clone();
    let s = SensorGeneric {
        name: c.name.clone(),
        full_name: config.get_name().to_string(),
        sensor,
        min_temp: c.min_temp,
        max_temp: c.max_temp,
        last_temp: 0.,
        measured_min: 99999999.,
        measured_max: 0.,
    };
    let i = {
        let b = load::build(p);
        let mut b = b.borrow_mut();
        b.x.pkg_h.sensors.push(s);
        b.x.pkg_h.sensors.len() - 1
    };
    if let kiln_config::modules::heaters::Convert::Mcu { .. } = c.sensor.convert {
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
    adc.setup_adc_callback(Rc::new(move |cx, samples| pkg_h::state_of(cx).sensor_callback(SensorRef::Generic(i), samples)));
    // pheaters.register_sensor(config, self)
    p.gcode.set_mux_handler("TEMPERATURE_WAIT", &CPyVal::Str(config.get_name().to_string()), Cmd::Ported("TEMPERATURE_WAIT"))?;
    Ok(o)
}
