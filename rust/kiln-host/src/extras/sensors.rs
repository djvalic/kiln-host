//! The temperature sensors without an MCU ADC (stage 12): temperature_host.py
//! (the SoC's thermal zone file, Temperature_HOST) and
//! temperature_combined.py (PrinterSensorCombined over other objects'
//! statuses), as the sensor of a [temperature_sensor] section
//! (temperature_sensor.rs's SensorKind). Their config is kiln-config's
//! shape (modules/heaters.rs, Convert::Host and Convert::Combined).
//!
//! Both sample on a reactor timer. temperature_host has none in batch mode
//! (it returns before registering it, as Python). temperature_combined's
//! timer is a wall-clock timer from klippy:ready: as kiln-host's other
//! wall-clock timers it runs in live mode only; in klippy's batch runs it
//! reads temperatures of 0 (no ADC reports), keeps last_temp at 0 (`if
//! temp:`) and calls back 0, which changes nothing (a min_temp above 0
//! would shut klippy down at a wall-clock time: the oracle's cases don't).
//! Batch hw: a heater's sensor too (heaters.rs HeaterSensor::Other, an
//! unnamed entry of package H's sensors whose callback is the heater's).

use std::io::{Read, Seek, SeekFrom};
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::heaters::Convert;
use kiln_config::printer::Printer;
use kiln_motion::py;
use kiln_reactor::{NEVER, NOW};

use super::temperature_sensor::SensorKind;
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// temperature_host.HOST_REPORT_TIME
pub const HOST_REPORT_TIME: f64 = 1.0;
/// temperature_combined.REPORT_TIME
pub const COMBINED_REPORT_TIME: f64 = 0.300;

/// temperature_host.Temperature_HOST
pub struct HostSensor {
    /// config.get_name().split()[-1]
    pub name: String,
    pub path: String,
    pub temp: f64,
    pub min_temp: f64,
    pub max_temp: f64,
    /// the file opened at load (live mode)
    pub file: Option<std::sync::Arc<std::fs::File>>,
    /// aio.allocate_executor("temperature_host")
    pub executor: super::aio_executor::Executor,
    pub timer: Option<kiln_reactor::Timer<Host>>,
}

/// temperature_combined.PrinterSensorCombined
pub struct CombinedSensor {
    pub name: String,
    pub sensor_names: Vec<String>,
    pub max_deviation: f64,
    /// combination_method: min, max or mean
    pub method: String,
    pub last_temp: f64,
    pub min_temp: f64,
    pub max_temp: f64,
    pub humidity: Option<f64>,
    pub pressure: Option<f64>,
    pub gas: Option<f64>,
    pub timer: Option<kiln_reactor::Timer<Host>>,
}

/// hook_host_sensor's file and sample timer, until load_other takes them
pub struct HostOpen(std::cell::RefCell<Option<(std::fs::File, kiln_reactor::Timer<Host>)>>);

// Temperature_HOST.__init__ from register_timer to the file's open (the
// heaters hook host_sensor, live mode): the timer of package H's next
// sensor (load_other's caller pushes it next: a temperature_sensor's or a
// heater's)
#[optimize(size)]
pub fn hook_host_sensor(p: &mut Printer, _config: &ConfigWrapper, name: &str, path: &str) -> kiln_config::Result<Option<kiln_config::printer::Object>> {
    // self.sample_timer = reactor.register_timer(...)
    let i = load::build(p).borrow().x.pkg_h.sensors.len();
    let b = load::build(p);
    let tname = format!("_sample_pi_temperature [{name}]");
    let timer = b.borrow().reactor.register_timer(&tname, Rc::new(move |h: &mut Host, e| h.host_sample(i, e)), NEVER);
    // self.file_handle = self.executor.submit(open, path, "r")
    crate::live::replay::load_aio(p);
    match std::fs::File::open(path) {
        Ok(f) => Ok(Some(Rc::new(HostOpen(std::cell::RefCell::new(Some((f, timer))))))),
        Err(_) => Err(kiln_config::Error::config(format!("Unable to open temperature file '{path}'"))),
    }
}

/// The sensor of a temperature_sensor section that has no MCU ADC (None:
/// an ADC sensor, or one not ported): Temperature_HOST.__init__ or
/// PrinterSensorCombined.__init__, then setup_minmax
#[optimize(size)]
pub fn load_other(
    p: &mut Printer,
    config: &ConfigWrapper,
    c: &kiln_config::modules::heaters::Sensor,
    name: &str,
    min_temp: f64,
    max_temp: f64,
) -> Option<kiln_config::Result<SensorKind>> {
    let name = name.to_string();
    Some(Ok(match &c.convert {
        Convert::Host { path } => {
            let _ = (config, p);
            // the timer and the file of hook_host_sensor (none in batch
            // mode)
            let (file, timer) = c.runtime.as_ref().and_then(|o| o.downcast_ref::<HostOpen>()).and_then(|o| o.0.borrow_mut().take()).unzip();
            SensorKind::Host(HostSensor { name, path: path.clone(), temp: 0., min_temp, max_temp, file: file.map(std::sync::Arc::new), executor: super::aio_executor::Executor::new("temperature_host"), timer })
        }
        Convert::Combined { sensor_list, max_deviation, method } => {
            let i = load::build(p).borrow().x.pkg_h.sensors.len();
            let b = load::build(p);
            let tname = format!("_temperature_update_event [{name}]");
            let timer = b.borrow().reactor.register_timer(&tname, Rc::new(move |h: &mut Host, e| h.combined_update_event(i, e)), NEVER);
            SensorKind::Combined(CombinedSensor {
                name,
                sensor_names: sensor_list.clone(),
                max_deviation: *max_deviation,
                method: method.clone(),
                last_temp: 0.,
                min_temp,
                max_temp,
                humidity: None,
                pressure: None,
                gas: None,
                timer: Some(timer),
            })
        }
        _ => return None,
    }))
}

/// The event handlers of sensor `i` (package H's sensors), after it is in
/// the list
#[optimize(size)]
pub fn after_load(p: &mut Printer, i: usize) {
    let live = load::build(p).borrow().live.is_some();
    let host = matches!(load::build(p).borrow().x.pkg_h.sensors[i].sensor, SensorKind::Host(_));
    if host {
        if p.start_args.contains_key("debugoutput") {
            return;
        }
        // handle_connect: update_timer(sample_timer, NOW)
        load::on_with(p, "klippy:connect", move |h, _| {
            if let SensorKind::Host(s) = &h.pkg_h.sensors[i].sensor {
                let t = s.timer.clone().unwrap();
                h.reactor.update_timer(&t, NOW);
            }
            Ok(())
        });
        // handle_disconnect: file_handle.close()
        load::on_with(p, "klippy:disconnect", move |h, _| {
            if let SensorKind::Host(s) = &mut h.pkg_h.sensors[i].sensor {
                s.file = None;
            }
            Ok(())
        });
        return;
    }
    // _handle_connect: the sensors' statuses checked on the runtime's
    // objects (kiln-config's shape made the same checks on its model)
    load::on_with(p, "klippy:connect", move |h, _| h.combined_connect(i));
    // _handle_ready: the update timer 1 s later (live mode, see the
    // module doc)
    load::on_with(p, "klippy:ready", move |h, _| {
        if live && let SensorKind::Combined(s) = &h.pkg_h.sensors[i].sensor {
            let t = s.timer.clone().unwrap();
            let w = h.monotonic() + 1.;
            h.reactor.update_timer(&t, w);
        }
        Ok(())
    });
}

/// A status dict's value of `key` (None: no such key)
#[optimize(size)]
fn status_get<'a>(st: &'a PyVal, key: &str) -> Option<&'a PyVal> {
    let PyVal::Dict(items) = st else { return None };
    items.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == key)).map(|(_, v)| v)
}

#[optimize(size)]
fn num(v: &PyVal) -> Option<f64> {
    match v {
        PyVal::Float(f) => Some(*f),
        PyVal::Int(i) => Some(*i as f64),
        PyVal::Bool(b) => Some(*b as i64 as f64),
        _ => None,
    }
}

/// temperature_combined's algos: min, max (the first of equal items),
/// mean (sum(values) / len(values); None for no values)
#[optimize(size)]
fn apply_mode(method: &str, values: &[f64]) -> Option<f64> {
    let first = *values.first()?;
    Some(match method {
        "min" => values[1..].iter().fold(first, |a, &b| py::min2(a, b)),
        "max" => values[1..].iter().fold(first, |a, &b| py::max2(a, b)),
        _ => py::sum(values) / values.len() as f64,
    })
}

// _get_sample: seek(0), read()
#[optimize(size)]
fn host_get_sample(file: Option<&std::fs::File>) -> Result<String, (&'static str, String)> {
    let Some(mut f) = file else { return Err(("ValueError", "I/O operation on closed file.".to_string())) };
    let mut text = String::new();
    f.seek(SeekFrom::Start(0)).and_then(|_| f.read_to_string(&mut text)).map_err(|e| ("OSError", e.to_string()))?;
    Ok(text)
}

impl Host {
    // Temperature_HOST._sample_pi_temperature
    #[optimize(size)]
    fn host_sample(&mut self, i: usize, _eventtime: f64) -> f64 {
        let SensorKind::Host(s) = &self.pkg_h.sensors[i].sensor else { return NEVER };
        let file = s.file.clone();
        // executor.submit(_get_sample): in a live run in the module's
        // thread (a sensor driver may sleep in the read)
        let raw = self.executor_run(
            |h| match &mut h.pkg_h.sensors[i].sensor {
                SensorKind::Host(s) => s.executor.sender(),
                _ => None,
            },
            move || host_get_sample(file.as_deref()),
        );
        let parsed = raw.and_then(|t| py::parse_float(&t).map_err(|_| ("ValueError", format!("could not convert string to float: {}", py::repr_str(&t)))));
        let temp = match parsed {
            Ok(v) => v / 1000.0,
            Err((ty, msg)) => {
                kiln_serial::log::exception("temperature_host: Error reading data", ty, &msg);
                if let SensorKind::Host(s) = &mut self.pkg_h.sensors[i].sensor {
                    s.temp = 0.0;
                }
                return NEVER;
            }
        };
        let (min_temp, max_temp) = {
            let SensorKind::Host(s) = &mut self.pkg_h.sensors[i].sensor else { return NEVER };
            s.temp = temp;
            (s.min_temp, s.max_temp)
        };
        if temp < min_temp {
            self.invoke_shutdown(&format!("HOST temperature {} below minimum temperature of {}.", py::fmt_f(temp, 1), py::fmt_f(min_temp, 1)));
        }
        if temp > max_temp {
            self.invoke_shutdown(&format!("HOST temperature {} above maximum temperature of {}.", py::fmt_f(temp, 1), py::fmt_f(max_temp, 1)));
        }
        let measured_time = self.monotonic();
        let read_time = self.pkg_h.estimated_print_time(measured_time);
        self.sensor_temperature_callback(i, read_time, temp);
        measured_time + HOST_REPORT_TIME
    }

    // PrinterSensorCombined._handle_connect
    #[optimize(size)]
    fn combined_connect(&mut self, i: usize) -> kiln_config::Result<()> {
        let names = match &self.pkg_h.sensors[i].sensor {
            SensorKind::Combined(s) => s.sensor_names.clone(),
            _ => return Ok(()),
        };
        let now = self.monotonic();
        for n in &names {
            if self.printer.lookup_object_opt(n).is_none() {
                return Err(kiln_config::Error::config(format!("Unknown config object '{n}'")));
            }
            if super::pkg_j::has_no_status(n) {
                return Err(kiln_config::Error::config(format!("'{n}' does not have a status.")));
            }
            let st = match self.get_status(n, now) {
                Some(Ok(st)) => st,
                Some(Err(e)) => return Err(kiln_config::Error::config(e)),
                None => return Err(load::not_ported(format!("temperature_combined over '{n}' (its status)"))),
            };
            match status_get(&st, "temperature") {
                None => return Err(kiln_config::Error::config(format!("'{n}' does not report a temperature."))),
                Some(PyVal::None) => return Err(kiln_config::Error::config(format!("Temperature monitor '{n}' is not supported"))),
                Some(_) => {}
            }
        }
        Ok(())
    }

    // PrinterSensorCombined._temperature_update_event
    #[optimize(size)]
    fn combined_update_event(&mut self, i: usize, eventtime: f64) -> f64 {
        let (names, method, max_dev) = match &self.pkg_h.sensors[i].sensor {
            SensorKind::Combined(s) => (s.sensor_names.clone(), s.method.clone(), s.max_deviation),
            _ => return NEVER,
        };
        let statuses: Vec<PyVal> = names.iter().map(|n| self.get_status(n, eventtime).and_then(|r| r.ok()).unwrap_or(PyVal::None)).collect();
        // update_temp
        let values: Vec<f64> = statuses.iter().map(|st| status_get(st, "temperature").and_then(num).unwrap_or(0.)).collect();
        if let (Some(mx), Some(mn)) = (apply_mode("max", &values), apply_mode("min", &values))
            && mx - mn > max_dev
        {
            self.invoke_shutdown(&format!(
                "COMBINED SENSOR maximum deviation exceeded limit of {}, max sensor value {}, min sensor value {}.",
                py::fmt_f(max_dev, 1),
                py::fmt_f(mx, 1),
                py::fmt_f(mn, 1)
            ));
        }
        let temp = apply_mode(&method, &values);
        // update_additional
        let extra = |key: &str| -> Vec<f64> { statuses.iter().filter_map(|st| status_get(st, key)).filter_map(num).collect() };
        let (hum, pres, gas) = (extra("humidity"), extra("pressure"), extra("gas"));
        let (last_temp, min_temp, max_temp) = {
            let SensorKind::Combined(s) = &mut self.pkg_h.sensors[i].sensor else { return NEVER };
            if let Some(t) = temp
                && py::truthy(t)
            {
                s.last_temp = t;
            }
            for (vals, slot) in [(&hum, &mut s.humidity), (&pres, &mut s.pressure), (&gas, &mut s.gas)] {
                if let Some(v) = apply_mode(&method, vals)
                    && py::truthy(v)
                {
                    *slot = Some(v);
                }
            }
            (s.last_temp, s.min_temp, s.max_temp)
        };
        if last_temp < min_temp {
            self.invoke_shutdown(&format!(
                "COMBINED SENSOR temperature {} below minimum temperature of {}.",
                py::fmt_f(last_temp, 1),
                py::fmt_f(min_temp, 1)
            ));
        }
        if last_temp > max_temp {
            self.invoke_shutdown(&format!(
                "COMBINED SENSOR temperature {} above maximum temperature of {}.",
                py::fmt_f(last_temp, 1),
                py::fmt_f(max_temp, 1)
            ));
        }
        let measured_time = self.monotonic();
        let read_time = self.pkg_h.estimated_print_time(measured_time);
        self.sensor_temperature_callback(i, read_time, last_temp);
        measured_time + COMBINED_REPORT_TIME
    }
}

/// The status of "temperature_host NAME" / "temperature_combined NAME"
/// (None: not one of them)
#[optimize(size)]
pub fn status(h: &Host, name: &str) -> Option<PyVal> {
    let (module, sname) = name.split_once(' ')?;
    for s in &h.pkg_h.sensors {
        match (&s.sensor, module) {
            // Temperature_HOST.get_status
            (SensorKind::Host(x), "temperature_host") if x.name == sname => {
                return Some(PyVal::dict(vec![("temperature", PyVal::Float(py::round_ndigits(x.temp, 2)))]));
            }
            // PrinterSensorCombined.get_status
            (SensorKind::Combined(x), "temperature_combined") if x.name == sname => {
                let mut d = vec![("temperature", PyVal::Float(py::round_ndigits(x.last_temp, 2)))];
                for (k, v) in [("humidity", x.humidity), ("pressure", x.pressure), ("gas", x.gas)] {
                    if let Some(v) = v {
                        d.push((k, PyVal::Float(v)));
                    }
                }
                return Some(PyVal::dict(d));
            }
            _ => {}
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    // _get_sample reads from the start each time; a closed file is
    // Python's ValueError
    #[test]
    fn host_sample_reads_again() {
        let p = std::env::temp_dir().join(format!("kiln-host-temp-{}", std::process::id()));
        std::fs::write(&p, "47250\n").unwrap();
        let f = std::fs::File::open(&p).unwrap();
        assert_eq!(host_get_sample(Some(&f)).unwrap(), "47250\n");
        std::fs::write(&p, "48000\n").unwrap();
        assert_eq!(host_get_sample(Some(&f)).unwrap(), "48000\n");
        assert_eq!(host_get_sample(None).unwrap_err(), ("ValueError", "I/O operation on closed file.".to_string()));
        let _ = std::fs::remove_file(&p);
    }


    #[test]
    #[optimize(size)]
    fn modes() {
        assert_eq!(apply_mode("min", &[3., 1., 2.]), Some(1.));
        assert_eq!(apply_mode("max", &[3., 1., 5.]), Some(5.));
        assert_eq!(apply_mode("mean", &[1., 2.]), Some(1.5));
        assert_eq!(apply_mode("mean", &[]), None);
        // the first of equal items (min(0.0, -0.0) is 0.0)
        assert!(apply_mode("min", &[0.0, -0.0]).unwrap().is_sign_positive());
    }
}
