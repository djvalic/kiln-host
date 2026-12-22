//! Batch hw: extras/tsl1401cl_filament_width_sensor.py
//! (FilamentWidthSensor) and extras/hall_filament_width_sensor.py
//! (HallFilamentWidthSensor): the width readings from MCU ADCs, the
//! extrude factor timer (M221 through gcode.run_script, from klippy:ready
//! every second while active), the commands and, for the hall sensor, its
//! RunoutHelper (a pkg_hw.sensors entry: QUERY_FILAMENT_SENSOR, the
//! runout events) and status. The config reads are kiln-config's shape
//! (modules/hw.rs `width_sensor_config`).
//!
//! The timer is a wall-clock reactor timer: in batch mode it runs once at
//! ready (no ADC report has come: a width of 0) and its next wake is never
//! due.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::hw::{self as shape, WidthSensor as WidthConfig, HALL_ADC, TSL_ADC};
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;
use kiln_reactor::{NEVER, NOW};

use super::filament_switch_sensor::{RunoutHelper, RunoutRef};
use super::hw_filament::FilamentSensor;
use crate::gcode::CResult;
use crate::load;
use crate::mcu_pins::McuAdc;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The sensor's runtime state
pub struct WidthRt {
    pub c: Rc<WidthConfig>,
    pub is_active: bool,
    pub is_log: bool,
    pub enable_flow_compensation: bool,
    pub sensor_disable_pending: bool,
    pub flow_comp_disable_pending: bool,
    pub array_clear_pending: bool,
    /// [position, width]
    pub filament_array: Vec<[f64; 2]>,
    /// tsl: round(value * 5, 2) (a float after the first report; int 0
    /// before); hall: round(value * 10000) (an int)
    pub last_reading: f64,
    pub last_reading2: f64,
    pub first_extruder_update_position: f64,
    pub filament_width: f64,
    pub diameter: f64,
    /// the hall sensor's RunoutHelper (pkg_hw.sensors)
    pub sensor: Option<usize>,
    pub timer: Option<kiln_reactor::Timer<Host>>,
}

// tsl1401cl_filament_width_sensor.load_config /
// hall_filament_width_sensor.load_config
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let hall = config.get_name() == "hall_filament_width_sensor";
    let mut marks = load::gen_marks(p);
    let c = Rc::new(shape::width_sensor_config(p, config, hall)?);
    let (report_time, sample_time, sample_count) = if hall { HALL_ADC } else { TSL_ADC };
    for (k, o) in c.adcs.iter().enumerate() {
        let Some(pin) = o.downcast_ref::<kiln_config::modules::core::McuPin>() else {
            load::build(p).borrow_mut().limits.push(format!("{} on an ADC that is not an MCU pin", config.get_name()));
            return Ok(c);
        };
        let mcu = load::mcu_index(p, &pin.mcu)?;
        let adc = McuAdc::new(mcu, &pin.pin);
        adc.setup_adc_sample(report_time, sample_time, sample_count, 1, 0., 1., 0);
        adc.setup_adc_callback(Rc::new(move |cx: &mut dyn std::any::Any, samples: &[(f64, f64)]| {
            load::host_of(cx).fwidth_adc_callback(k, samples);
        }));
        load::register_gen_at(p, mcu, &mut marks, adc);
    }
    let tname = if hall { "hall_extrude_factor_update_event" } else { "tsl_extrude_factor_update_event" };
    let timer = load::build(p).borrow().reactor.register_timer(tname, Rc::new(|h: &mut Host, et| h.fwidth_update_event(et)), NEVER);
    let mut cmds = vec!["QUERY_FILAMENT_WIDTH", "RESET_FILAMENT_WIDTH_SENSOR", "DISABLE_FILAMENT_WIDTH_SENSOR", "ENABLE_FILAMENT_WIDTH_SENSOR"];
    if hall {
        cmds.extend(["QUERY_RAW_FILAMENT_WIDTH", "ENABLE_FILAMENT_WIDTH_LOG", "DISABLE_FILAMENT_WIDTH_LOG"]);
    }
    for cmd in cmds {
        p.gcode.set_handler(cmd, Cmd::Ported(cmd))?;
    }
    // the hall sensor's RunoutHelper(config), sensor_enabled = is_active
    let mut sensor = None;
    if let Some(rh) = &c.runout_helper {
        let i = {
            let b = super::modules(p);
            let mut b = b.borrow_mut();
            let st = &mut b.x.pkg_hw.sensors;
            let mut helper = RunoutHelper::new(rh);
            helper.sensor_enabled = c.is_active as i128;
            st.push(FilamentSensor { full_name: config.get_name().to_string(), runout_helper: helper, encoder: None });
            st.len() - 1
        };
        for cmd in ["QUERY_FILAMENT_SENSOR", "SET_FILAMENT_SENSOR"] {
            p.gcode.set_mux_handler(cmd, &kiln_config::PyVal::Str(rh.name.clone()), Cmd::Ported(cmd))?;
        }
        sensor = Some(i);
    }
    super::modules(p).borrow_mut().x.pkg_hw.width = Some(WidthRt {
        c: c.clone(),
        is_active: c.is_active,
        is_log: c.is_log,
        enable_flow_compensation: c.enable_flow_compensation,
        sensor_disable_pending: false,
        flow_comp_disable_pending: false,
        array_clear_pending: false,
        filament_array: Vec::new(),
        last_reading: 0.,
        last_reading2: 0.,
        first_extruder_update_position: 0.,
        filament_width: c.nominal_filament_dia,
        diameter: c.nominal_filament_dia,
        sensor,
        timer: Some(timer),
    });
    // handle_ready (registered before RunoutHelper's)
    load::on_with(p, "klippy:ready", |h, _| {
        let t = h.pkg_hw.width.as_ref().and_then(|w| w.timer.clone()).unwrap();
        h.reactor.update_timer(&t, NOW);
        Ok(())
    });
    if let Some(i) = sensor {
        // RunoutHelper._handle_ready
        load::on_with(p, "klippy:ready", move |h, _| {
            let now = h.monotonic();
            h.pkg_hw.sensors[i].runout_helper.handle_ready(now);
            Ok(())
        });
    }
    Ok(c)
}

/// round(x) of a float: an int, ties to even
#[optimize(size)]
fn round_int(x: f64) -> f64 {
    x.round_ties_even()
}

impl Host {
    #[optimize(size)]
    fn fwidth(&mut self) -> &mut WidthRt {
        self.pkg_hw.width.as_mut().expect("width sensor")
    }

    // adc_callback / adc2_callback
    #[optimize(size)]
    fn fwidth_adc_callback(&mut self, k: usize, samples: &[(f64, f64)]) {
        let Some(&(_, read_value)) = samples.last() else { return };
        let w = self.fwidth();
        if !w.c.hall {
            w.last_reading = py::round_ndigits(read_value * 5., 2);
            return;
        }
        if k == 0 {
            w.last_reading = round_int(read_value * 10000.);
            return;
        }
        w.last_reading2 = round_int(read_value * 10000.);
        if w.is_active {
            let c = &w.c;
            let diameter_new = py::round_ndigits(
                (c.dia2 - c.dia1) / (c.rawdia2 - c.rawdia1) as f64 * ((w.last_reading + w.last_reading2) - c.rawdia1 as f64) + c.dia1,
                2,
            );
            w.diameter = (5.0 * w.diameter + diameter_new) / 6.;
        } else {
            w.diameter = w.c.nominal_filament_dia;
        }
    }

    // update_filament_array(last_epos)
    #[optimize(size)]
    fn fwidth_update_array(&mut self, last_epos: f64) {
        let w = self.fwidth();
        let value = if w.c.hall { w.diameter } else { w.last_reading };
        let delay = w.c.measurement_delay;
        if let Some(last) = w.filament_array.last() {
            // Get last reading position in array & calculate next
            // reading position
            let next_reading_position = last[0] + w.c.measurement_interval as f64;
            if next_reading_position <= last_epos + delay {
                w.filament_array.push([last_epos + delay, value]);
                if w.c.hall && w.is_log {
                    let m = format!("Filament width:{}", py::fmt_f(value, 3));
                    self.respond_info(&m, true);
                }
            }
        } else {
            // add first item to array
            w.filament_array.push([delay + last_epos, value]);
            if w.c.hall {
                w.first_extruder_update_position = delay + last_epos;
            }
        }
    }

    /// round(nominal**2 / width**2 * 100): M221's percentage
    #[optimize(size)]
    fn fwidth_percentage(&self, width: f64) -> i64 {
        let n = self.pkg_hw.width.as_ref().unwrap().c.nominal_filament_dia;
        round_int(py::pow2(n) / py::pow2(width) * 100.) as i64
    }

    // extrude_factor_update_event
    #[optimize(size)]
    fn fwidth_update_event(&mut self, eventtime: f64) -> f64 {
        let r = if self.fwidth().c.hall { self.hall_update_event(eventtime) } else { self.tsl_update_event(eventtime) };
        match r {
            Ok(t) => t,
            // an exception in a timer: klippy's run loop ends
            Err(e) => super::lis2dw::unhandled(&e),
        }
    }

    // FilamentWidthSensor.extrude_factor_update_event
    #[optimize(size)]
    fn tsl_update_event(&mut self, eventtime: f64) -> std::result::Result<f64, kiln_motion::CommandError> {
        // Update extrude factor
        let last_epos = self.mh.th.get_position()[3];
        // Update filament array for lastFilamentWidthReading
        self.fwidth_update_array(last_epos);
        let w = self.fwidth();
        // Does filament exists
        if w.last_reading > 0.5 {
            if let Some(first) = w.filament_array.first() {
                // Get first position in filament array
                let pending_position = first[0];
                if pending_position <= last_epos {
                    // Get first item in filament_array queue
                    let item = w.filament_array.remove(0);
                    let filament_width = item[1];
                    let (max_d, min_d) = (w.c.max_diameter, w.c.min_diameter);
                    if filament_width <= max_d && filament_width >= min_d {
                        let percentage = self.fwidth_percentage(filament_width);
                        self.run_script(&format!("M221 S{percentage}"))?;
                    } else {
                        self.run_script("M221 S100")?;
                    }
                }
            }
        } else {
            self.run_script("M221 S100")?;
            self.fwidth().filament_array.clear();
        }
        Ok(if self.fwidth().is_active { eventtime + 1. } else { NEVER })
    }

    // HallFilamentWidthSensor.extrude_factor_update_event
    #[optimize(size)]
    fn hall_update_event(&mut self, eventtime: f64) -> std::result::Result<f64, kiln_motion::CommandError> {
        let w = self.fwidth();
        // Handle pending operations
        if w.sensor_disable_pending || w.flow_comp_disable_pending || w.array_clear_pending {
            self.run_script("M221 S100")?;
        }
        let w = self.fwidth();
        if w.array_clear_pending {
            w.array_clear_pending = false;
            w.filament_array.clear();
        }
        if w.flow_comp_disable_pending {
            w.flow_comp_disable_pending = false;
        }
        if w.sensor_disable_pending {
            w.sensor_disable_pending = false;
            w.filament_array.clear();
            w.is_active = false;
            let i = w.sensor.unwrap();
            self.pkg_hw.sensors[i].runout_helper.sensor_enabled = 0;
            self.runout_note_filament_present(RunoutRef::Hw(i), eventtime, true);
            return Ok(NEVER);
        }
        // Update extrude factor
        let last_epos = self.mh.th.get_position()[3];
        // Update filament array for lastFilamentWidthReading
        self.fwidth_update_array(last_epos);
        let w = self.fwidth();
        let present = w.c.runout_dia_min <= w.diameter && w.diameter <= w.c.runout_dia_max;
        let i = w.sensor.unwrap();
        // Check runout
        self.runout_note_filament_present(RunoutRef::Hw(i), eventtime, present);
        let w = self.fwidth();
        // Does filament exists
        if w.diameter > w.c.runout_dia_min {
            if let Some(first) = w.filament_array.first() {
                // Get first position in filament array
                let pending_position = first[0];
                if pending_position <= last_epos {
                    // Get first item in filament_array queue
                    let item = w.filament_array.remove(0);
                    w.filament_width = item[1];
                } else if w.c.use_current_dia_while_delay && w.first_extruder_update_position == pending_position {
                    w.filament_width = w.diameter;
                } else if w.first_extruder_update_position == pending_position {
                    w.filament_width = w.c.nominal_filament_dia;
                }
                if w.enable_flow_compensation {
                    let fw = w.filament_width;
                    if fw <= w.c.max_diameter && fw >= w.c.min_diameter {
                        let percentage = self.fwidth_percentage(fw);
                        self.run_script(&format!("M221 S{percentage}"))?;
                    } else {
                        self.run_script("M221 S100")?;
                    }
                }
            }
        } else {
            if w.enable_flow_compensation {
                self.run_script("M221 S100")?;
            }
            self.fwidth().filament_array.clear();
        }
        Ok(if self.fwidth().is_active { eventtime + 1. } else { NEVER })
    }

    /// The width sensors' commands
    #[optimize(size)]
    pub fn fwidth_command(&mut self, name: &str, gcmd: &GCodeCommand) -> CResult {
        let hall = self.fwidth().c.hall;
        match (name, hall) {
            // cmd_M407
            ("QUERY_FILAMENT_WIDTH", false) => {
                let w = self.fwidth();
                let response = if w.last_reading > 0. {
                    format!("Filament dia (measured mm): {}", py::repr(w.last_reading))
                } else {
                    "Filament NOT present".to_string()
                };
                self.respond_info(&response, true);
            }
            ("QUERY_FILAMENT_WIDTH", true) => {
                let w = self.pkg_hw.width.as_ref().unwrap();
                let mut response = "Filament diameter: ".to_string();
                if w.is_active {
                    response += &format!("{} mm", py::fmt_f(w.diameter, 3));
                } else {
                    response += "sensor disabled";
                }
                response += "\nFilament state:";
                if w.is_active {
                    let present = self.pkg_hw.sensors[w.sensor.unwrap()].runout_helper.filament_present;
                    response += if present { " present" } else { " not present" };
                } else {
                    response += " sensor disabled";
                }
                response += &format!("\nWidth sensor:{}", if w.is_active { " ON" } else { " OFF" });
                response += &format!("\nFlow compensation:{}", if w.enable_flow_compensation { " ON" } else { " OFF" });
                self.respond_info(&response, true);
            }
            // cmd_ClearFilamentArray
            ("RESET_FILAMENT_WIDTH_SENSOR", false) => {
                self.fwidth().filament_array.clear();
                self.respond_info("Filament width measurements cleared!", true);
                // Set extrude multiplier to 100%
                self.run_script_from_command("M221 S100")?;
            }
            ("RESET_FILAMENT_WIDTH_SENSOR", true) => {
                let w = self.fwidth();
                w.filament_array.clear();
                if w.is_active {
                    w.array_clear_pending = true;
                } else {
                    self.run_script_from_command("M221 S100")?;
                }
                self.respond_info("Filament width measurements cleared!", true);
            }
            // cmd_M405
            ("ENABLE_FILAMENT_WIDTH_SENSOR", false) => {
                let w = self.fwidth();
                let mut response = "Filament width sensor Turned On";
                if w.is_active {
                    response = "Filament width sensor is already On";
                } else {
                    w.is_active = true;
                    // Start extrude factor update timer
                    let t = w.timer.clone().unwrap();
                    self.reactor.update_timer(&t, NOW);
                }
                self.respond_info(response, true);
            }
            ("ENABLE_FILAMENT_WIDTH_SENSOR", true) => {
                let c01 = Check { minval: Some(Num::I(0)), maxval: Some(Num::I(1)), ..Check::NONE };
                let flow_comp = gcmd.get_int("FLOW_COMPENSATION", Some(None), c01)?;
                let w = self.fwidth();
                if let Some(fc) = flow_comp {
                    if w.enable_flow_compensation && fc == 0 {
                        w.flow_comp_disable_pending = true;
                        w.enable_flow_compensation = false;
                    } else if !w.enable_flow_compensation && fc != 0 {
                        w.flow_comp_disable_pending = false;
                        w.enable_flow_compensation = true;
                    }
                }
                let was_active = w.is_active;
                w.is_active = true;
                let i = w.sensor.unwrap();
                let response = format!("Filament width sensor: ON\nFlow compensation: {}", if w.enable_flow_compensation { "ON" } else { "OFF" });
                let t = w.timer.clone().unwrap();
                if !was_active {
                    w.sensor_disable_pending = false;
                }
                self.pkg_hw.sensors[i].runout_helper.sensor_enabled = 1;
                if !was_active {
                    self.reactor.update_timer(&t, NOW);
                }
                self.respond_info(&response, true);
            }
            // cmd_M406
            ("DISABLE_FILAMENT_WIDTH_SENSOR", false) => {
                let w = self.fwidth();
                let mut response = "Filament width sensor Turned Off";
                if !w.is_active {
                    response = "Filament width sensor is already Off";
                } else {
                    w.is_active = false;
                    // Stop extrude factor update timer
                    let t = w.timer.clone().unwrap();
                    self.reactor.update_timer(&t, NEVER);
                    // Clear filament array
                    self.fwidth().filament_array.clear();
                    // Set extrude multiplier to 100%
                    self.run_script_from_command("M221 S100")?;
                }
                self.respond_info(response, true);
            }
            ("DISABLE_FILAMENT_WIDTH_SENSOR", true) => {
                let w = self.fwidth();
                if w.is_active {
                    w.sensor_disable_pending = true;
                } else {
                    w.filament_array.clear();
                    let i = w.sensor.unwrap();
                    self.pkg_hw.sensors[i].runout_helper.sensor_enabled = 0;
                    self.runout_note_filament_present(RunoutRef::Hw(i), NOW, true);
                    self.run_script_from_command("M221 S100")?;
                }
                self.respond_info("Filament width sensor: OFF", true);
            }
            // cmd_Get_Raw_Values
            ("QUERY_RAW_FILAMENT_WIDTH", _) => {
                let w = self.fwidth();
                let (a, b) = (w.last_reading as i64, w.last_reading2 as i64);
                let response = format!("ADC1={a} ADC2={b} RAW={}", a + b);
                self.respond_info(&response, true);
            }
            ("ENABLE_FILAMENT_WIDTH_LOG", _) => {
                self.fwidth().is_log = true;
                self.respond_info("Filament width logging: ON", true);
            }
            ("DISABLE_FILAMENT_WIDTH_LOG", _) => {
                self.fwidth().is_log = false;
                self.respond_info("Filament width logging: OFF", true);
            }
            _ => unreachable!(),
        }
        Ok(())
    }

    /// HallFilamentWidthSensor.get_status (the runout helper's, updated)
    #[optimize(size)]
    pub fn hall_status(&self) -> Option<PyVal> {
        let w = self.pkg_hw.width.as_ref()?;
        let i = w.sensor?;
        let PyVal::Dict(mut items) = self.pkg_hw.sensors[i].runout_helper.get_status() else { return None };
        let raw = w.last_reading as i64 + w.last_reading2 as i64;
        for (k, v) in [
            ("Diameter", PyVal::Float(w.diameter)),
            ("Raw", PyVal::Int(raw as i128)),
            ("is_active", PyVal::Bool(w.is_active)),
            ("flow_compensation_enabled", PyVal::Bool(w.enable_flow_compensation)),
        ] {
            items.push((PyVal::str(k), v));
        }
        Some(PyVal::Dict(items))
    }
}
