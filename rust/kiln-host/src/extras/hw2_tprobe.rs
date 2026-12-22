//! Batch hw2 with batch hw: temperature_probe.py's commands and its
//! EddyDriftCompensation next to probe_eddy_current (eddy.rs): the drift
//! calibration (TEMPERATURE_PROBE_CALIBRATE, _NEXT, _COMPLETE, ABORT and
//! the automatic next sample), TEMPERATURE_PROBE_ENABLE, the frequency
//! adjustment the eddy probe's calibration applies and the Z calibration
//! temperature. The state is the probe's Smooth (hw2_temp.rs).

use std::cell::RefCell;
use std::rc::Rc;

use kiln_config::modules::hw2 as shw2;
use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::{py, toolhead, CommandError};
use kiln_serial::log;

use super::bulk_sensor::{Batch, Client};
use super::hw2_temp::{DriftCollect, DriftView, Smooth};
use super::manual_probe::Finalize;
use super::probe::ProbeResult;
use crate::gcode::{cerr, internal, is_internal, CResult};
use crate::printer::Host;

/// _finalize_drift_cal's and the helper's temporary commands
const NEXT_HELP: &str = "Sample next probe drift temperature";
const ABORT_HELP: &str = "Abort Probe Drift Calibration";

type R<T> = Result<T, CommandError>;

impl Host {
    /// The probe's Smooth of the mux command's PROBE
    #[optimize(size)]
    fn tp_of(&mut self) -> R<usize> {
        super::pkg_o::mux_index(self, &self.pkg_hw2.probes, |(p, _)| p.as_str())
    }

    #[optimize(size)]
    fn tp(&self, i: usize) -> Rc<RefCell<Smooth>> {
        self.pkg_hw2.tps[i].clone()
    }

    #[optimize(size)]
    fn tp_name(&self, i: usize) -> String {
        self.tp(i).borrow().tp.as_ref().expect("a temperature_probe").c.name.clone()
    }

    // ---- EddyDriftCompensation (probe_eddy_current's drift_comp) ----

    /// The registered drift helper's maths with get_temperature() now;
    /// None: DummyDriftCompensation
    #[optimize(size)]
    pub fn drift_view(&self) -> Option<DriftView> {
        let s = self.tp(self.pkg_hw2.drift?);
        let s = s.borrow();
        let d = s.tp.as_ref()?.drift.as_ref()?;
        Some(DriftView::new(d, s.smoothed))
    }

    // drift_comp.get_temperature() (DummyDriftCompensation: 0.)
    #[optimize(size)]
    pub fn drift_get_temperature(&self) -> f64 {
        self.drift_view().map_or(0., |v| v.cur_temp)
    }

    // EddyDriftCompensation.note_z_calibration_start
    #[optimize(size)]
    pub fn drift_note_z_calibration_start(&mut self) {
        let Some(k) = self.pkg_hw2.drift else { return };
        let s = self.tp(k);
        let mut s = s.borrow_mut();
        let t = s.smoothed;
        if let Some(d) = s.tp.as_mut().and_then(|t| t.drift.as_mut()) {
            d.c.cal_temp = t;
        }
    }

    // EddyDriftCompensation.note_z_calibration_finish
    #[optimize(size)]
    pub fn drift_note_z_calibration_finish(&mut self) {
        let Some(k) = self.pkg_hw2.drift else { return };
        let s = self.tp(k);
        let (name, cal_temp) = {
            let mut s = s.borrow_mut();
            let t = s.smoothed;
            let Some(d) = s.tp.as_mut().and_then(|t| t.drift.as_mut()) else { return };
            d.c.cal_temp = (d.c.cal_temp + t) / 2.0;
            (d.c.name.clone(), d.c.cal_temp)
        };
        self.configfile_set(&name, "calibration_temp", &format!("{} ", py::fmt_f(cal_temp, 6)));
        self.respond_info(
            &format!(
                "{name}: Z Calibration Temperature set to {}. The SAVE_CONFIG command will update the printer config file and restart the printer.",
                py::fmt_f(cal_temp, 2)
            ),
            true,
        );
    }

    // collect_sample's _on_bulk_data_recd
    #[optimize(size)]
    pub fn drift_handle_batch(&mut self, c: &Rc<RefCell<DriftCollect>>, msg: &Rc<Batch>) -> bool {
        let cur_temp = self.drift_get_temperature();
        c.borrow_mut().handle_batch(msg, cur_temp)
    }

    // ---- TemperatureProbe ----

    // TemperatureProbe._get_speeds: (lift_speed, probe_speed, move_speed)
    #[optimize(size)]
    fn tp_speeds(&mut self, i: usize) -> R<(f64, f64, f64)> {
        let dummy = crate::printer::Host::create_gcode_command("", "", Vec::new());
        let pparams = self.probe_params(&dummy)?;
        let (probe_speed, lift_speed) = (pparams.probe_speed, pparams.lift_speed);
        let speed = self.tp(i).borrow().tp.as_ref().unwrap().c.speed;
        let move_speed = speed.unwrap_or_else(|| py::max2(probe_speed, lift_speed));
        Ok((lift_speed, probe_speed, move_speed))
    }

    #[optimize(size)]
    fn tp_move(&mut self, coord: &[f64], speed: f64) -> CResult {
        let c: Vec<Option<f64>> = coord.iter().map(|&v| Some(v)).collect();
        self.toolhead_manual_move(&c, speed)
    }

    // TemperatureProbe._set_extruder_temp
    #[optimize(size)]
    fn tp_set_extruder_temp(&mut self, i: usize, temp: f64, wait: bool) -> CResult {
        if self.tp(i).borrow().tp.as_ref().unwrap().c.cal_extruder_temp.is_none() {
            // Extruder temperature not configured
            return Ok(());
        }
        let extr_name = self.mh.th.get_extruder().get_name().to_string();
        self.run_script_from_command(&format!("SET_HEATER_TEMPERATURE HEATER={extr_name} TARGET={}", py::fmt_f(temp, 6)))?;
        if wait {
            self.run_script_from_command(&format!("TEMPERATURE_WAIT SENSOR={extr_name} MINIMUM={}", py::fmt_f(temp, 6)))?;
        }
        Ok(())
    }

    // TemperatureProbe._set_bed_temp
    #[optimize(size)]
    fn tp_set_bed_temp(&mut self, i: usize, temp: f64) -> CResult {
        if self.tp(i).borrow().tp.as_ref().unwrap().c.cal_bed_temp.is_none() {
            // Bed temperature not configured
            return Ok(());
        }
        self.run_script_from_command(&format!("SET_HEATER_TEMPERATURE HEATER=heater_bed TARGET={}", py::fmt_f(temp, 6)))
    }

    // TemperatureProbe._check_homed
    #[optimize(size)]
    fn tp_check_homed(&mut self) -> CResult {
        let h_axes = self.mh.th.kin.homed_axes();
        for axis in ['x', 'y', 'z'] {
            if !h_axes.contains(axis) {
                return Err(cerr("Printer must be homed before calibration"));
            }
        }
        Ok(())
    }

    // TemperatureProbe._move_to_start
    #[optimize(size)]
    fn tp_move_to_start(&mut self, i: usize) -> CResult {
        let mut cur_pos = self.mh.th.get_position();
        let move_speed = self.tp_speeds(i)?.2;
        let c = self.tp(i).borrow().tp.as_ref().unwrap().c.clone();
        if let Some(cal_pos) = &c.cal_pos {
            if c.cal_extruder_temp.is_some() {
                // Move to extruder heating z position
                cur_pos[2] = c.cal_extruder_z;
                self.tp_move(&cur_pos, move_speed)?;
            }
            self.tp_move(&cal_pos[..2], move_speed)?;
            self.tp_set_extruder_temp(i, c.cal_extruder_temp.unwrap_or(0.), true)?;
            self.tp_move(cal_pos, move_speed)?;
        } else if let Some(t) = c.cal_extruder_temp {
            cur_pos[2] = c.cal_extruder_z;
            self.tp_move(&cur_pos, move_speed)?;
            self.tp_set_extruder_temp(i, t, true)?;
        }
        Ok(())
    }

    /// gcode.register_command(cmd, handler, desc) of the calibration
    #[optimize(size)]
    fn tp_register(&mut self, cmd: &'static str, desc: &str) -> CResult {
        self.mp_register(cmd, Some(desc))
    }

    // TemperatureProbe.cmd_TEMPERATURE_PROBE_CALIBRATE
    #[optimize(size)]
    pub fn cmd_temperature_probe_calibrate(&mut self, gcmd: &GCodeCommand) -> CResult {
        let i = self.tp_of()?;
        let method = kiln_config::py::lower(&gcmd.get("MANUAL_METHOD", Some("manual"))?.unwrap());
        let s = self.tp(i);
        if s.borrow().tp.as_ref().unwrap().drift.is_none() {
            return Err(cerr(format!("No calibration helper registered for [{}]", self.tp_name(i))));
        }
        self.tp_check_homed()?;
        // _get_probe(); its status name is "probe_eddy_current NAME", the
        // helper's probe (registered only for that name)
        self.verify_no_manual_probe()?;
        if s.borrow().tp.as_ref().unwrap().in_calibration {
            return Err(cerr("Already in probe drift calibration. Use TEMPERATURE_PROBE_COMPLETE or ABORT to exit."));
        }
        let cur_temp = s.borrow().smoothed;
        let target_temp = gcmd.get_float("TARGET", None, Check::above(cur_temp))?.unwrap();
        let step = gcmd.get_float("STEP", Some(Some(2.)), Check::minval(1.0))?.unwrap();
        let expected_count = ((target_temp - cur_temp) / step + 0.5) as i64;
        if expected_count < 3 {
            return Err(cerr(format!(
                "Invalid STEP and/or TARGET parameters resulted in too few expected samples: {expected_count}"
            )));
        }
        if self.tp_register("TEMPERATURE_PROBE_NEXT", NEXT_HELP).is_err() || self.tp_register("TEMPERATURE_PROBE_COMPLETE", NEXT_HELP).is_err() {
            return Err(cerr("Auxiliary Probe Drift Commands already registered. Use TEMPERATURE_PROBE_COMPLETE or ABORT to exit."));
        }
        self.pkg_hw2.aux = Some(i);
        {
            let mut sb = s.borrow_mut();
            let t = sb.tp.as_mut().unwrap();
            // Forward gcmd params
            if method == "tap" {
                t.gcode_params = gcmd.get_raw_command_parameters();
            }
            t.in_calibration = true;
            // cal_helper.start_calibration()
            let d = t.drift.as_mut().unwrap();
            d.c.enabled = false;
            d.enabled_int = None;
            d.calibration_samples = Some(vec![Vec::new(); DRIFT_SAMPLE_COUNT]);
            t.target_temp = target_temp;
            t.step = step;
            t.sample_count = 0;
            t.expected_count = expected_count;
        }
        // If configured move to heating position and turn on extruder
        if let Err(e) = self.tp_move_to_start(i) {
            if !is_internal(&e) {
                self.tp_finalize(i, false, Some("Error during initial move".into()))?;
            }
            return Err(e);
        }
        // Capture start position and begin initial probe
        let pos = self.mh.th.get_position();
        s.borrow_mut().tp.as_mut().unwrap().start_pos = pos[..2].to_vec();
        self.manual_probe_helper(gcmd, Finalize::TempProbe(i))
    }

    // TemperatureProbe.cmd_TEMPERATURE_PROBE_NEXT
    #[optimize(size)]
    fn cmd_temperature_probe_next(&mut self, i: usize, gcmd: &GCodeCommand) -> CResult {
        self.verify_no_manual_probe()?;
        let s = self.tp(i);
        s.borrow_mut().tp.as_mut().unwrap().next_auto_temp = 99999999.;
        // Lift and Move to nozzle back to start position
        let mut curpos = self.mh.th.get_position();
        let start_z = curpos[2];
        let (lift_speed, probe_speed, move_speed) = self.tp_speeds(i)?;
        // Move nozzle to the manual probing position
        curpos[2] += s.borrow().tp.as_ref().unwrap().c.horizontal_move_z;
        self.tp_move(&curpos, lift_speed)?;
        let start_pos = s.borrow().tp.as_ref().unwrap().start_pos.clone();
        // self.start_pos[0], [1] (an IndexError once it is reset)
        let (Some(&x), Some(&y)) = (start_pos.first(), start_pos.get(1)) else {
            return Err(internal("IndexError: list index out of range"));
        };
        curpos[0] = x;
        curpos[1] = y;
        self.tp_move(&curpos, move_speed)?;
        curpos[2] = start_z;
        self.tp_move(&curpos, probe_speed)?;
        self.tp_unregister_abort();
        self.manual_probe_helper(gcmd, Finalize::TempProbe(i))
    }

    // TemperatureProbe.cmd_TEMPERATURE_PROBE_COMPLETE
    #[optimize(size)]
    fn cmd_temperature_probe_complete(&mut self, i: usize) -> CResult {
        self.verify_no_manual_probe()?;
        let ok = self.tp(i).borrow().tp.as_ref().unwrap().sample_count >= 3;
        self.tp_finalize(i, ok, None)
    }

    // TemperatureProbe.cmd_TEMPERATURE_PROBE_ENABLE
    #[optimize(size)]
    pub fn cmd_temperature_probe_enable(&mut self, gcmd: &GCodeCommand) -> CResult {
        let i = self.tp_of()?;
        let s = self.tp(i);
        if s.borrow().tp.as_ref().unwrap().drift.is_none() {
            return Ok(());
        }
        // EddyDriftCompensation.set_enabled
        let enabled = gcmd.get_int("ENABLE", None, Check::NONE)?.unwrap();
        let mut sb = s.borrow_mut();
        let d = sb.tp.as_mut().unwrap().drift.as_mut().unwrap();
        if enabled != 0 {
            if d.c.drift_calibration.is_none() {
                return Err(cerr("No drift calibration configured, cannot enable temperature drift compensation"));
            }
            if d.c.cal_temp < 1e-6 {
                return Err(cerr("Z Calibration temperature not configured, cannot enable temperature drift compensation"));
            }
        }
        d.c.enabled = enabled != 0;
        d.enabled_int = Some(enabled);
        Ok(())
    }

    #[optimize(size)]
    fn tp_unregister_abort(&mut self) {
        self.mp_unregister("ABORT");
        self.pkg_hw2.abort = None;
    }

    // TemperatureProbe._manual_probe_finalize
    #[optimize(size)]
    pub fn tp_manual_probe_finalize(&mut self, i: usize, mpresult: Option<ProbeResult>) -> CResult {
        let Some(mp) = mpresult else {
            // Calibration aborted
            return self.tp_finalize(i, false, None);
        };
        let s = self.tp(i);
        {
            let mut sb = s.borrow_mut();
            let t = sb.tp.as_mut().unwrap();
            if let Some(last) = t.last_zero_pos {
                let z_diff = last - mp.bed_z;
                let total = t.total_expansion.unwrap_or(0.) + z_diff;
                t.total_expansion = Some(total);
                log::info(&format!("Estimated Total Thermal Expansion: {}", py::fmt_f(total, 6)));
            }
            t.last_zero_pos = Some(mp.bed_z);
        }
        let last_temp = match self.tp_collect_sample(i, &mp) {
            Ok(t) => t,
            Err(e) => {
                self.tp_finalize(i, false, None)?;
                return Err(e);
            }
        };
        let (done, count) = {
            let mut sb = s.borrow_mut();
            let t = sb.tp.as_mut().unwrap();
            t.sample_count += 1;
            (last_temp >= t.target_temp, t.sample_count)
        };
        if done {
            // Calibration Done
            return self.tp_finalize(i, true, None);
        }
        let r = self.tp_prepare_next_sample(i, last_temp, mp.bed_z).and_then(|_| {
            if count == 1 {
                let bed = s.borrow().tp.as_ref().unwrap().c.cal_bed_temp.unwrap_or(0.);
                self.tp_set_bed_temp(i, bed)?;
            }
            Ok(())
        });
        if let Err(e) = r {
            self.tp_finalize(i, false, None)?;
            return Err(e);
        }
        Ok(())
    }

    // TemperatureProbe._collect_sample
    #[optimize(size)]
    fn tp_collect_sample(&mut self, i: usize, mpresult: &ProbeResult) -> R<f64> {
        let (x_offset, y_offset, _) = self.eddy_offsets(None)?;
        let speeds = self.tp_speeds(i)?;
        let (lift_speed, _, move_speed) = speeds;
        let mut cur_pos = self.mh.th.get_position();
        // Move to probe to sample collection position
        cur_pos[2] += self.tp(i).borrow().tp.as_ref().unwrap().c.horizontal_move_z;
        self.tp_move(&cur_pos, lift_speed)?;
        cur_pos[0] -= x_offset;
        cur_pos[1] -= y_offset;
        self.tp_move(&cur_pos, move_speed)?;
        self.drift_collect_sample(i, mpresult, speeds)
    }

    // EddyDriftCompensation.collect_sample
    #[optimize(size)]
    fn drift_collect_sample(&mut self, i: usize, mpresult: &ProbeResult, speeds: (f64, f64, f64)) -> R<f64> {
        let s = self.tp(i);
        let name = s.borrow().tp.as_ref().unwrap().c.name.clone();
        {
            let mut sb = s.borrow_mut();
            let d = sb.tp.as_mut().unwrap().drift.as_mut().unwrap();
            if d.calibration_samples.is_none() {
                d.calibration_samples = Some(vec![Vec::new(); DRIFT_SAMPLE_COUNT]);
            }
        }
        let collect = Rc::new(RefCell::new(DriftCollect::new()));
        let mut cur_pos = self.mh.th.get_position();
        let (lift_speed, probe_speed, _) = speeds;
        // self.printer.lookup_object(sect_name).add_client(...)
        self.eddy_add_client(Client::Drift(collect.clone()))?;
        for k in 0..DRIFT_SAMPLE_COUNT {
            if k == 0 {
                // Move down to first sample location
                cur_pos[2] = mpresult.bed_z + 0.05;
            } else {
                // Sample each .5mm in z
                cur_pos[2] += 1.;
                self.tp_move(&cur_pos, lift_speed)?;
                cur_pos[2] -= 0.5;
            }
            self.tp_move(&cur_pos, probe_speed)?;
            let start = self.mh.th.get_last_move_time() + 0.05;
            let end = start + 0.1;
            collect.borrow_mut().push_move(k, start, end);
            toolhead::dwell(self, 0.2);
        }
        toolhead::wait_moves(self);
        // Wait for sample collection to finish
        let m = super::live_m::mcu_of(self, 0);
        let mut evttime = self.monotonic();
        loop {
            let Some(last_end) = collect.borrow().last_end() else { break };
            if m.estimated_print_time(evttime) > last_end + 1.0 {
                return Err(cerr(format!("{name}: sensor outage during drift calibration")));
            }
            evttime = self.pause(evttime + 0.1);
        }
        let c = collect.borrow();
        let sample_temp = py::sum(&c.temps) / c.temps.len() as f64;
        let mut rows = Vec::new();
        for (k, data) in c.probe_samples.iter().enumerate() {
            if data.is_empty() {
                return Err(internal("ZeroDivisionError: division by zero"));
            }
            let avg_freq = py::sum(&data.iter().map(|d| d[1]).collect::<Vec<f64>>()) / data.len() as f64;
            let avg_z = py::sum(&data.iter().map(|d| d[2]).collect::<Vec<f64>>()) / data.len() as f64;
            let kin_z = k as f64 * 0.5 + 0.05 + mpresult.bed_z;
            log::info(&format!(
                "Probe Values at Temp {}C, Z {}mm: Avg Freq = {}, Avg Measured Z = {}",
                py::fmt_f(sample_temp, 2),
                py::fmt_f(kin_z, 4),
                py::fmt_f(avg_freq, 6),
                py::fmt_f(avg_z, 6)
            ));
            rows.push((sample_temp, avg_freq));
        }
        let mut sb = s.borrow_mut();
        let samples = sb.tp.as_mut().unwrap().drift.as_mut().unwrap().calibration_samples.as_mut().unwrap();
        for (k, r) in rows.into_iter().enumerate() {
            samples[k].push(r);
        }
        Ok(sample_temp)
    }

    // TemperatureProbe._prepare_next_sample
    #[optimize(size)]
    fn tp_prepare_next_sample(&mut self, i: usize, last_temp: f64, tool_zero_z: f64) -> CResult {
        // Register our own abort command now that the manual probe has
        // finished and unregistered
        self.tp_register("ABORT", ABORT_HELP)?;
        self.pkg_hw2.abort = Some(i);
        let probe_speed = self.tp_speeds(i)?.1;
        // Move tool down to the resting position
        let mut cur_pos = self.mh.th.get_position();
        let s = self.tp(i);
        cur_pos[2] = tool_zero_z + s.borrow().tp.as_ref().unwrap().c.resting_z;
        self.tp_move(&cur_pos, probe_speed)?;
        let msg = {
            let mut sb = s.borrow_mut();
            let t = sb.tp.as_mut().unwrap();
            t.next_auto_temp = last_temp + t.step;
            format!(
                "{}: collected sample {}/{} at temp {}C, next sample scheduled at temp {}C",
                t.c.name,
                t.sample_count,
                t.expected_count,
                py::fmt_f(last_temp, 2),
                py::fmt_f(t.next_auto_temp, 2)
            )
        };
        self.respond_info(&msg, true);
        Ok(())
    }

    // TemperatureProbe._finalize_drift_cal
    #[optimize(size)]
    fn tp_finalize(&mut self, i: usize, success: bool, msg: Option<String>) -> CResult {
        let s = self.tp(i);
        {
            let mut sb = s.borrow_mut();
            let t = sb.tp.as_mut().unwrap();
            t.next_auto_temp = 99999999.;
            t.target_temp = 0.;
            t.expected_count = 0;
            t.sample_count = 0;
            t.step = 2.;
            t.in_calibration = false;
            t.last_zero_pos = None;
            t.total_expansion = None;
            t.start_pos = Vec::new();
            t.gcode_params = String::new();
        }
        // Unregister Temporary Commands
        self.tp_unregister_abort();
        self.mp_unregister("TEMPERATURE_PROBE_NEXT");
        self.mp_unregister("TEMPERATURE_PROBE_COMPLETE");
        self.pkg_hw2.aux = None;
        // Turn off heaters
        self.tp_set_extruder_temp(i, 0., false)?;
        self.tp_set_bed_temp(i, 0.)?;
        let mut success = success;
        let mut msg = msg;
        match self.drift_finish_calibration(i, success) {
            Ok(()) => {}
            Err(e) if !is_internal(&e) => {
                success = false;
                msg = Some(e.0);
            }
            Err(e) => return Err(e),
        }
        if !success {
            let m = msg.unwrap_or_else(|| format!("{}: calibration aborted", self.tp_name(i)));
            self.respond_info(&m, true);
        }
        Ok(())
    }

    // EddyDriftCompensation.finish_calibration
    #[optimize(size)]
    fn drift_finish_calibration(&mut self, i: usize, success: bool) -> CResult {
        let s = self.tp(i);
        let (cal_samples, name, max_valid_temp) = {
            let mut sb = s.borrow_mut();
            let d = sb.tp.as_mut().unwrap().drift.as_mut().unwrap();
            (d.calibration_samples.take(), d.c.name.clone(), d.c.max_valid_temp)
        };
        if !success {
            return Ok(());
        }
        // cal_samples is None: len(None) is a TypeError
        let Some(cal_samples) = cal_samples else {
            return Err(internal("TypeError: 'NoneType' object is not subscriptable"));
        };
        if cal_samples[0].len() < 3 {
            return Err(cerr("calibration error, not enough samples"));
        }
        let min_temp = cal_samples[0][0].0;
        let max_temp = cal_samples[0][cal_samples[0].len() - 1].0;
        let mut polynomials = Vec::new();
        for (k, coords) in cal_samples.iter().enumerate() {
            let height = 0.05 + k as f64 * 0.5;
            let Some(poly) = poly_fit(coords) else {
                return Err(cerr(format!("calibration error, unable to fit polynomial at Z={}", py::fmt_f(height, 2))));
            };
            log::info(&format!("Polynomial at Z={}: {}", py::fmt_f(height, 2), poly.repr()));
            polynomials.push(poly);
        }
        let end_vld_temp = py::max2(max_valid_temp, max_temp);
        shw2::check_drift_calibration(&name, &polynomials, min_temp, end_vld_temp).map_err(|e| match e.kind {
            kiln_config::ErrorKind::Config => cerr(e.msg),
            _ => internal(format!("IndexError: {}", e.msg)),
        })?;
        let coef_cfg = format!("\n{}", polynomials.iter().map(shw2::Poly2d::to_str).collect::<Vec<_>>().join("\n"));
        self.configfile_set(&name, "drift_calibration", &coef_cfg);
        self.configfile_set(&name, "drift_calibration_min_temp", &py::repr(min_temp));
        self.respond_info(
            &format!(
                "{name}: generated {} 2D polynomials\nThe SAVE_CONFIG command will update the printer config file and restart the printer.",
                polynomials.len()
            ),
            true,
        );
        Ok(())
    }

    // TemperatureProbe._check_kick_next (registered by the sensor
    // callback of package H's sensor `si`)
    #[optimize(size)]
    pub fn tp_check_kick_next(&mut self, si: usize) {
        let Some(smooth) = self.pkg_h.sensors.get(si).and_then(|s| s.hw2.clone()) else { return };
        let Some(i) = self.pkg_hw2.tps.iter().position(|t| Rc::ptr_eq(t, &smooth)) else { return };
        let cmd = {
            let mut sb = smooth.borrow_mut();
            let smoothed = sb.smoothed;
            let t = sb.tp.as_mut().unwrap();
            if !(t.in_calibration && smoothed >= t.next_auto_temp) {
                return;
            }
            t.next_auto_temp = 99999999.;
            let mut cmd = "TEMPERATURE_PROBE_NEXT".to_string();
            if !t.gcode_params.is_empty() {
                cmd.push(' ');
                cmd.push_str(&t.gcode_params);
            }
            cmd
        };
        if let Err(e) = self.run_script(&cmd) {
            let name = self.tp_name(i);
            // logging.exception: the traceback ends in the exception line
            let (ty, m) = match e.0.strip_prefix(crate::gcode::INTERNAL) {
                Some(m) => m.split_once(": ").map_or(("Exception", m.to_string()), |(t, r)| (t, r.to_string())),
                None => ("gcode.CommandError", e.0.clone()),
            };
            log::exception(&format!("{name}: error running {cmd}"), ty, &m);
        }
    }
}

use super::hw2_temp::DRIFT_SAMPLE_COUNT;

// Polynomial2d.fit: a + b*x + c*x*x = y by least squares
#[optimize(size)]
fn poly_fit(coords: &[(f64, f64)]) -> Option<shw2::Poly2d> {
    let mut eqs = Vec::new();
    let mut ans = Vec::new();
    for &(x, y) in coords {
        eqs.push(vec![1., x, x * x]);
        ans.push(vec![y]);
    }
    let res = crate::shaper::solve_linear_equations(&eqs, &ans, false)?;
    Some(shw2::Poly2d { a: res[0][0], b: res[1][0], c: res[2][0] })
}

impl DriftView {
    #[optimize(size)]
    fn new(d: &super::hw2_temp::Drift, cur_temp: f64) -> DriftView {
        DriftView::from_parts(
            d.c.enabled,
            d.c.min_freq,
            d.c.cal_temp,
            d.c.drift_calibration.clone(),
            cur_temp,
        )
    }
}

impl DriftCollect {
    #[optimize(size)]
    fn new() -> DriftCollect {
        DriftCollect::empty(DRIFT_SAMPLE_COUNT)
    }
}

/// The calibration's commands (pkg_hw2::command)
#[optimize(size)]
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    Some(match name {
        "TEMPERATURE_PROBE_NEXT" if h.pkg_hw2.aux.is_some() => {
            let i = h.pkg_hw2.aux.unwrap();
            h.cmd_temperature_probe_next(i, gcmd)
        }
        "TEMPERATURE_PROBE_COMPLETE" if h.pkg_hw2.aux.is_some() => {
            let i = h.pkg_hw2.aux.unwrap();
            h.cmd_temperature_probe_complete(i)
        }
        // TemperatureProbe.cmd_TEMPERATURE_PROBE_ABORT
        "ABORT" if h.pkg_hw2.abort.is_some() => {
            let i = h.pkg_hw2.abort.unwrap();
            h.tp_finalize(i, false, None)
        }
        _ => return None,
    })
}
