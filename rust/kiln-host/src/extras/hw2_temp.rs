//! Batch hw2: z_thermal_adjust.py (ZThermalAdjuster: a smoothed sensor,
//! the Z move transform, SET_Z_THERMAL_ADJUST) and temperature_probe.py
//! (TemperatureProbe: the smoothed sensor, its status and commands; with
//! a [probe_eddy_current NAME] of its name, EddyDriftCompensation and the
//! drift calibration). Both are package H sensors (SensorGeneric with
//! `hw2` set), so TEMPERATURE_WAIT, M105 and the stats find them.
//!
//! The config reads are kiln-config's (modules/hw2.rs).

use std::cell::RefCell;
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::hw2 as shw2;
use kiln_config::printer::{Object, Printer};
use kiln_config::{PyVal as CPyVal, Result};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::gcode_move::MoveTransform;
use kiln_motion::py;
use kiln_motion::toolhead::{ThHost, ToolHead};
use kiln_motion::CommandError;
use kiln_serial::log;

use super::bulk_sensor::Batch;

use crate::gcode::CResult;
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

const KELVIN_TO_CELSIUS: f64 = -273.15;

/// The smoothed temperature of a z_thermal_adjust or temperature_probe
pub struct Smooth {
    /// stats' name (z_thermal_adjust: "z_thermal_adjust"; the probe:
    /// its section name)
    pub stats_name: String,
    pub inv_smooth_time: f64,
    pub smoothed: f64,
    pub measured_min: f64,
    pub measured_max: f64,
    pub last_time: f64,
    /// z_thermal_adjust's state (None: a temperature_probe)
    pub z: Option<ZState>,
    /// a temperature_probe's state (None: z_thermal_adjust)
    pub tp: Option<TpState>,
}

/// TemperatureProbe's calibration state and its drift helper
pub struct TpState {
    pub c: Rc<shw2::TemperatureProbe>,
    /// the async callback's name: "_check_kick_next [SECTION]" (made
    /// once per probe)
    pub kick_name: &'static str,
    /// cal_helper (EddyDriftCompensation)
    pub drift: Option<Drift>,
    pub gcode_params: String,
    pub next_auto_temp: f64,
    pub target_temp: f64,
    pub expected_count: i64,
    pub sample_count: i64,
    pub in_calibration: bool,
    pub step: f64,
    pub last_zero_pos: Option<f64>,
    /// total_expansion (None: the int 0 of __init__ and a reset)
    pub total_expansion: Option<f64>,
    pub start_pos: Vec<f64>,
}

impl TpState {
    fn new(c: Rc<shw2::TemperatureProbe>) -> TpState {
        let drift = c.drift.clone().map(|c| Drift { c, enabled_int: None, calibration_samples: None });
        let kick_name: &'static str = Box::leak(format!("_check_kick_next [{}]", c.name).into_boxed_str());
        TpState {
            c,
            kick_name,
            drift,
            gcode_params: String::new(),
            next_auto_temp: 99999999.,
            target_temp: 0.,
            expected_count: 0,
            sample_count: 0,
            in_calibration: false,
            step: 2.,
            last_zero_pos: None,
            total_expansion: None,
            start_pos: Vec::new(),
        }
    }
}

/// temperature_probe.DRIFT_SAMPLE_COUNT
pub const DRIFT_SAMPLE_COUNT: usize = 9;

/// EddyDriftCompensation's runtime state
pub struct Drift {
    pub c: shw2::EddyDrift,
    /// set_enabled's int (ENABLE=): is_enabled() returns it
    pub enabled_int: Option<i128>,
    pub calibration_samples: Option<Vec<Vec<(f64, f64)>>>,
}

/// EddyDriftCompensation's frequency maths at one moment (the probe's
/// smoothed temperature read once)
pub struct DriftView {
    enabled: bool,
    min_freq: f64,
    cal_temp: f64,
    /// the drift calibration's curves (the config's, shared)
    dc: Option<std::rc::Rc<[shw2::Poly2d]>>,
    pub cur_temp: f64,
}

impl DriftView {
    pub fn from_parts(enabled: bool, min_freq: f64, cal_temp: f64, dc: Option<std::rc::Rc<[shw2::Poly2d]>>, cur_temp: f64) -> DriftView {
        DriftView { enabled, min_freq, cal_temp, dc, cur_temp }
    }

    // EddyDriftCompensation.adjust_freq
    pub fn adjust_freq(&self, freq: f64, origin_temp: f64) -> f64 {
        if !self.enabled || freq < self.min_freq {
            return freq;
        }
        calc_freq(self.dc.as_deref().unwrap_or(&[]), freq, origin_temp, self.cal_temp)
    }

    // EddyDriftCompensation.unadjust_freq (dest_temp None: the current)
    pub fn unadjust_freq(&self, freq: f64) -> f64 {
        if !self.enabled || freq < self.min_freq {
            return freq;
        }
        calc_freq(self.dc.as_deref().unwrap_or(&[]), freq, self.cal_temp, self.cur_temp)
    }
}

// EddyDriftCompensation._calc_freq
fn calc_freq(dc: &[shw2::Poly2d], freq: f64, origin_temp: f64, dest_temp: f64) -> f64 {
    // high_freq = low_freq = None
    let mut low_freq: Option<f64> = None;
    for (pos, poly) in dc.iter().enumerate() {
        let high_freq = low_freq;
        let lf = poly.call(origin_temp);
        low_freq = Some(lf);
        if freq >= lf {
            let Some(hf) = high_freq else {
                // Frequency above max calibration value
                let err = poly.call(dest_temp) - lf;
                return freq + err;
            };
            let t = py::min2(1., py::max2(0., (freq - lf) / (hf - lf)));
            let low_tgt_freq = poly.call(dest_temp);
            // dc[pos-1] (pos is at least 1 here)
            let high_tgt_freq = dc[pos - 1].call(dest_temp);
            return (1. - t) * low_tgt_freq + t * high_tgt_freq;
        }
    }
    // Frequency below minimum, no correction
    freq
}

/// collect_sample's _on_bulk_data_recd state
pub struct DriftCollect {
    move_times: std::collections::VecDeque<(usize, f64, f64)>,
    pub temps: Vec<f64>,
    pub probe_samples: Vec<Vec<[f64; 3]>>,
}

impl DriftCollect {
    pub fn empty(n: usize) -> DriftCollect {
        DriftCollect { move_times: Default::default(), temps: vec![0.; n], probe_samples: vec![Vec::new(); n] }
    }

    pub fn push_move(&mut self, idx: usize, start: f64, end: f64) {
        self.move_times.push_back((idx, start, end));
    }

    /// move_times[-1][2] while samples are awaited
    pub fn last_end(&self) -> Option<f64> {
        self.move_times.back().map(|m| m.2)
    }

    // collect_sample._on_bulk_data_recd (cur_temp: get_temperature())
    pub fn handle_batch(&mut self, msg: &Batch, cur_temp: f64) -> bool {
        let Some(&(mut idx, mut start_time, mut end_time)) = self.move_times.front() else {
            return true;
        };
        for sample in &msg.data {
            let ptime = sample[0];
            while ptime > end_time {
                self.move_times.pop_front();
                let Some(&m) = self.move_times.front() else {
                    return idx < DRIFT_SAMPLE_COUNT - 1;
                };
                (idx, start_time, end_time) = m;
            }
            if ptime < start_time {
                continue;
            }
            self.temps[idx] = cur_temp;
            self.probe_samples[idx].push([sample[0], sample[1], sample[2]]);
        }
        true
    }
}

/// ZThermalAdjuster's state besides the sensor
pub struct ZState {
    pub temp_coeff: f64,
    pub off_above_z: f64,
    pub max_z_adjust_mm: f64,
    pub z_step_dist: f64,
    pub ref_temperature: f64,
    pub ref_temp_override: bool,
    pub z_adjust_mm: f64,
    pub last_z_adjust_mm: f64,
    pub adjust_enable: bool,
    pub last_position: Vec<f64>,
    pub next: Option<Rc<dyn MoveTransform>>,
}

impl Smooth {
    // ZThermalAdjuster.temperature_callback /
    // TemperatureProbe._temp_callback (the same maths)
    // true: a temperature_probe's register_async_callback(
    // self._check_kick_next) (the caller registers it)
    pub fn temperature_callback(&mut self, read_time: f64, temp: f64) -> Option<&'static str> {
        let time_diff = read_time - self.last_time;
        self.last_time = read_time;
        let temp_diff = temp - self.smoothed;
        let adj_time = py::min2(time_diff * self.inv_smooth_time, 1.);
        self.smoothed += temp_diff * adj_time;
        self.measured_min = py::min2(self.measured_min, self.smoothed);
        self.measured_max = py::max2(self.measured_max, self.smoothed);
        self.kick_name()
    }

    /// The async callback's name when _temp_callback registers
    /// _check_kick_next
    pub fn kick_name(&self) -> Option<&'static str> {
        let t = self.tp.as_ref()?;
        (t.in_calibration && self.smoothed >= t.next_auto_temp).then_some(t.kick_name)
    }

    // get_temp (z_thermal_adjust's target is 0)
    pub fn get_temp(&self) -> (f64, f64) {
        (self.smoothed, self.tp.as_ref().map_or(0., |t| t.target_temp))
    }

    // stats
    pub fn stats(&self) -> (bool, String) {
        (false, format!("{}: temp={}", self.stats_name, py::fmt_f(self.smoothed, 1)))
    }

    // get_status
    pub fn get_status(&self) -> PyVal {
        let common = [
            ("temperature", PyVal::Float(self.smoothed)),
            ("measured_min_temp", PyVal::Float(py::round_ndigits(self.measured_min, 2))),
            ("measured_max_temp", PyVal::Float(py::round_ndigits(self.measured_max, 2))),
        ];
        let mut v: Vec<(&str, PyVal)> = common.into_iter().collect();
        match &self.z {
            Some(z) => {
                v.push(("current_z_adjust", PyVal::Float(z.z_adjust_mm)));
                v.push(("z_adjust_ref_temperature", PyVal::Float(z.ref_temperature)));
                v.push(("enabled", PyVal::Bool(z.adjust_enable)));
            }
            None => {
                let t = self.tp.as_ref().expect("a temperature_probe");
                v.push(("in_calibration", PyVal::Bool(t.in_calibration)));
                v.push(("estimated_expansion", t.total_expansion.map_or(PyVal::Int(0), PyVal::Float)));
                // cal_helper.is_enabled(): a bool, or set_enabled's int
                let dcomp = match &t.drift {
                    None => PyVal::Bool(false),
                    Some(d) => d.enabled_int.map_or(PyVal::Bool(d.c.enabled), PyVal::Int),
                };
                v.push(("compensation_enabled", dcomp));
            }
        }
        PyVal::dict(v)
    }
}

impl ZState {
    // ZThermalAdjuster.calc_adjust
    fn calc_adjust(&mut self, smoothed: f64, pos: &[f64]) -> Vec<f64> {
        if pos[2] < self.off_above_z {
            let delta_t = smoothed - self.ref_temperature;
            // Calculate Z adjustment
            let adjust = -1. * self.temp_coeff * delta_t;
            // compute sign (+1 or -1) for maximum offset setting
            let sign = if adjust <= 0. { -1. } else { 1. };
            // Don't apply adjustments smaller than step distance
            if (adjust - self.z_adjust_mm).abs() > self.z_step_dist {
                // min([self.max_z_adjust_mm*sign, adjust], key=abs)
                let first = self.max_z_adjust_mm * sign;
                self.z_adjust_mm = if adjust.abs() < first.abs() { adjust } else { first };
            }
        }
        // Apply Z adjustment
        let new_z = pos[2] + self.z_adjust_mm;
        self.last_z_adjust_mm = self.z_adjust_mm;
        let mut v = vec![pos[0], pos[1], new_z];
        v.extend_from_slice(&pos[3..]);
        v
    }

    // ZThermalAdjuster.calc_unadjust
    fn calc_unadjust(&self, pos: &[f64]) -> Vec<f64> {
        let unadjusted_z = pos[2] - self.z_adjust_mm;
        let mut v = vec![pos[0], pos[1], unadjusted_z];
        v.extend_from_slice(&pos[3..]);
        v
    }
}

/// ZThermalAdjuster as gcode_move's transform
struct ZTransform(Rc<RefCell<Smooth>>);

impl MoveTransform for ZTransform {
    // ZThermalAdjuster.move
    fn move_to(&self, h: &mut dyn ThHost, newpos: &[f64], speed: f64) -> std::result::Result<(), CommandError> {
        let (adjusted, next) = {
            let mut s = self.0.borrow_mut();
            let smoothed = s.smoothed;
            let z = s.z.as_mut().expect("z_thermal_adjust");
            // don't apply to extrude only moves or when disabled
            let adjusted = if newpos[0..2] == z.last_position[0..2] || !z.adjust_enable {
                vec![newpos[0], newpos[1], newpos[2] + z.last_z_adjust_mm, newpos[3]]
            } else {
                z.calc_adjust(smoothed, newpos)
            };
            (adjusted, z.next.clone())
        };
        match next {
            Some(t) => t.move_to(h, &adjusted, speed)?,
            None => kiln_motion::toolhead::move_to(h, &adjusted, speed)?,
        }
        self.0.borrow_mut().z.as_mut().unwrap().last_position = newpos.to_vec();
        Ok(())
    }

    // ZThermalAdjuster.get_position
    fn get_position(&self, th: &ToolHead) -> Vec<f64> {
        let next = self.0.borrow().z.as_ref().unwrap().next.clone();
        let pos = match next {
            Some(t) => t.get_position(th),
            None => th.get_position(),
        };
        let mut s = self.0.borrow_mut();
        let smoothed = s.smoothed;
        let z = s.z.as_mut().unwrap();
        let position = z.calc_unadjust(&pos);
        z.last_position = z.calc_adjust(smoothed, &position);
        position
    }
}

/// The sensor's place in package H and its TEMPERATURE_WAIT handler
#[optimize(size)]
fn attach(p: &mut Printer, config: &ConfigWrapper, sensor: &kiln_config::modules::heaters::Sensor, min_temp: f64, max_temp: f64, smooth: Rc<RefCell<Smooth>>) -> Result<bool> {
    let name = config.get_name().to_string();
    let Some(i) = super::temperature_sensor::attach(p, config, sensor, &name, min_temp, max_temp, None)? else {
        return Ok(false);
    };
    load::build(p).borrow_mut().x.pkg_h.sensors[i].hw2 = Some(smooth);
    // pheaters.register_sensor(config, self)
    p.gcode.set_mux_handler("TEMPERATURE_WAIT", &CPyVal::Str(name), Cmd::Ported("TEMPERATURE_WAIT"))?;
    Ok(true)
}

// z_thermal_adjust.load_config (ZThermalAdjuster.__init__)
#[optimize(size)]
pub fn z_thermal_adjust_load(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let c = shw2::z_thermal_adjust_config(p, config)?;
    let smooth = Rc::new(RefCell::new(Smooth {
        stats_name: "z_thermal_adjust".into(),
        inv_smooth_time: 1. / c.smooth_time,
        smoothed: 0.,
        measured_min: 0.,
        measured_max: 0.,
        last_time: 0.,
        z: Some(ZState {
            temp_coeff: c.temp_coeff,
            off_above_z: c.off_above_z,
            max_z_adjust_mm: c.max_z_adjust_mm,
            z_step_dist: 0.,
            ref_temperature: 0.,
            ref_temp_override: false,
            z_adjust_mm: 0.,
            last_z_adjust_mm: 0.,
            adjust_enable: true,
            last_position: vec![0., 0., 0., 0.],
            next: None,
        }),
        tp: None,
    }));
    if !attach(p, config, &c.sensor, c.min_temp, c.max_temp, smooth.clone())? {
        return Ok(c);
    }
    load::ported(p, &["SET_Z_THERMAL_ADJUST"])?;
    load::build(p).borrow_mut().x.pkg_hw2.zta = Some(smooth.clone());
    // handle_connect
    let s1 = smooth.clone();
    load::on_with(p, "klippy:connect", move |h, _| h.zta_connect(&s1));
    // handle_homing_home_axes
    load::on_with(p, "homing:home_axes", move |_h, args| {
        if let Some(kiln_config::printer::EventArg::Val(CPyVal::List(axes))) = args.first()
            && axes.iter().any(|a| matches!(a, CPyVal::Int(2)))
        {
            let mut s = smooth.borrow_mut();
            let smoothed = s.smoothed;
            let z = s.z.as_mut().unwrap();
            z.ref_temperature = smoothed;
            z.ref_temp_override = false;
            z.z_adjust_mm = 0.;
        }
        Ok(())
    });
    Ok(c)
}

// temperature_probe.load_config_prefix (TemperatureProbe.__init__)
#[optimize(size)]
pub fn temperature_probe_load(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let c = shw2::temperature_probe_config(p, config)?;
    let smooth = Rc::new(RefCell::new(Smooth {
        stats_name: c.name.clone(),
        inv_smooth_time: 1. / c.smooth_time,
        smoothed: 0.,
        measured_min: 99999999.,
        measured_max: 0.,
        last_time: 0.,
        z: None,
        tp: Some(TpState::new(c.clone())),
    }));
    if !attach(p, config, &c.sensor, c.min_temp, c.max_temp, smooth.clone())? {
        return Ok(c);
    }
    for cmd in ["TEMPERATURE_PROBE_CALIBRATE", "TEMPERATURE_PROBE_ENABLE"] {
        p.gcode.set_mux_handler(cmd, &CPyVal::Str(c.pname.clone()), Cmd::Ported(cmd))?;
    }
    {
        let b = load::build(p);
        let mut b = b.borrow_mut();
        b.x.pkg_hw2.probes.push((c.pname.clone(), c.name.clone()));
        b.x.pkg_hw2.tps.push(smooth);
        if c.drift.is_some() {
            // pprobe.register_drift_compensation(self.cal_helper)
            b.x.pkg_hw2.drift = Some(b.x.pkg_hw2.tps.len() - 1);
        }
    }
    match &c.drift {
        Some(d) => {
            for l in &d.log {
                log::info(l);
            }
            log::info(&format!("{}: registered drift compensation with probe [probe_eddy_current {}]", c.name, c.pname));
        }
        None => log::info(&format!("{}: No probe named {} configured, thermal drift compensation disabled.", c.name, c.pname)),
    }
    Ok(c)
}

impl Host {
    // ZThermalAdjuster.handle_connect
    fn zta_connect(&mut self, smooth: &Rc<RefCell<Smooth>>) -> kiln_config::Result<()> {
        // Register move transformation
        let prev = self.mh.gm.set_move_transform(Some(Rc::new(ZTransform(smooth.clone()))));
        smooth.borrow_mut().z.as_mut().unwrap().next = prev;
        // Pull Z step distance for minimum adjustment increment
        let w = self.w.borrow();
        let kin: Vec<usize> = self.rails.iter().flat_map(|r| r.steppers.iter().copied()).collect();
        let Some(&zs) = kin.iter().find(|&&s| w.steppers[s].name == "stepper_z") else {
            return Err(kiln_config::Error::config("z_thermal_adjust requires a stepper_z definition"));
        };
        smooth.borrow_mut().z.as_mut().unwrap().z_step_dist = w.steppers[zs].step_dist;
        Ok(())
    }

    // ZThermalAdjuster.cmd_SET_Z_THERMAL_ADJUST
    #[optimize(size)]
    pub fn cmd_set_z_thermal_adjust(&mut self, gcmd: &GCodeCommand) -> CResult {
        let enable = gcmd.get_int("ENABLE", Some(None), Check { minval: Some(Num::I(0)), maxval: Some(Num::I(1)), ..Check::NONE })?;
        let coeff = gcmd.get_float("TEMP_COEFF", Some(None), Check { minval: Some(Num::F(-1.)), maxval: Some(Num::F(1.)), ..Check::NONE })?;
        let ref_temp = gcmd.get_float("REF_TEMP", Some(None), Check { minval: Some(Num::F(KELVIN_TO_CELSIUS)), ..Check::NONE })?;
        let smooth = self.pkg_hw2.zta.clone().expect("z_thermal_adjust");
        let mut reset = false;
        {
            let mut s = smooth.borrow_mut();
            let z = s.z.as_mut().unwrap();
            if let Some(r) = ref_temp {
                z.ref_temperature = r;
                z.ref_temp_override = true;
            }
            if let Some(c) = coeff {
                z.temp_coeff = c;
            }
            if let Some(e) = enable
                && (e != 0) != z.adjust_enable
            {
                z.adjust_enable = e != 0;
                reset = true;
            }
        }
        if reset {
            self.mh.gm.reset_last_position(&self.mh.th);
        }
        let s = smooth.borrow();
        let z = s.z.as_ref().unwrap();
        let state = if z.adjust_enable { "1 (enabled)" } else { "0 (disabled)" };
        let over = if z.ref_temp_override { " (manual)" } else { "" };
        let msg = format!(
            "enable: {state}\ntemp_coeff: {} mm/degC\nref_temp: {} degC{over}\n-------------------\nCurrent Z temp: {} degC\nApplied Z adjustment: {} mm",
            py::fmt_f(z.temp_coeff, 6),
            py::fmt_f(z.ref_temperature, 2),
            py::fmt_f(s.smoothed, 2),
            py::fmt_f(z.z_adjust_mm, 4)
        );
        drop(s);
        self.respond_info(&msg, true);
        Ok(())
    }
}
