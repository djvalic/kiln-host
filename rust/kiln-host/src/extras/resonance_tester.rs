//! extras/resonance_tester.py at the pin: TEST_RESONANCES,
//! SHAPER_CALIBRATE and MEASURE_AXES_NOISE (stage 4 E: the accelerometer
//! list, MEASURE_AXES_NOISE's start; stage 7 V: the rest). The config is
//! kiln-config's shape (modules/probe.rs), the accelerometer checks at
//! connect its connect check; the maths is shaper_calibrate.rs.
//!
//! The accelerometers: lis2dw (its start reads WHO_AM_I: in batch mode
//! that read has no answer, klippy's IndexError; live, its
//! AccelQueryHelper: lis2dw.rs, stage 7 accelerometer) and the oracle's
//! test accelerometer [edge_v] (edge_v.rs). ShaperCalibrate.background_process_exec's calculations
//! run on a thread while the reactor pauses, as klippy's child process.

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::probe::{self as shape, ResonanceTester as Config, SweepingConfig};
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::py;
use kiln_motion::toolhead;

use super::adxl345::{self, AccelQuery};
use super::shaper_calibrate::{self as sc, CalibrationData};
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;

/// An accelerometer resonance_tester can start (`hasattr(chip,
/// 'start_internal_client')`)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Chip {
    /// pkg_e.accels[i]
    Lis2dw(usize),
    /// [edge_v] (pkg_v.edge)
    Edge,
}

/// resonance_tester.ResonanceTester (its accel_chips: axes and the chip,
/// from klippy:connect)
pub struct ResonanceTester {
    pub accel_chip_names: Vec<(String, String)>,
    pub accel_chips: Vec<(String, Chip)>,
    pub move_speed: f64,
    pub max_smoothing: Option<f64>,
    pub probe_points: Vec<Vec<f64>>,
    pub generator: Sweeping,
}

// resonance_tester.load_config (ResonanceTester.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = shape::resonance_tester_load_config(p, config)?;
    let c = o.clone().downcast::<Config>().map_err(|_| load::not_ported("resonance_tester object"))?;
    super::modules(p).borrow_mut().x.pkg_e.resonance = Some(ResonanceTester {
        accel_chip_names: c.accel_chip_names.clone(),
        accel_chips: Vec::new(),
        move_speed: c.move_speed,
        max_smoothing: c.max_smoothing,
        probe_points: c.probe_points.clone(),
        generator: Sweeping::new(c.generator.clone()),
    });
    load::ported(p, &["MEASURE_AXES_NOISE", "TEST_RESONANCES", "SHAPER_CALIBRATE"])?;
    // ResonanceTester.connect (after the shape's checks)
    load::on(p, "klippy:connect", |h, _| {
        let names = h.pkg_e.resonance.as_ref().unwrap().accel_chip_names.clone();
        let mut chips = Vec::new();
        for (axis, chip_name) in names {
            if chip_name.is_empty() {
                continue;
            }
            let chip = h
                .accel_chip(&chip_name)
                .ok_or_else(|| load::not_ported(format!("resonance_tester's accelerometer '{chip_name}' (no runtime)")))?;
            chips.push((axis, chip));
        }
        h.pkg_e.resonance.as_mut().unwrap().accel_chips = chips;
        Ok(())
    });
    Ok(o)
}

// ---- TestAxis, _parse_axis ----

/// resonance_tester.TestAxis
#[derive(Clone, Debug)]
pub struct TestAxis {
    name: String,
    vib_dir: [f64; 3],
}

impl TestAxis {
    // TestAxis(axis=...): ord(axis) - ord('x') picks the direction
    #[optimize(size)]
    pub fn axis(axis: &str) -> std::result::Result<TestAxis, kiln_motion::CommandError> {
        let mut it = axis.chars();
        let (Some(c), None) = (it.next(), it.next()) else {
            return Err(internal(format!(
                "TypeError: ord() expected a character, but string of length {} found",
                axis.chars().count()
            )));
        };
        let vib_dir = match c {
            'x' => [1., 0., 0.],
            'y' => [0., 1., 0.],
            'z' => [0., 0., 1.],
            // [...][ord(axis)-ord('x')]: negative indexes from the end
            'w' => [0., 0., 1.],
            'v' => [0., 1., 0.],
            'u' => [1., 0., 0.],
            _ => return Err(internal("IndexError: list index out of range")),
        };
        Ok(TestAxis { name: axis.to_string(), vib_dir })
    }

    // TestAxis(vib_dir=...)
    #[optimize(size)]
    pub fn dir(vib_dir: [f64; 3]) -> std::result::Result<TestAxis, kiln_motion::CommandError> {
        let name = format!(
            "axis={},{},{}",
            py::fmt_f(vib_dir[0], 3),
            py::fmt_f(vib_dir[1], 3),
            py::fmt_f(vib_dir[2], 3)
        );
        let sq: Vec<f64> = vib_dir.iter().map(|d| d * d).collect();
        let s = py::sum(&sq).sqrt();
        if s == 0. {
            return Err(internal("ZeroDivisionError: division by zero"));
        }
        Ok(TestAxis { name, vib_dir: [vib_dir[0] / s, vib_dir[1] / s, vib_dir[2] / s] })
    }

    /// matches(chip_axis)
    #[optimize(size)]
    pub fn matches(&self, chip_axis: &str) -> bool {
        (py::truthy(self.vib_dir[0]) && chip_axis.contains('x'))
            || (py::truthy(self.vib_dir[1]) && chip_axis.contains('y'))
            || (py::truthy(self.vib_dir[2]) && chip_axis.contains('z'))
    }

    #[optimize(size)]
    pub fn get_dir(&self) -> [f64; 3] {
        self.vib_dir
    }

    #[optimize(size)]
    pub fn get_name(&self) -> &str {
        &self.name
    }

    /// get_point(l)
    #[optimize(size)]
    pub fn get_point(&self, l: f64) -> [f64; 3] {
        [self.vib_dir[0] * l, self.vib_dir[1] * l, self.vib_dir[2] * l]
    }
}

/// float(s.strip())
#[optimize(size)]
fn parse_stripped(s: &str) -> Option<f64> {
    py::parse_float(py::strip(s)).ok()
}

// resonance_tester._parse_axis(gcmd, raw_axis)
#[optimize(size)]
fn parse_axis(raw_axis: &str) -> std::result::Result<TestAxis, kiln_motion::CommandError> {
    let raw_axis = raw_axis.to_lowercase();
    if ["x", "y", "z"].contains(&raw_axis.as_str()) {
        return TestAxis::axis(&raw_axis);
    }
    let dirs: Vec<&str> = raw_axis.split(',').collect();
    if dirs.len() != 2 && dirs.len() != 3 {
        return Err(cerr(format!("Invalid format of axis '{raw_axis}'")));
    }
    let bad = || cerr(format!("Unable to parse axis direction '{raw_axis}'"));
    let dir_x = parse_stripped(dirs[0]).ok_or_else(bad)?;
    let dir_y = parse_stripped(dirs[1]).ok_or_else(bad)?;
    let dir_z = if dirs.len() == 3 { parse_stripped(dirs[2]).ok_or_else(bad)? } else { 0. };
    TestAxis::dir([dir_x, dir_y, dir_z])
}

// ---- the test generators ----

/// resonance_tester.SweepingVibrationsTestGenerator (with its
/// VibrationPulseTestGenerator): the config and prepare_test's values
#[derive(Clone, Debug)]
pub struct Sweeping {
    c: SweepingConfig,
    freq_start: f64,
    freq_end: f64,
    test_accel_per_hz: f64,
    test_hz_per_sec: f64,
    test_sweeping_accel: f64,
    test_sweeping_period: f64,
}

impl Sweeping {
    #[optimize(size)]
    fn new(c: SweepingConfig) -> Sweeping {
        Sweeping {
            c,
            freq_start: 0.,
            freq_end: 0.,
            test_accel_per_hz: 0.,
            test_hz_per_sec: 0.,
            test_sweeping_accel: 0.,
            test_sweeping_period: 0.,
        }
    }

    // SweepingVibrationsTestGenerator.prepare_test (and the pulse one's)
    #[optimize(size)]
    fn prepare_test(&mut self, gcmd: &GCodeCommand, is_z: bool) -> CResult {
        let c = &self.c;
        self.freq_start = gcmd.get_float("FREQ_START", Some(Some(c.min_freq)), Check::minval(1.))?.unwrap();
        let end_check = Check { minval: Some(Num::F(self.freq_start)), maxval: Some(Num::F(300.)), ..Check::NONE };
        self.freq_end =
            gcmd.get_float("FREQ_END", Some(Some(if is_z { c.max_freq_z } else { c.max_freq })), end_check)?.unwrap();
        self.test_accel_per_hz = gcmd
            .get_float("ACCEL_PER_HZ", Some(Some(if is_z { c.accel_per_hz_z } else { c.accel_per_hz })), Check::above(0.))?
            .unwrap();
        let hz_check = Check { above: Some(Num::F(0.)), maxval: Some(Num::F(2.)), ..Check::NONE };
        self.test_hz_per_sec = gcmd.get_float("HZ_PER_SEC", Some(Some(c.hz_per_sec)), hz_check)?.unwrap();
        self.test_sweeping_accel = gcmd
            .get_float(
                "SWEEPING_ACCEL",
                Some(Some(if is_z { c.sweeping_accel_z } else { c.sweeping_accel })),
                Check::above(0.),
            )?
            .unwrap();
        self.test_sweeping_period =
            gcmd.get_float("SWEEPING_PERIOD", Some(Some(c.sweeping_period)), Check::minval(0.))?.unwrap();
        Ok(())
    }

    // VibrationPulseTestGenerator.gen_test
    #[optimize(size)]
    fn gen_pulses(&self) -> Vec<(f64, f64, f64)> {
        let mut freq = self.freq_start;
        let mut res = Vec::new();
        let mut sign = 1.;
        let mut time = 0.;
        while freq <= self.freq_end + 0.000001 {
            let t_seg = 0.25 / freq;
            let accel = self.test_accel_per_hz * freq;
            time += t_seg;
            res.push((time, sign * accel, freq));
            time += t_seg;
            res.push((time, -sign * accel, freq));
            freq += 2. * t_seg * self.test_hz_per_sec;
            sign = -sign;
        }
        res
    }

    // SweepingVibrationsTestGenerator.gen_test
    #[optimize(size)]
    fn gen_test(&self) -> Vec<(f64, f64, f64)> {
        let test_seq = self.gen_pulses();
        let mut accel_fraction = 2.0f64.sqrt() * 0.125;
        let (mut t_rem, sweeping_accel) = if py::truthy(self.test_sweeping_period) {
            (self.test_sweeping_period * accel_fraction, self.test_sweeping_accel)
        } else {
            (f64::INFINITY, 0.)
        };
        let mut res = Vec::with_capacity(test_seq.len());
        let mut last_t = 0.;
        let mut sig = 1.;
        accel_fraction += 0.25;
        for (next_t, accel, freq) in test_seq {
            let mut t_seg = next_t - last_t;
            while t_rem <= t_seg {
                last_t += t_rem;
                res.push((last_t, accel + sweeping_accel * sig, freq));
                t_seg -= t_rem;
                t_rem = self.test_sweeping_period * accel_fraction;
                accel_fraction = 0.5;
                sig = -sig;
            }
            t_rem -= t_seg;
            res.push((next_t, accel + sweeping_accel * sig, freq));
            last_t = next_t;
        }
        res
    }

    #[optimize(size)]
    fn get_max_freq(&self) -> f64 {
        self.freq_end
    }
}

// ---- the accelerometer clients ----

/// adxl345.AccelQueryHelper's part resonance_tester uses (edge_v's
/// client is the same shape; a lis2dw's is its AccelQueryHelper)
pub struct Client {
    pub chip: Chip,
    pub request_start_time: f64,
    pub request_end_time: f64,
    /// get_samples() once finished
    pub samples: Vec<[f64; 4]>,
    pub is_finished: bool,
    /// has_valid_samples() once finished
    pub valid: bool,
    /// the lis2dw's AccelQueryHelper
    pub aq: Option<Rc<RefCell<AccelQuery>>>,
}

impl Host {
    /// printer.lookup_object(name) as an accelerometer: None for an
    /// object without start_internal_client (or no object)
    #[optimize(size)]
    pub fn accel_chip(&self, name: &str) -> Option<Chip> {
        if let Some(i) = self.pkg_e.accels.iter().position(|a| a.full_name == name) {
            return Some(Chip::Lis2dw(i));
        }
        match &self.pkg_v.edge {
            Some(e) if e.full_name == name => Some(Chip::Edge),
            _ => None,
        }
    }

    /// chip.name (the section name's last word)
    #[optimize(size)]
    fn accel_chip_name(&self, chip: Chip) -> String {
        match chip {
            Chip::Lis2dw(i) => self.pkg_e.accels[i].full_name.split_whitespace().last().unwrap_or("").to_string(),
            Chip::Edge => self.pkg_v.edge.as_ref().unwrap().name.clone(),
        }
    }

    /// chip.start_internal_client()
    #[optimize(size)]
    fn accel_start_client(&mut self, chip: Chip) -> std::result::Result<Client, kiln_motion::CommandError> {
        match chip {
            Chip::Lis2dw(i) => {
                let aq = self.accel_start_internal_client(i)?;
                let t = aq.borrow().request_start_time;
                Ok(Client { chip, request_start_time: t, request_end_time: t, samples: Vec::new(), is_finished: false, valid: false, aq: Some(aq) })
            }
            Chip::Edge => super::edge_v::start_internal_client(self),
        }
    }

    /// aclient.finish_measurements(); the samples and has_valid_samples
    /// (no batch comes to a finished client)
    #[optimize(size)]
    fn accel_finish(&mut self, c: &mut Client) {
        if let Some(aq) = c.aq.clone() {
            self.accel_finish_measurements(&aq);
            let mut q = aq.borrow_mut();
            c.request_end_time = q.request_end_time;
            c.is_finished = true;
            c.valid = q.has_valid_samples();
            c.samples = q.get_samples().to_vec();
            return;
        }
        c.request_end_time = self.mh.th.get_last_move_time();
        toolhead::wait_moves(self);
        c.is_finished = true;
        c.valid = !c.samples.is_empty();
    }

    /// The Python repr of a client (process_accelerometer_data's error)
    #[optimize(size)]
    fn client_repr(c: &Client) -> &'static str {
        match c.chip {
            Chip::Lis2dw(_) => "<extras.adxl345.AccelQueryHelper object at 0x0>",
            Chip::Edge => "<extras.edge_v.EdgeAccelClient object at 0x0>",
        }
    }
}


// ---- ShaperCalibrate's process side ----

impl Host {
    /// ShaperCalibrate.background_process_exec(method, args): the job on a
    /// thread, the reactor paused 0.1 s at a time until it is done (the
    /// first check always waits: a new process is alive and has sent
    /// nothing), "Wait for calculations.." every 5 s. The batch clock
    /// jumps over a pause, so there each pause also waits up to 0.1 s of
    /// real time for the thread, as klippy's real pause gives its child.
    #[optimize(size)]
    fn background<T: Send + 'static>(&mut self, job: impl FnOnce() -> T + Send + 'static) -> T {
        let handle = std::thread::spawn(job);
        let virtual_clock = self.reactor.is_batch();
        let mut eventtime = self.monotonic();
        let mut last_report_time = eventtime;
        let mut first = true;
        while first || !handle.is_finished() {
            first = false;
            if eventtime > last_report_time + 5. {
                last_report_time = eventtime;
                self.respond_info("Wait for calculations..", false);
            }
            eventtime = self.pause(eventtime + 0.1);
            if virtual_clock {
                let t0 = std::time::Instant::now();
                while !handle.is_finished() && t0.elapsed() < std::time::Duration::from_millis(100) {
                    std::thread::sleep(std::time::Duration::from_millis(1));
                }
            }
        }
        handle.join().unwrap_or_else(|_| panic!("kiln-host: a calculation thread panicked"))
    }

    /// ShaperCalibrate.process_accelerometer_data(name, data): the
    /// client's samples move to the calculation (nothing reads them after)
    #[optimize(size)]
    fn process_accelerometer_data(&mut self, name: Option<String>, c: &mut Client) -> std::result::Result<CalibrationData, kiln_motion::CommandError> {
        let samples = std::mem::take(&mut c.samples);
        let r = self.background(move || sc::calc_freq_response(name, &samples));
        match r {
            Ok(Some(d)) => Ok(d),
            Ok(None) => Err(cerr(format!("Internal error processing accelerometer data {}", Host::client_repr(c)))),
            Err(e) => Err(cerr(format!("Error in remote calculation: {e}"))),
        }
    }
}

/// find_best_shaper's fits through background_process_exec and its
/// logger (gcmd.respond_info)
struct Exec<'a> {
    h: &'a mut Host,
    data: Arc<CalibrationData>,
    opts: sc::FitOpts,
}

impl sc::Exec for Exec<'_> {
    #[optimize(size)]
    fn fit(&mut self, name: &str) -> std::result::Result<sc::Fit, String> {
        let (data, opts, name) = (self.data.clone(), self.opts.clone(), name.to_string());
        self.h.background(move || sc::fit_shaper(&name, &data, &opts)).map_err(|e| format!("Error in remote calculation: {e}"))
    }
    #[optimize(size)]
    fn log(&mut self, msg: &str) {
        self.h.respond_info(msg, true);
    }
}

// ---- ResonanceTestExecutor ----

impl Host {
    // resonance_tester.lookup_z_limits(configfile)
    #[optimize(size)]
    fn lookup_z_limits(&mut self) -> (f64, f64) {
        let st = self.printer.configfile().borrow().get_status();
        let pc = st.get("settings").and_then(|s| s.get("printer"));
        let get = |k: &str| pc.and_then(|p| p.get(k)).and_then(|v| v.as_f64());
        let max_z_velocity = get("max_z_velocity").or_else(|| get("max_velocity")).unwrap_or(0.);
        let max_z_accel = get("max_z_accel").or_else(|| get("max_accel")).unwrap_or(0.);
        (max_z_velocity, max_z_accel)
    }

    // ResonanceTestExecutor.run_test(test_seq, axis, gcmd)
    #[optimize(size)]
    fn resonance_run_test(&mut self, test_seq: &[(f64, f64, f64)], axis: &TestAxis, gcmd: &GCodeCommand) -> CResult {
        let tpos = self.mh.th.get_position();
        let (mut x, mut y, mut z) = (tpos[0], tpos[1], tpos[2]);
        let rest: Vec<f64> = tpos[3..].to_vec();
        let pos = |p: [f64; 3]| -> Vec<f64> {
            let mut v = p.to_vec();
            v.extend_from_slice(&rest);
            v
        };
        // Override maximum acceleration and acceleration to
        // deceleration based on the maximum test frequency
        let old_max_velocity = self.mh.th.max_velocity;
        let old_max_accel = self.mh.th.max_accel;
        let old_minimum_cruise_ratio = self.mh.th.min_cruise_ratio;
        let abs_accels: Vec<f64> = test_seq.iter().map(|t| t.1.abs()).collect();
        if abs_accels.is_empty() {
            return Err(internal("ValueError: max() iterable argument is empty"));
        }
        let max_accel = py::max_of(&abs_accels);
        let mut max_velocity = 0.;
        let (mut last_v, mut last_t) = (0f64, 0f64);
        for &(next_t, accel, _freq) in test_seq {
            let v = last_v + accel * (next_t - last_t);
            max_velocity = py::max2(max_velocity, v.abs());
            last_t = next_t;
            last_v = v;
        }
        if py::truthy(axis.get_dir()[2]) {
            let (max_z_velocity, max_z_accel) = self.lookup_z_limits();
            let mut error_msg = String::new();
            if max_velocity > max_z_velocity {
                error_msg = format!(
                    "Insufficient maximum Z velocity for these test parameters, increase at least to {} mm/s for the resonance test.",
                    py::fmt_f(max_velocity + 0.5, 0)
                );
            }
            if max_accel > max_z_accel {
                if !error_msg.is_empty() {
                    error_msg.push('\n');
                }
                error_msg.push_str(&format!(
                    "Insufficient maximum Z acceleration for these test parameters, increase at least to {} mm/s^2 for the resonance test.",
                    py::fmt_f(max_accel + 0.5, 0)
                ));
            }
            if !error_msg.is_empty() {
                return Err(cerr(error_msg));
            }
        }
        self.run_script_from_command(&format!(
            "SET_VELOCITY_LIMIT VELOCITY={} ACCEL={} MINIMUM_CRUISE_RATIO=0",
            py::fmt_f(max_velocity + 0.5, 0),
            py::fmt_f(max_accel + 0.5, 0)
        ))?;
        let mut input_shaper = false;
        if self.shaper.is_some() && gcmd.get_int("INPUT_SHAPING", Some(Some(0)), Check::NONE)?.unwrap() == 0 {
            self.input_shaper_disable()?;
            self.respond_info("Disabled [input_shaper] for resonance testing", true);
            input_shaper = true;
        }
        let (mut last_v, mut last_t, mut last_freq) = (0f64, 0f64, 0f64);
        for &(next_t, accel, freq) in test_seq {
            let t_seg = next_t - last_t;
            let abs_last_v = last_v.abs();
            let last_v2 = last_v * last_v;
            let (v, abs_v, half_inv_accel, d);
            if accel.abs() < 0.000001 {
                v = last_v;
                abs_v = abs_last_v;
                if abs_v < 0.000001 {
                    toolhead::dwell(self, t_seg);
                    last_t = next_t;
                    last_freq = freq;
                    continue;
                }
                half_inv_accel = 0.;
                d = v * t_seg;
            } else {
                self.mh.th.set_max_velocities(None, Some(accel.abs()), None, None);
                let mut vv = last_v + accel * t_seg;
                let mut av = vv.abs();
                if av < 0.000001 {
                    vv = 0.;
                    av = 0.;
                }
                v = vv;
                abs_v = av;
                half_inv_accel = 0.5 / accel;
                d = (v * v - last_v2) * half_inv_accel;
            }
            let [dx, dy, dz] = axis.get_point(d);
            let (nx, ny, nz) = (x + dx, y + dy, z + dz);
            self.mh.th.limit_next_junction_speed(abs_last_v);
            if v * last_v < 0. {
                // The move first goes to a complete stop, then changes direction
                let d_decel = -last_v2 * half_inv_accel;
                let [ddx, ddy, ddz] = axis.get_point(d_decel);
                toolhead::move_to(self, &pos([x + ddx, y + ddy, z + ddz]), abs_last_v)?;
                toolhead::move_to(self, &pos([nx, ny, nz]), abs_v)?;
            } else {
                toolhead::move_to(self, &pos([nx, ny, nz]), py::max2(abs_v, abs_last_v))?;
            }
            if freq.floor() > last_freq.floor() {
                self.respond_info(&format!("Testing frequency {} Hz", py::fmt_f(freq, 0)), true);
                let t = self.monotonic() + 0.01;
                self.pause(t);
            }
            x = nx;
            y = ny;
            z = nz;
            last_t = next_t;
            last_v = v;
            last_freq = freq;
        }
        if py::truthy(last_v) {
            // Decelerate to a stop, continuing in the direction of motion
            let d_decel = 0.5 * last_v * last_v.abs() / old_max_accel;
            let [ddx, ddy, ddz] = axis.get_point(d_decel);
            self.mh.th.set_max_velocities(None, Some(old_max_accel), None, None);
            toolhead::move_to(self, &pos([x + ddx, y + ddy, z + ddz]), last_v.abs())?;
        }
        // Restore the original acceleration values
        self.run_script_from_command(&format!(
            "SET_VELOCITY_LIMIT VELOCITY={} ACCEL={} MINIMUM_CRUISE_RATIO={}",
            py::fmt_f(old_max_velocity, 3),
            py::fmt_f(old_max_accel, 3),
            py::fmt_f(old_minimum_cruise_ratio, 3)
        ))?;
        // Restore input shaper if it was disabled for resonance testing
        if input_shaper {
            self.input_shaper_enable()?;
            self.respond_info("Re-enabled [input_shaper]", true);
        }
        Ok(())
    }

    // InputShaper.disable_shaping
    #[optimize(size)]
    fn input_shaper_disable(&mut self) -> CResult {
        for s in self.shaper.as_mut().unwrap().shapers.iter_mut() {
            s.disable_shaping();
        }
        self.update_input_shaping()
    }

    // InputShaper.enable_shaping
    #[optimize(size)]
    fn input_shaper_enable(&mut self) -> CResult {
        for s in self.shaper.as_mut().unwrap().shapers.iter_mut() {
            s.enable_shaping();
        }
        self.update_input_shaping()
    }
}

// ---- ResonanceTester ----

/// resonance_tester.ResonanceTester.get_filename
#[optimize(size)]
fn get_filename(base: &str, name_suffix: &str, axis: Option<&TestAxis>, point: Option<&[f64]>, chip_name: Option<&str>) -> String {
    let mut name = base.to_string();
    if let Some(a) = axis {
        name.push('_');
        name.push_str(a.get_name());
    }
    if let Some(c) = chip_name.filter(|c| !c.is_empty()) {
        name.push('_');
        name.push_str(&c.replace(' ', "_"));
    }
    if let Some(p) = point.filter(|p| !p.is_empty()) {
        name.push_str(&format!("_{}_{}_{}", py::fmt_f(p[0], 3), py::fmt_f(p[1], 3), py::fmt_f(p[2], 3)));
    }
    name.push('_');
    name.push_str(name_suffix);
    format!("/tmp/{name}.csv")
}

/// is_valid_name_suffix: `.replace('-', '').replace('_', '').isalnum()`
#[optimize(size)]
pub fn is_valid_name_suffix(name_suffix: &str) -> bool {
    let s: String = name_suffix.chars().filter(|&c| c != '-' && c != '_').collect();
    !s.is_empty() && s.chars().all(char::is_alphanumeric)
}

/// time.strftime("%Y%m%d_%H%M%S") (local time)
#[optimize(size)]
pub fn strftime_now() -> String {
    let mut t: libc::time_t = 0;
    let mut tm: libc::tm = unsafe { std::mem::zeroed() };
    let mut buf = [0u8; 32];
    let n = unsafe {
        libc::time(&mut t);
        libc::localtime_r(&t, &mut tm);
        libc::strftime(buf.as_mut_ptr() as *mut libc::c_char, buf.len(), c"%Y%m%d_%H%M%S".as_ptr(), &tm)
    };
    String::from_utf8_lossy(&buf[..n]).into_owned()
}

/// ShaperCalibrate.save_calibration_data's file
#[optimize(size)]
fn save_calibration_file(output: &str, data: &CalibrationData, shapers: Option<&[sc::CalibrationResult]>, max_freq: Option<f64>) -> CResult {
    let text = sc::calibration_csv(data, shapers, max_freq).map_err(internal)?;
    std::fs::write(crate::live::replay::tmp_path(output), text).map_err(|e| {
        // raise self.error("Error writing to file '%s': %s", output, str(e)):
        // the exception's text is its args tuple
        cerr(format!(
            "({}, {}, {})",
            py::repr_str("Error writing to file '%s': %s"),
            py::repr_str(output),
            py::repr_str(&kiln_py::os_error(&e, output))
        ))
    })
}

/// One raw value of _run_test: (chip_axis or the axis, the client, the
/// chip's name)
struct Raw {
    client: Client,
    chip_name: String,
}

impl Host {
    #[optimize(size)]
    fn resonance(&self) -> &ResonanceTester {
        self.pkg_e.resonance.as_ref().unwrap()
    }

    // ResonanceTester._parse_chips(accel_chips)
    #[optimize(size)]
    fn parse_chips(&self, accel_chips: &str) -> std::result::Result<Vec<Chip>, kiln_motion::CommandError> {
        let mut parsed = Vec::new();
        for chip_name in accel_chips.split(',') {
            let name = py::strip(chip_name);
            if !self.printer.has_object(name) {
                return Err(cerr(format!("Name '{chip_name}' is not valid for CHIPS parameter")));
            }
            match self.accel_chip(name) {
                Some(c) => parsed.push(c),
                None => return Err(cerr(format!("'{chip_name}' is not an accelerometer"))),
            }
        }
        Ok(parsed)
    }

    // ResonanceTester._run_test(gcmd, axes, helper, name_suffix,
    // raw_name_suffix, accel_chips, test_point): the calibration data per
    // axis (None without a helper)
    #[optimize(size)]
    fn resonance_run(
        &mut self,
        gcmd: &GCodeCommand,
        axes: &[TestAxis],
        helper: bool,
        name_suffix: &str,
        raw_name_suffix: Option<&str>,
        accel_chips: Option<&[Chip]>,
        test_point: Option<&[f64]>,
    ) -> std::result::Result<Vec<Option<CalibrationData>>, kiln_motion::CommandError> {
        let mut calibration_data: Vec<Option<CalibrationData>> = axes.iter().map(|_| None).collect();
        let has_z: Vec<bool> = axes.iter().map(|a| py::truthy(a.get_dir()[2])).collect();
        let all_z = has_z.iter().all(|&z| z);
        if all_z != has_z.iter().any(|&z| z) {
            return Err(cerr("Cannot test Z axis together with other axes"));
        }
        let mut generator = self.resonance().generator.clone();
        generator.prepare_test(gcmd, all_z)?;
        self.pkg_e.resonance.as_mut().unwrap().generator = generator.clone();
        let test_points: Vec<Vec<f64>> = match test_point {
            Some(p) => vec![p.to_vec()],
            None => self.resonance().probe_points.clone(),
        };
        let move_speed = self.resonance().move_speed;
        for point in &test_points {
            let coord: Vec<Option<f64>> = point.iter().map(|v| Some(*v)).collect();
            self.toolhead_manual_move(&coord, move_speed)?;
            if test_points.len() > 1 || test_point.is_some() {
                self.respond_info(
                    &format!("Probing point ({}, {}, {})", py::fmt_f(point[0], 3), py::fmt_f(point[1], 3), py::fmt_f(point[2], 3)),
                    true,
                );
            }
            let point_name = if test_points.len() > 1 { Some(point.as_slice()) } else { None };
            for (ai, axis) in axes.iter().enumerate() {
                toolhead::wait_moves(self);
                toolhead::dwell(self, 0.500);
                if axes.len() > 1 {
                    self.respond_info(&format!("Testing axis {}", axis.get_name()), true);
                }
                let mut raw_values: Vec<Raw> = Vec::new();
                match accel_chips {
                    None => {
                        let chips = self.resonance().accel_chips.clone();
                        for (chip_axis, chip) in chips {
                            if axis.matches(&chip_axis) {
                                let client = self.accel_start_client(chip)?;
                                raw_values.push(Raw { client, chip_name: self.accel_chip_name(chip) });
                            }
                        }
                    }
                    Some(chips) => {
                        for &chip in chips {
                            let client = self.accel_start_client(chip)?;
                            raw_values.push(Raw { client, chip_name: self.accel_chip_name(chip) });
                        }
                    }
                }
                if raw_values.is_empty() {
                    return Err(cerr(format!(
                        "No accelerometers specified that can measure resonances over axis '{}'",
                        axis.get_name()
                    )));
                }
                // Generate moves
                let test_seq = generator.gen_test();
                self.resonance_run_test(&test_seq, axis, gcmd)?;
                let named = accel_chips.is_some() || raw_values.len() > 1;
                for r in raw_values.iter_mut() {
                    self.accel_finish(&mut r.client);
                    if let Some(raw_suffix) = raw_name_suffix {
                        let raw_name =
                            get_filename("raw_data", raw_suffix, Some(axis), point_name, named.then_some(r.chip_name.as_str()));
                        // AccelQueryHelper.write_to_file (a child process
                        // there: a thread); edge_v's writes at once
                        let path = crate::live::replay::tmp_path(&raw_name);
                        match &r.client.aq {
                            Some(aq) => adxl345::write_to_file(path, aq.borrow_mut().file_samples()),
                            None => {
                                let _ = std::fs::write(&path, adxl345::raw_csv(&r.client.samples));
                            }
                        }
                        self.respond_info(&format!("Writing raw accelerometer data to {raw_name} file"), true);
                    }
                }
                if !helper {
                    continue;
                }
                for r in raw_values.iter_mut() {
                    if !r.client.valid {
                        return Err(cerr(format!("accelerometer '{}' measured no data", r.chip_name)));
                    }
                    let name =
                        get_filename("resonances", name_suffix, Some(axis), point_name, named.then_some(r.chip_name.as_str()));
                    let new_data = self.process_accelerometer_data(Some(name), &mut r.client)?;
                    match &mut calibration_data[ai] {
                        None => calibration_data[ai] = Some(new_data),
                        Some(d) => d.add_data(new_data),
                    }
                }
            }
        }
        Ok(calibration_data)
    }

    // ResonanceTester.cmd_TEST_RESONANCES
    #[optimize(size)]
    pub fn cmd_test_resonances(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        // Parse parameters
        let axis = parse_axis(&gcmd.get("AXIS", None)?.unwrap().to_lowercase())?;
        let chips_str = gcmd.params.get("CHIPS").cloned();
        let test_point_s = gcmd.params.get("POINT").cloned();
        let mut test_point: Option<Vec<f64>> = None;
        if let Some(tp) = test_point_s.filter(|s| !s.is_empty()) {
            let test_coords: Vec<&str> = tp.split(',').collect();
            if test_coords.len() != 3 {
                return Err(cerr("Invalid POINT parameter, must be 'x,y,z'"));
            }
            let parsed: Option<Vec<f64>> = test_coords.iter().map(|p| parse_stripped(p)).collect();
            test_point = Some(parsed.ok_or_else(|| {
                cerr("Invalid POINT parameter, must be 'x,y,z' where x, y and z are valid floating point numbers")
            })?);
        }
        let accel_chips = match chips_str.filter(|s| !s.is_empty()) {
            Some(s) => Some(self.parse_chips(&s)?),
            None => None,
        };
        let outputs_s = gcmd.get("OUTPUT", Some("resonances"))?.unwrap().to_lowercase();
        let outputs: Vec<&str> = outputs_s.split(',').collect();
        for output in &outputs {
            if *output != "resonances" && *output != "raw_data" {
                return Err(cerr(format!("Unsupported output '{output}', only 'resonances' and 'raw_data' are supported")));
            }
        }
        let name_suffix = match gcmd.params.get("NAME") {
            Some(n) => n.clone(),
            None => strftime_now(),
        };
        if !is_valid_name_suffix(&name_suffix) {
            return Err(cerr("Invalid NAME parameter"));
        }
        let csv_output = outputs.contains(&"resonances");
        let raw_output = outputs.contains(&"raw_data");
        // Setup calculation of resonances (ShaperCalibrate: numpy is there)
        let data = self
            .resonance_run(
                gcmd,
                std::slice::from_ref(&axis),
                csv_output,
                &name_suffix,
                raw_output.then_some(name_suffix.as_str()),
                accel_chips.as_deref(),
                test_point.as_deref(),
            )?
            .remove(0);
        if csv_output {
            let max_freq = 1.5 * self.resonance().generator.get_max_freq();
            let csv_name = get_filename("resonances", &name_suffix, Some(&axis), test_point.as_deref(), None);
            save_calibration_file(&csv_name, data.as_ref().expect("measured with a helper"), None, Some(max_freq))?;
            self.respond_info(&format!("Resonances data written to {csv_name} file"), true);
        }
        Ok(())
    }

    // ResonanceTester.cmd_SHAPER_CALIBRATE
    #[optimize(size)]
    pub fn cmd_shaper_calibrate(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        // Parse parameters
        let axis = gcmd.params.get("AXIS").cloned();
        let calibrate_axes = match axis.filter(|a| !a.is_empty()) {
            None => vec![TestAxis::axis("x")?, TestAxis::axis("y")?],
            Some(a) => {
                let l = a.to_lowercase();
                if !"xyz".contains(l.as_str()) {
                    return Err(cerr(format!("Unsupported axis '{a}'")));
                }
                vec![TestAxis::axis(&l)?]
            }
        };
        let accel_chips = match gcmd.params.get("CHIPS").cloned().filter(|s| !s.is_empty()) {
            Some(s) => Some(self.parse_chips(&s)?),
            None => None,
        };
        let max_smoothing =
            gcmd.get_float("MAX_SMOOTHING", Some(self.resonance().max_smoothing), Check::minval(0.05))?;
        let name_suffix = match gcmd.params.get("NAME") {
            Some(n) => n.clone(),
            None => strftime_now(),
        };
        if !is_valid_name_suffix(&name_suffix) {
            return Err(cerr("Invalid NAME parameter"));
        }
        let mut calibration_data =
            self.resonance_run(gcmd, &calibrate_axes, true, &name_suffix, None, accel_chips.as_deref(), None)?;
        for (ai, axis) in calibrate_axes.iter().enumerate() {
            let axis_name = axis.get_name().to_string();
            self.respond_info(&format!("Calculating the best input shaper parameters for {axis_name} axis"), true);
            let mut cd = calibration_data[ai].take().expect("measured with a helper");
            cd.normalize_to_frequencies();
            let scv = self.mh.th.square_corner_velocity;
            let max_freq = 1.5 * self.resonance().generator.get_max_freq();
            let data = Arc::new(cd);
            let opts = sc::FitOpts { scv, max_smoothing, max_freq: Some(max_freq), ..Default::default() };
            let (best, all) = {
                let mut ex = Exec { h: self, data: data.clone(), opts };
                sc::find_best_shaper(&data, None, None, &mut ex).map_err(cerr)?
            };
            self.respond_info(&sc::recommended_line(&axis_name, &best), true);
            if self.shaper.is_some() {
                self.shaper_apply_params(&axis_name, best.name, best.freq)?;
            }
            for (section, option, value) in sc::save_params(&axis_name, best.name, best.freq) {
                self.configfile_set(&section, &option, &value);
            }
            let csv_name = get_filename("calibration_data", &name_suffix, Some(axis), None, None);
            save_calibration_file(&csv_name, &data, Some(&all), Some(max_freq))?;
            self.respond_info(&format!("Shaper calibration data written to {csv_name} file"), true);
        }
        self.respond_info(
            "The SAVE_CONFIG command will update the printer config file\nwith these parameters and restart the printer.",
            true,
        );
        Ok(())
    }

    // ShaperCalibrate.apply_params(input_shaper, axis, shaper_name,
    // shaper_freq): SET_INPUT_SHAPER's handler with a made command (the
    // frequency as its repr: float() gives the same value back)
    #[optimize(size)]
    fn shaper_apply_params(&mut self, axis: &str, shaper_name: &str, shaper_freq: f64) -> CResult {
        if axis == "xy" {
            self.shaper_apply_params("x", shaper_name, shaper_freq)?;
            return self.shaper_apply_params("y", shaper_name, shaper_freq);
        }
        let axis = axis.to_uppercase();
        let gcmd = crate::printer::Host::create_gcode_command(
            "SET_INPUT_SHAPER",
            "SET_INPUT_SHAPER",
            vec![
                (format!("SHAPER_TYPE_{axis}").as_str(), shaper_name.to_string()),
                (format!("SHAPER_FREQ_{axis}").as_str(), py::repr(shaper_freq)),
            ],
        );
        self.cmd_set_input_shaper(&gcmd)
    }

    // ResonanceTester.cmd_MEASURE_AXES_NOISE
    #[optimize(size)]
    pub fn cmd_measure_axes_noise(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let meas_time = gcmd.get_float("MEAS_TIME", Some(Some(2.)), Check::above(0.))?.unwrap();
        let chips = self.resonance().accel_chips.clone();
        let mut raw_values: Vec<(String, Client)> = Vec::new();
        for (chip_axis, chip) in chips {
            let c = self.accel_start_client(chip)?;
            raw_values.push((chip_axis, c));
        }
        toolhead::dwell(self, meas_time);
        for (_, c) in raw_values.iter_mut() {
            self.accel_finish(c);
        }
        for (chip_axis, c) in raw_values.iter_mut() {
            if !c.valid {
                return Err(cerr(format!("{chip_axis}-axis accelerometer measured no data")));
            }
            let data = self.process_accelerometer_data(None, c)?;
            let (vx, vy, vz) = (sc::psd_mean(&data.psd_x), sc::psd_mean(&data.psd_y), sc::psd_mean(&data.psd_z));
            self.respond_info(&sc::noise_line(chip_axis, vx, vy, vz), true);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[optimize(size)]
    fn names_and_axes() {
        assert!(is_valid_name_suffix("a-b_c1"));
        assert!(!is_valid_name_suffix("a.b"));
        assert!(!is_valid_name_suffix("-_"));
        let a = parse_axis("1,1").unwrap();
        assert_eq!(a.get_name(), "axis=1.000,1.000,0.000");
        assert_eq!(a.get_dir()[0], 1. / 2f64.sqrt());
        assert!(a.matches("xy") && !a.matches("z"));
        assert_eq!(
            get_filename("raw_data", "n", Some(&a), Some(&[1., 2., 3.5]), Some("lis2dw b")),
            "/tmp/raw_data_axis=1.000,1.000,0.000_lis2dw_b_1.000_2.000_3.500_n.csv"
        );
        assert!(parse_axis("1,2,3,4").is_err());
        assert!(TestAxis::axis("xy").is_err());
    }
}
