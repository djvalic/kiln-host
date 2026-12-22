//! Config shapes of probe.py, bed_mesh, screws_tilt_adjust, manual_probe,
//! resonance_tester, lis2dw (adxl345.py's helpers and bus.py), tuning_tower,
//! garbage_collection, statistics, print_stats.

use crate::configfile::{Choices, ConfigWrapper, ListParser};
use crate::error::{Error, Result};
use crate::modules::gcode_macro::{Template, load_template};
use crate::modules::{lc, core};
use crate::pins::{PinChip, PinParams};
use crate::printer::{Module, Object, Printer, Registry};
use crate::py::{self, PyVal};
use crate::py::float_repr as frepr;
use kiln_motion::py::{fmt_f, max2, min2};
use std::rc::Rc;

pub fn register(r: &mut Registry) {
    r.register("probe", lc(probe_load_config));
    r.register("probe_accuracy", lc(probe_accuracy_load_config));
    r.register("bed_mesh", lc(bed_mesh_load_config));
    r.register("screws_tilt_adjust", lc(screws_tilt_adjust_load_config));
    r.register("manual_probe", lc(manual_probe_load_config));
    r.register("resonance_tester", lc(resonance_tester_load_config));
    r.register("lis2dw", Module { load_config: Some(lis2dw_load_config), load_config_prefix: Some(lis2dw_load_config) });
    // batch hw: lis3dh.py is lis2dw.LIS2DW with the LIS3DH type (the same
    // reads; the scale is kiln-host's)
    r.register("lis3dh", Module { load_config: Some(lis2dw_load_config), load_config_prefix: Some(lis2dw_load_config) });
    // batch hw: the other accelerometers (the same shape)
    r.register("mpu9250", Module { load_config: Some(mpu9250_load_config), load_config_prefix: Some(mpu9250_load_config) });
    r.register("icm20948", Module { load_config: Some(icm20948_load_config), load_config_prefix: Some(icm20948_load_config) });
    r.register("bmi160", Module { load_config: Some(bmi160_load_config), load_config_prefix: Some(bmi160_load_config) });
    r.register("tuning_tower", lc(tuning_tower_load_config));
    r.register("garbage_collection", lc(garbage_collection_load_config));
    r.register("statistics", lc(statistics_load_config));
    r.register("print_stats", lc(print_stats_load_config));
}

/// Python `str.split()` (whitespace runs)
fn split_ws(s: &str) -> Vec<&str> {
    s.split(py::isspace).filter(|x| !x.is_empty()).collect()
}

/// A getlists/getfloatlist result as rows of floats
pub(crate) fn float_rows(v: &PyVal) -> Vec<Vec<f64>> {
    v.items().unwrap_or(&[]).iter().map(|r| r.items().unwrap_or(&[]).iter().filter_map(PyVal::as_f64).collect()).collect()
}

pub(crate) fn floats_of(v: &PyVal) -> Vec<f64> {
    floats(v)
}

fn floats(v: &PyVal) -> Vec<f64> {
    v.items().unwrap_or(&[]).iter().filter_map(PyVal::as_f64).collect()
}

fn ints(v: &PyVal) -> Vec<i64> {
    v.items().unwrap_or(&[]).iter().filter_map(PyVal::as_i64).collect()
}

// ----------------------------------------------------------------------
// manual_probe.py
// ----------------------------------------------------------------------

/// manual_probe.lookup_z_endstop_config
pub fn lookup_z_endstop_config(config: &ConfigWrapper) -> Result<Option<ConfigWrapper>> {
    if config.has_section("stepper_z") {
        return Ok(Some(config.getsection("stepper_z")));
    }
    for cconfig in config.get_prefix_sections("carriage ") {
        let name = cconfig.get_name().to_string();
        let carriage_name = py::strip(split_ws(&name).last().copied().unwrap_or("")).to_string();
        let axis_name = cconfig.get("axis").d(carriage_name.as_str()).nv().s()?;
        if axis_name == "z" {
            return Ok(Some(cconfig));
        }
    }
    Ok(None)
}

/// manual_probe.ManualProbe
pub struct ManualProbe {
    pub z_position_endstop: Option<f64>,
    pub z_endstop_config_name: Option<String>,
    pub tower_position_endstops: [Option<f64>; 3],
}

// manual_probe.ManualProbe.__init__
fn manual_probe_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    p.load_object(config, "gcode_move")?;
    p.register_command("MANUAL_PROBE")?;
    let (mut z_position_endstop, mut z_endstop_config_name) = (None, None);
    if let Some(zconfig) = lookup_z_endstop_config(config)? {
        z_position_endstop = zconfig.getfloat("position_endstop").none().nv().of()?;
        z_endstop_config_name = Some(zconfig.get_name().to_string());
    }
    let mut towers = [None; 3];
    for (i, s) in ["stepper_a", "stepper_b", "stepper_c"].iter().enumerate() {
        towers[i] = config.getsection(s).getfloat("position_endstop").none().nv().of()?;
    }
    if z_position_endstop.is_some() {
        p.register_command("Z_ENDSTOP_CALIBRATE")?;
        p.register_command("Z_OFFSET_APPLY_ENDSTOP")?;
    }
    if config.getsection("printer").get("kinematics").s()? == "delta" {
        p.register_command("Z_OFFSET_APPLY_ENDSTOP")?;
    }
    Ok(Rc::new(ManualProbe { z_position_endstop, z_endstop_config_name, tower_position_endstops: towers }))
}

// ----------------------------------------------------------------------
// probe.py
// ----------------------------------------------------------------------

/// probe.lookup_minimum_z
pub fn lookup_minimum_z(config: &ConfigWrapper) -> Result<f64> {
    if let Some(zconfig) = lookup_z_endstop_config(config)? {
        return zconfig.getfloat("position_min").d(0.0).nv().f();
    }
    config.getsection("printer").getfloat("minimum_z_position").d(0.0).nv().f()
}

/// probe.ProbeOffsetsHelper
#[derive(Clone, Copy, Debug)]
pub struct ProbeOffsets {
    pub x_offset: f64,
    pub y_offset: f64,
    pub z_offset: f64,
}

// probe.ProbeOffsetsHelper.__init__
pub fn probe_offsets_helper(config: &ConfigWrapper) -> Result<ProbeOffsets> {
    Ok(ProbeOffsets {
        x_offset: config.getfloat("x_offset").d(0.0).f()?,
        y_offset: config.getfloat("y_offset").d(0.0).f()?,
        z_offset: config.getfloat("z_offset").f()?,
    })
}

/// probe.ProbeParameterHelper
#[derive(Clone, Debug)]
pub struct ProbeParams {
    pub speed: f64,
    pub lift_speed: f64,
    pub sample_count: i64,
    pub sample_retract_dist: f64,
    pub samples_result: String,
    pub samples_tolerance: f64,
    pub samples_retries: i64,
}

// probe.ProbeParameterHelper.__init__
pub fn probe_parameter_helper(p: &mut Printer, config: &ConfigWrapper) -> Result<ProbeParams> {
    p.lookup_object("gcode")?;
    let speed = config.getfloat("speed").d(5.0).above(0.0).f()?;
    let lift_speed = config.getfloat("lift_speed").d(speed).above(0.0).f()?;
    let sample_count = config.getint("samples").d(1).minval(1).i()?;
    let sample_retract_dist = config.getfloat("sample_retract_dist").d(2.0).above(0.0).f()?;
    let samples_result = config.getchoice("samples_result", Choices::list(&["median", "average"])).d("average").s()?;
    let samples_tolerance = config.getfloat("samples_tolerance").d(0.100).minval(0.0).f()?;
    let samples_retries = config.getint("samples_tolerance_retries").d(0).minval(0).i()?;
    Ok(ProbeParams { speed, lift_speed, sample_count, sample_retract_dist, samples_result, samples_tolerance, samples_retries })
}

/// probe.ProbeEndstopWrapper
pub struct ProbeEndstopWrapper {
    pub stow_on_each_sample: bool,
    pub activate_gcode: Template,
    pub deactivate_gcode: Template,
    pub mcu_endstop: Object,
    /// DescendToEndstopHelper's z_min_position
    pub z_min_position: f64,
}

// probe.ProbeEndstopWrapper.__init__ (with DescendToEndstopHelper and
// LookupZSteppers, which read nothing else)
pub fn probe_endstop_wrapper(p: &mut Printer, config: &ConfigWrapper) -> Result<ProbeEndstopWrapper> {
    let stow_on_each_sample = config.getboolean("deactivate_on_each_sample").d(true).b()?;
    p.load_object(config, "gcode_macro")?;
    let activate_gcode = load_template(p, config, "activate_gcode", Some(""))?;
    let deactivate_gcode = load_template(p, config, "deactivate_gcode", Some(""))?;
    let pin = config.get("pin").s()?;
    let mcu_endstop = p.setup_pin("endstop", &pin)?;
    // the MCU objects' creation order (stepper.py's log, kiln-host builds them)
    super::motion_stepper::state(p).borrow_mut().mcu_objects.push(super::motion_stepper::MotionObj::Endstop(mcu_endstop.clone(), None));
    let z_min_position = lookup_minimum_z(config)?;
    Ok(ProbeEndstopWrapper { stow_on_each_sample, activate_gcode, deactivate_gcode, mcu_endstop, z_min_position })
}

// probe.ProbeCommandHelper.__init__ (Klipper v0.14: PROBE_ACCURACY is
// probe_accuracy's, loaded here, 9ef7a5b01)
pub fn probe_command_helper(p: &mut Printer, config: &ConfigWrapper, can_set_z_offset: bool) -> Result<()> {
    p.lookup_object("gcode")?;
    p.register_command("QUERY_PROBE")?;
    p.register_command("PROBE")?;
    if can_set_z_offset {
        p.register_command("PROBE_CALIBRATE")?;
    }
    // Other commands
    p.load_object(config, "probe_accuracy")?;
    if can_set_z_offset {
        p.register_command("Z_OFFSET_APPLY_PROBE")?;
    }
    Ok(())
}

/// probe.HomingViaProbeHelper: the "probe" pin chip (probe:z_virtual_endstop)
pub struct HomingViaProbe {
    pub position_endstop: f64,
}

impl PinChip for HomingViaProbe {
    // probe.HomingViaProbeHelper.setup_pin
    fn setup_pin(&self, pin_type: &str, params: &PinParams) -> Result<Object> {
        if pin_type != "endstop" || params.pin != "z_virtual_endstop" {
            return Err(Error::pins("Probe virtual endstop only useful as endstop pin"));
        }
        if params.invert != 0 || params.pullup != 0 {
            return Err(Error::pins("Can not pullup/invert probe virtual endstop"));
        }
        // an endstop with its own position (stepper.py's rail reads it)
        Ok(Rc::new(super::motion::VirtualEndstop {
            position_endstop: self.position_endstop,
            inner: Some(Rc::new(HomingViaProbe { position_endstop: self.position_endstop })),
        }))
    }
}

// probe.HomingViaProbeHelper.__init__
pub fn homing_via_probe_helper(p: &mut Printer, position_endstop: f64) -> Result<()> {
    let pins = p.pins()?;
    let r = pins.borrow_mut().register_chip(&p.shared, "probe", Rc::new(HomingViaProbe { position_endstop }));
    r
}

/// probe.PrinterProbe
pub struct PrinterProbe {
    pub offsets: ProbeOffsets,
    pub params: ProbeParams,
    pub mcu_probe: ProbeEndstopWrapper,
}

// probe.PrinterProbe.__init__
fn probe_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let offsets = probe_offsets_helper(config)?;
    let params = probe_parameter_helper(p, config)?;
    let mcu_probe = probe_endstop_wrapper(p, config)?;
    // SampleAveragingHelper: event handlers only
    probe_command_helper(p, config, true)?;
    homing_via_probe_helper(p, offsets.z_offset)?;
    Ok(Rc::new(PrinterProbe { offsets, params, mcu_probe }))
}

/// probe.ProbePointsHelper
#[derive(Clone, Debug)]
pub struct ProbePoints {
    pub name: String,
    pub probe_points: Vec<Vec<f64>>,
    pub default_horizontal_move_z: f64,
    pub speed: f64,
}

impl ProbePoints {
    // probe.ProbePointsHelper.minimum_points
    pub fn minimum_points(&self, n: usize) -> Result<()> {
        if self.probe_points.len() < n {
            return Err(Error::config(format!("Need at least {n} probe points for {}", self.name)));
        }
        Ok(())
    }
    // probe.ProbePointsHelper.update_probe_points
    pub fn update_probe_points(&mut self, points: Vec<Vec<f64>>, min_points: usize) -> Result<()> {
        self.probe_points = points;
        self.minimum_points(min_points)
    }
}

// probe.ProbePointsHelper.__init__
pub fn probe_points_helper(p: &mut Printer, config: &ConfigWrapper, default_points: Option<Vec<Vec<f64>>>) -> Result<ProbePoints> {
    p.lookup_object("gcode")?;
    let mut probe_points = default_points.clone().unwrap_or_default();
    if default_points.is_none() || !config.get("points").none().val()?.is_none() {
        let v = config.getlists("points").seps(&[",", "\n"]).parser(ListParser::Float).count(2).val()?;
        probe_points = float_rows(&v);
    }
    let default_horizontal_move_z = config.getfloat("horizontal_move_z").d(5.0).f()?;
    let speed = config.getfloat("speed").d(50.0).above(0.0).f()?;
    Ok(ProbePoints { name: config.get_name().to_string(), probe_points, default_horizontal_move_z, speed })
}

// ----------------------------------------------------------------------
// screws_tilt_adjust.py
// ----------------------------------------------------------------------

/// screws_tilt_adjust.ScrewsTiltAdjust
pub struct ScrewsTiltAdjust {
    pub screws: Vec<(Vec<f64>, String)>,
    pub thread: i64,
    pub probe_helper: ProbePoints,
}

// screws_tilt_adjust.ScrewsTiltAdjust.__init__
fn screws_tilt_adjust_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let mut screws = Vec::new();
    for i in 0..99 {
        let prefix = format!("screw{}", i + 1);
        if config.get(&prefix).none().val()?.is_none() {
            break;
        }
        let coord = floats(&config.getfloatlist(&prefix).count(2).val()?);
        let default = format!("screw at {},{}", fmt_f(coord[0], 3), fmt_f(coord[1], 3));
        let name = config.get(&format!("{prefix}_name")).d(default.as_str()).s()?;
        screws.push((coord, name));
    }
    if screws.len() < 3 {
        return Err(Error::config("screws_tilt_adjust: Must have at least three screws"));
    }
    let threads = ["CW-M3", "CCW-M3", "CW-M4", "CCW-M4", "CW-M5", "CCW-M5", "CW-M6", "CCW-M6"];
    let pairs: Vec<(&str, i64)> = threads.iter().enumerate().map(|(i, t)| (*t, i as i64)).collect();
    let thread = config.getchoice("screw_thread", Choices::dict(&pairs)).d("CW-M3").i()?;
    let points: Vec<Vec<f64>> = screws.iter().map(|(c, _)| c.clone()).collect();
    let probe_helper = probe_points_helper(p, config, Some(points))?;
    probe_helper.minimum_points(3)?;
    p.lookup_object("gcode")?;
    p.register_command("SCREWS_TILT_CALCULATE")?;
    Ok(Rc::new(ScrewsTiltAdjust { screws, thread, probe_helper }))
}

// ----------------------------------------------------------------------
// bed_mesh.py
// ----------------------------------------------------------------------

/// bed_mesh.PROFILE_OPTIONS (in order): name, 'f' float, 'i' int, 's' str
const PROFILE_OPTIONS: &[(&str, char)] = &[
    ("min_x", 'f'), ("max_x", 'f'), ("min_y", 'f'), ("max_y", 'f'),
    ("x_count", 'i'), ("y_count", 'i'), ("mesh_x_pps", 'i'), ("mesh_y_pps", 'i'),
    ("algo", 's'), ("tension", 'f'),
];
const PROFILE_VERSION: i64 = 1;

// bed_mesh.within
fn within(coord: &[f64], min_c: &[f64], max_c: &[f64], tol: f64) -> bool {
    (max_c[0] + tol) >= coord[0] && coord[0] >= (min_c[0] - tol) && (max_c[1] + tol) >= coord[1] && coord[1] >= (min_c[1] - tol)
}

// bed_mesh.isclose
fn isclose(a: f64, b: f64) -> bool {
    (a - b).abs() <= (1e-09 * a.abs().max(b.abs())).max(0.0)
}

// bed_mesh.parse_config_pair
fn parse_config_pair(config: &ConfigWrapper, option: &str, default: i64, minval: Option<i64>, maxval: Option<i64>) -> Result<(i64, i64)> {
    let v = ints(&config.getintlist(option).d(PyVal::Tuple(vec![default.into(), default.into()])).val()?);
    let pair = if v.len() != 2 {
        if v.len() != 1 {
            let text = config.get(option).s()?;
            return Err(Error::config(format!("bed_mesh: malformed '{option}' value: {text}")));
        }
        (v[0], v[0])
    } else {
        (v[0], v[1])
    };
    if let Some(m) = minval
        && (pair.0 < m || pair.1 < m)
    {
        return Err(Error::config(format!("Option '{option}' in section bed_mesh must have a minimum of {m}")));
    }
    if let Some(m) = maxval
        && (pair.0 > m || pair.1 > m)
    {
        return Err(Error::config(format!("Option '{option}' in section bed_mesh must have a maximum of {m}")));
    }
    Ok(pair)
}

/// Python repr of a list of float lists ([c1, c3])
fn repr_region(a: &[f64], b: &[f64]) -> String {
    let l = |v: &[f64]| format!("[{}]", v.iter().map(|x| frepr(*x)).collect::<Vec<_>>().join(", "));
    format!("[{}, {}]", l(a), l(b))
}

/// bed_mesh.BedMesh (with BedMeshCalibrate, ProbeManager, MoveSplitter,
/// ProfileManager)
pub struct BedMesh {
    /// ProbeManager.cfg_overshoot (scan_overshoot)
    pub scan_overshoot: f64,
    pub x_count: i64,
    pub y_count: i64,
    pub mesh_min: (f64, f64),
    pub mesh_max: (f64, f64),
    pub radius: Option<f64>,
    pub origin: Option<Vec<f64>>,
    pub mesh_pps: (i64, i64),
    pub algo: String,
    pub tension: f64,
    pub zero_ref_pos: Option<Vec<f64>>,
    pub probe_points: Vec<Vec<f64>>,
    /// ProbeManager.get_base_points()
    pub base_points: Vec<Vec<f64>>,
    /// ProbeManager.get_substitutes(): point index, substituted points
    pub substitutes: Vec<(usize, Vec<Vec<f64>>)>,
    /// orig_config['algo'] (before _verify_algorithm)
    pub orig_algo: String,
    pub faulty: Faulty,
    pub adaptive_margin: f64,
    /// ProbeManager's ProbePointsHelper (name, speed, horizontal_move_z)
    pub probe_helper: ProbePoints,
    pub horizontal_move_z: f64,
    pub fade_start: f64,
    pub fade_end: f64,
    pub fade_target: Option<f64>,
    pub split_delta_z: f64,
    pub move_check_distance: f64,
    /// stored profiles: name -> (points, mesh params as PyVals)
    pub profiles: Vec<(String, PyVal, Vec<(String, PyVal)>)>,
    pub incompatible_profiles: Vec<String>,
}

// bed_mesh.BedMeshCalibrate._verify_algorithm
fn verify_algorithm(p: &Printer, algo: &mut String, x_count: i64, y_count: i64, pps: (i64, i64)) -> Result<()> {
    if algo != "lagrange" && algo != "bicubic" {
        return Err(Error::config(format!("bed_mesh: Unknown algorithm <{algo}>")));
    }
    let max_cnt = x_count.max(y_count);
    let min_cnt = x_count.min(y_count);
    if pps.0.max(pps.1) == 0 {
        *algo = "direct".into();
    } else if algo == "lagrange" && max_cnt > 6 {
        return Err(Error::config(format!(
            "bed_mesh: cannot exceed a probe_count of 6 when using lagrange interpolation. Configured Probe Count: {x_count}, {y_count}"
        )));
    } else if algo == "bicubic" && min_cnt < 4 {
        if max_cnt > 6 {
            return Err(Error::config(format!(
                "bed_mesh: invalid probe_count option when using bicubic interpolation.  Combination of 3 points on one axis with more than 6 on another is not permitted. Configured Probe Count: {x_count}, {y_count}"
            )));
        }
        p.log(
            crate::printer::Level::Info,
            &format!(
                "bed_mesh: bicubic interpolation with a probe_count of less than 4 points detected.  Forcing lagrange interpolation. Configured Probe Count: {x_count}, {y_count}"
            ),
        );
        *algo = "lagrange".into();
    }
    Ok(())
}

/// ProbeManager.faulty_regions: (min, max) corners
#[derive(Clone, Debug, Default)]
pub struct Faulty {
    pub regions: Vec<(Vec<f64>, Vec<f64>)>,
}

// bed_mesh.ProbeManager._init_faulty_regions
fn init_faulty_regions(config: &ConfigWrapper) -> Result<Faulty> {
    let mut regions: Vec<(Vec<f64>, Vec<f64>)> = Vec::new();
    for i in 1..100 {
        let start = config.getfloatlist(&format!("faulty_region_{i}_min")).none().count(2).val()?;
        if start.is_none() {
            break;
        }
        let start = floats(&start);
        let end = floats(&config.getfloatlist(&format!("faulty_region_{i}_max")).count(2).val()?);
        let c1: Vec<f64> = start.iter().zip(&end).map(|(s, e)| min2(*s, *e)).collect();
        let c3: Vec<f64> = start.iter().zip(&end).map(|(s, e)| max2(*s, *e)).collect();
        let c2 = vec![c1[0], c3[1]];
        let c4 = vec![c3[0], c1[1]];
        for (j, (p1, p3)) in regions.iter().enumerate() {
            let p2 = vec![p1[0], p3[1]];
            let p4 = vec![p3[0], p1[1]];
            for coord in [p1, &p2, p3, &p4] {
                if within(coord, &c1, &c3, 0.0) {
                    return Err(Error::config(format!(
                        "bed_mesh: Existing faulty_region_{} {} overlaps added faulty_region_{i} {}",
                        j + 1,
                        repr_region(p1, p3),
                        repr_region(&c1, &c3)
                    )));
                }
            }
            for coord in [&c1, &c2, &c3, &c4] {
                if within(coord, p1, p3, 0.0) {
                    return Err(Error::config(format!(
                        "bed_mesh: Added faulty_region_{i} {} overlaps existing faulty_region_{} {}",
                        repr_region(&c1, &c3),
                        j + 1,
                        repr_region(p1, p3)
                    )));
                }
            }
        }
        regions.push((c1, c3));
    }
    Ok(Faulty { regions })
}

/// What bed_mesh.ProbeManager.generate_points leaves
pub struct GeneratedPoints {
    /// get_std_path()
    pub path: Vec<Vec<f64>>,
    /// get_base_points()
    pub base_points: Vec<Vec<f64>>,
    /// get_substitutes()
    pub substitutes: Vec<(usize, Vec<Vec<f64>>)>,
}

/// bed_mesh.ProbeManager.generate_points (zero_ref_pos None: ZrefMode
/// DISABLED, as with no zero_reference_position or METHOD=manual)
#[allow(clippy::too_many_arguments)]
pub fn generate_points(
    x_cnt: i64,
    y_cnt: i64,
    mesh_min: (f64, f64),
    mesh_max: (f64, f64),
    radius: Option<f64>,
    origin: Option<&[f64]>,
    zero_ref_pos: Option<&[f64]>,
    faulty: &Faulty,
) -> std::result::Result<GeneratedPoints, String> {
    let (mut min_x, mut min_y) = mesh_min;
    let (mut max_x, mut max_y) = mesh_max;
    let mut x_dist = (max_x - min_x) / (x_cnt - 1) as f64;
    let mut y_dist = (max_y - min_y) / (y_cnt - 1) as f64;
    x_dist = (x_dist * 100.0).floor() / 100.0;
    y_dist = (y_dist * 100.0).floor() / 100.0;
    if x_dist < 1.0 || y_dist < 1.0 {
        return Err("bed_mesh: min/max points too close together".into());
    }
    if radius.is_some() {
        y_dist = x_dist;
        let new_r = (x_cnt.div_euclid(2)) as f64 * x_dist;
        min_x = -new_r;
        min_y = -new_r;
        max_x = new_r;
        max_y = new_r;
    } else {
        max_x = min_x + x_dist * (x_cnt - 1) as f64;
    }
    let _ = max_y;
    let mut pos_y = min_y;
    let mut points: Vec<Vec<f64>> = Vec::new();
    for i in 0..y_cnt {
        for j in 0..x_cnt {
            let pos_x = if i % 2 == 0 { min_x + j as f64 * x_dist } else { max_x - j as f64 * x_dist };
            match radius {
                None => points.push(vec![pos_x, pos_y]),
                Some(r) => {
                    if (pos_x * pos_x + pos_y * pos_y).sqrt() <= r {
                        let o = origin.unwrap();
                        points.push(vec![o[0] + pos_x, o[1] + pos_y]);
                    }
                }
            }
        }
        pos_y += y_dist;
    }
    // ZrefMode: DISABLED / IN_MESH / PROBE
    let zref_probe = match zero_ref_pos {
        None => false,
        Some(z) => !within(z, &[mesh_min.0, mesh_min.1], &[mesh_max.0, mesh_max.1], 0.0),
    };
    let min_pt = [min_x, min_y];
    let max_pt = [max_x, max_y];
    // _process_faulty_regions
    let mut substitutes: Vec<(usize, Vec<Vec<f64>>)> = Vec::new();
    if !faulty.regions.is_empty() {
        if zref_probe {
            let z = zero_ref_pos.unwrap();
            for (min_c, max_c) in &faulty.regions {
                if within(z, min_c, max_c, 0.0) {
                    return Err(format!(
                        "bed_mesh: Cannot probe zero reference position at ({}, {}) as it is located within a faulty region. Check the value for option 'zero_reference_position'",
                        fmt_f(z[0], 2),
                        fmt_f(z[1], 2)
                    ));
                }
            }
        }
        let mut last_y = points[0][1];
        let mut is_reversed = false;
        for (i, coord) in points.iter().enumerate() {
            if !isclose(coord[1], last_y) {
                is_reversed = !is_reversed;
            }
            last_y = coord[1];
            let mut adj: Vec<Vec<f64>> = Vec::new();
            for (min_c, max_c) in &faulty.regions {
                if within(coord, min_c, max_c, 0.00001) {
                    adj = vec![vec![min_c[0], coord[1]], vec![coord[0], min_c[1]], vec![coord[0], max_c[1]], vec![max_c[0], coord[1]]];
                    if is_reversed {
                        adj.swap(0, 3);
                    }
                    break;
                }
            }
            if adj.is_empty() {
                continue;
            }
            let mut valid = Vec::new();
            for ac in adj {
                match radius {
                    None => {
                        if within(&ac, &min_pt, &max_pt, 0.000001) {
                            valid.push(ac);
                        }
                    }
                    Some(r) => {
                        if (ac[0] * ac[0] + ac[1] * ac[1]).sqrt() <= r {
                            valid.push(ac);
                        }
                    }
                }
            }
            if valid.is_empty() {
                return Err(format!("bed_mesh: Unable to generate coordinates for faulty region at index: {i}"));
            }
            substitutes.push((i, valid));
        }
    }
    // get_std_path
    let mut path = Vec::new();
    for (idx, pt) in points.iter().enumerate() {
        match substitutes.iter().find(|(i, _)| *i == idx) {
            Some((_, subs)) => path.extend(subs.iter().cloned()),
            None => path.push(pt.clone()),
        }
    }
    if zref_probe {
        path.push(zero_ref_pos.unwrap().to_vec());
    }
    Ok(GeneratedPoints { path, base_points: points, substitutes })
}

// bed_mesh.BedMesh.__init__
fn bed_mesh_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(bed_mesh_config(p, config)?))
}

/// bed_mesh.BedMesh.__init__'s config reads, loads and registrations (the
/// typed shape kiln-host's bed_mesh runs on)
pub fn bed_mesh_config(p: &mut Printer, config: &ConfigWrapper) -> Result<BedMesh> {
    // BedMeshCalibrate.__init__
    let adaptive_margin = config.getfloat("adaptive_margin").d(0.0).f()?;
    // BedMeshCalibrate._init_mesh_config
    let mut radius = config.getfloat("mesh_radius").none().above(0.0).of()?;
    let (mut origin, x_cnt, y_cnt, mesh_min, mesh_max);
    if let Some(r) = radius {
        origin = Some(floats(&config.getfloatlist("mesh_origin").d(PyVal::Tuple(vec![0.0.into(), 0.0.into()])).count(2).val()?));
        let cnt = config.getint("round_probe_count").d(5).minval(3).i()?;
        if cnt & 1 == 0 {
            return Err(Error::config("bed_mesh: probe_count must be odd for round beds"));
        }
        let r = (r * 10.0).floor() / 10.0;
        radius = Some(r);
        x_cnt = cnt;
        y_cnt = cnt;
        mesh_min = (-r, -r);
        mesh_max = (r, r);
    } else {
        origin = None;
        (x_cnt, y_cnt) = parse_config_pair(config, "probe_count", 3, Some(3), None)?;
        let mn = floats(&config.getfloatlist("mesh_min").count(2).val()?);
        let mx = floats(&config.getfloatlist("mesh_max").count(2).val()?);
        if mx[0] <= mn[0] || mx[1] <= mn[1] {
            return Err(Error::config("bed_mesh: invalid min/max points"));
        }
        mesh_min = (mn[0], mn[1]);
        mesh_max = (mx[0], mx[1]);
    }
    let pps = parse_config_pair(config, "mesh_pps", 2, Some(0), None)?;
    let mut algo = py::lower(py::strip(&config.get("algorithm").d("lagrange").s()?));
    let orig_algo = algo.clone();
    let tension = config.getfloat("bicubic_tension").d(0.2).minval(0.0).maxval(2.0).f()?;
    verify_algorithm(p, &mut algo, x_cnt, y_cnt, pps)?;
    // ProbeManager.__init__
    let scan_overshoot = config.getfloat("scan_overshoot").d(0).minval(1.0).val()?.as_f64().unwrap_or(0.);
    let zref = config.getfloatlist("zero_reference_position").none().count(2).val()?;
    let zero_ref_pos = if zref.is_none() { None } else { Some(floats(&zref)) };
    let mut helper = probe_points_helper(p, config, Some(Vec::new()))?;
    // RapidScanHelper.__init__
    config.getfloat("speed").d(50.0).above(0.0).f()?;
    config.getfloat("horizontal_move_z").d(5.0).f()?;
    let faulty = init_faulty_regions(config)?;
    let generated = match generate_points(x_cnt, y_cnt, mesh_min, mesh_max, radius, origin.as_deref(), zero_ref_pos.as_deref(), &faulty) {
        Ok(g) => g,
        Err(e) => return Err(Error::config(e)),
    };
    helper.update_probe_points(generated.path.clone(), 3)?;
    p.lookup_object("gcode")?;
    p.register_command("BED_MESH_CALIBRATE")?;
    // BedMesh.__init__ continued
    let horizontal_move_z = config.getfloat("horizontal_move_z").d(5.0).f()?;
    let fade_start = config.getfloat("fade_start").d(1.0).f()?;
    let fade_end = config.getfloat("fade_end").d(0.0).f()?;
    let fade_target = config.getfloat("fade_target").none().of()?;
    p.lookup_object("gcode")?;
    // MoveSplitter.__init__
    let split_delta_z = config.getfloat("split_delta_z").d(0.025).minval(0.01).f()?;
    let move_check_distance = config.getfloat("move_check_distance").d(5.0).minval(3.0).f()?;
    // ProfileManager.__init__
    p.lookup_object("gcode")?;
    let name = config.get_name().to_string();
    let mut profiles = Vec::new();
    let mut incompatible_profiles = Vec::new();
    for profile in config.get_prefix_sections(&name) {
        if profile.get_name() == name {
            continue;
        }
        let pname = profile.get_name().split_once(' ').map(|(_, b)| b.to_string()).unwrap_or_default();
        let version = profile.getint("version").d(0).i()?;
        if version != PROFILE_VERSION {
            incompatible_profiles.push(pname);
            continue;
        }
        let zvals = profile.getlists("points").seps(&[",", "\n"]).parser(ListParser::Float).val()?;
        let mut params = Vec::new();
        for (key, t) in PROFILE_OPTIONS {
            let v = match t {
                'i' => profile.getint(key).val()?,
                'f' => profile.getfloat(key).val()?,
                _ => profile.get(key).val()?,
            };
            params.push((key.to_string(), v));
        }
        profiles.push((pname, zvals, params));
    }
    p.register_command("BED_MESH_PROFILE")?;
    p.register_command("BED_MESH_OUTPUT")?;
    p.register_command("BED_MESH_MAP")?;
    p.register_command("BED_MESH_CLEAR")?;
    p.register_command("BED_MESH_OFFSET")?;
    p.lookup_object("webhooks")?;
    p.register_endpoint("bed_mesh/dump_mesh")?;
    p.load_object(config, "gcode_move")?;
    super::motion::set_move_transform(p, "bed_mesh", false)?;
    Ok(BedMesh {
        scan_overshoot,
        x_count: x_cnt,
        y_count: y_cnt,
        mesh_min,
        mesh_max,
        radius,
        origin: origin.take(),
        mesh_pps: pps,
        algo,
        tension,
        zero_ref_pos,
        probe_points: helper.probe_points.clone(),
        base_points: generated.base_points,
        substitutes: generated.substitutes,
        orig_algo,
        faulty,
        adaptive_margin,
        probe_helper: helper,
        horizontal_move_z,
        fade_start,
        fade_end,
        fade_target,
        split_delta_z,
        move_check_distance,
        profiles,
        incompatible_profiles,
    })
}

// ----------------------------------------------------------------------
// resonance_tester.py
// ----------------------------------------------------------------------

/// resonance_tester.ResonanceTester
pub struct ResonanceTester {
    pub move_speed: f64,
    pub accel_chip_names: Vec<(String, String)>,
    pub max_smoothing: Option<f64>,
    pub probe_points: Vec<Vec<f64>>,
    pub generator: SweepingConfig,
}

/// resonance_tester.SweepingVibrationsTestGenerator's config (with its
/// VibrationPulseTestGenerator's)
#[derive(Clone, Debug)]
pub struct SweepingConfig {
    pub min_freq: f64,
    pub max_freq: f64,
    pub max_freq_z: f64,
    pub accel_per_hz: f64,
    pub accel_per_hz_z: f64,
    pub hz_per_sec: f64,
    pub sweeping_accel: f64,
    pub sweeping_accel_z: f64,
    pub sweeping_period: f64,
}

/// An object with start_internal_client that only kiln-host's runtime
/// knows (the oracle's test accelerometer [edge_v], stage 7 V)
pub struct OtherAccelerometer;

// resonance_tester.ResonanceTester.__init__ (with
// SweepingVibrationsTestGenerator, VibrationPulseTestGenerator)
pub fn resonance_tester_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let move_speed = config.getfloat("move_speed").d(50.0).above(0.0).f()?;
    let min_freq = config.getfloat("min_freq").d(5.0).minval(1.0).f()?;
    let max_freq = config.getfloat("max_freq").d(135.0).minval(min_freq).maxval(300.0).f()?;
    let max_freq_z = config.getfloat("max_freq_z").d(100.0).minval(min_freq).maxval(300.0).f()?;
    let accel_per_hz = config.getfloat("accel_per_hz").d(60.0).above(0.0).f()?;
    let accel_per_hz_z = config.getfloat("accel_per_hz_z").d(15.0).above(0.0).f()?;
    let hz_per_sec = config.getfloat("hz_per_sec").d(1.0).minval(0.1).maxval(2.0).f()?;
    let sweeping_accel = config.getfloat("sweeping_accel").d(400.0).above(0.0).f()?;
    let sweeping_accel_z = config.getfloat("sweeping_accel_z").d(50.0).above(0.0).f()?;
    let sweeping_period = config.getfloat("sweeping_period").d(1.2).minval(0.0).f()?;
    let generator = SweepingConfig {
        min_freq,
        max_freq,
        max_freq_z,
        accel_per_hz,
        accel_per_hz_z,
        hz_per_sec,
        sweeping_accel,
        sweeping_accel_z,
        sweeping_period,
    };
    // ResonanceTestExecutor
    p.lookup_object("gcode")?;
    let names: Vec<(&str, String)> = if !config.get("accel_chip_x").none().val()?.truthy() {
        vec![
            ("xy", py::strip(&config.get("accel_chip").s()?).to_string()),
            ("z", py::strip(&config.get("accel_chip_z").d("").s()?).to_string()),
        ]
    } else {
        vec![
            ("x", py::strip(&config.get("accel_chip_x").s()?).to_string()),
            ("y", py::strip(&config.get("accel_chip_y").s()?).to_string()),
            ("z", py::strip(&config.get("accel_chip_z").d("").s()?).to_string()),
        ]
    };
    // group axes by chip name (sorted by name, as itertools.groupby)
    let mut sorted = names.clone();
    kiln_py::sort_by(&mut sorted, |a, b| a.1.cmp(&b.1));
    let mut accel_chip_names: Vec<(String, String)> = Vec::new();
    for (axis, chip) in sorted {
        match accel_chip_names.last_mut() {
            Some((axes, c)) if *c == chip => axes.push_str(axis),
            _ => accel_chip_names.push((axis.to_string(), chip)),
        }
    }
    for (axes, _) in accel_chip_names.iter_mut() {
        let mut v: Vec<char> = axes.chars().collect();
        kiln_py::sort(&mut v);
        *axes = v.into_iter().collect();
    }
    let max_smoothing = config.getfloat("max_smoothing").none().minval(0.05).of()?;
    let pp = config.getlists("probe_points").seps(&[",", "\n"]).parser(ListParser::Float).count(3).val()?;
    p.lookup_object("gcode")?;
    p.register_command("MEASURE_AXES_NOISE")?;
    p.register_command("TEST_RESONANCES")?;
    p.register_command("SHAPER_CALIBRATE")?;
    crate::connect_checks::resonance_tester_connect(p, accel_chip_names.clone());
    Ok(Rc::new(ResonanceTester { move_speed, accel_chip_names, max_smoothing, probe_points: float_rows(&pp), generator }))
}

// ----------------------------------------------------------------------
// lis2dw.py, adxl345.py helpers, bus.py
// ----------------------------------------------------------------------

// adxl345.AccelCommandHelper.register_commands
fn accel_register_commands(p: &mut Printer, name: PyVal) -> Result<()> {
    p.lookup_object("gcode")?;
    for cmd in ["ACCELEROMETER_MEASURE", "ACCELEROMETER_QUERY", "ACCELEROMETER_DEBUG_READ", "ACCELEROMETER_DEBUG_WRITE"] {
        p.register_mux_command(cmd, "CHIP", name.clone())?;
    }
    Ok(())
}

// adxl345.AccelCommandHelper.__init__
pub fn accel_command_helper(p: &mut Printer, config: &ConfigWrapper) -> Result<()> {
    let full = config.get_name().to_string();
    let parts = split_ws(&full);
    let base_name = parts[0];
    let name = *parts.last().unwrap();
    if let Err(e) = accel_register_commands(p, name.into()) {
        if e.kind == crate::ErrorKind::Config {
            return Err(Error::config(format!("Accelerometer with name '{name}' already defined")));
        }
        return Err(e);
    }
    if parts.len() == 1
        && let Err(e) = accel_register_commands(p, PyVal::None)
    {
        if e.kind == crate::ErrorKind::Config {
            return Err(Error::config(format!(
                "Default accelerometer already defined; section '{base_name}' must include an additional name, e.g. '{base_name} second_accelerometer'"
            )));
        }
        return Err(e);
    }
    Ok(())
}

// adxl345.read_axes_map: indexes and signs
pub fn read_axes_map(config: &ConfigWrapper) -> Result<Vec<(usize, f64)>> {
    let v = config.getlist("axes_map").d(PyVal::Tuple(vec!["x".into(), "y".into(), "z".into()])).count(3).val()?;
    let am = |a: &str| match a {
        "x" => Some((0, 1.0)),
        "y" => Some((1, 1.0)),
        "z" => Some((2, 1.0)),
        "-x" => Some((0, -1.0)),
        "-y" => Some((1, -1.0)),
        "-z" => Some((2, -1.0)),
        _ => None,
    };
    let items: Vec<String> = v.items().unwrap_or(&[]).iter().map(|x| x.py_str()).collect();
    if items.iter().any(|a| am(a).is_none()) {
        return Err(Error::config("Invalid axes_map parameter"));
    }
    Ok(items.iter().map(|a| am(py::strip(a)).unwrap()).collect())
}

/// bus.MCU_SPI / MCU_I2C as far as the config goes
#[derive(Clone, Debug)]
pub struct BusConfig {
    pub chip_name: String,
    pub pin: Option<String>,
    pub speed: i64,
    pub bus: Option<String>,
    pub sw_pins: Option<Vec<String>>,
    pub addr: Option<i64>,
}

fn same_chip(a: &PinParams, b: &PinParams) -> bool {
    std::ptr::addr_eq(Rc::as_ptr(&a.chip), Rc::as_ptr(&b.chip))
}

// bus.MCU_SPI_from_config
pub fn mcu_spi_from_config(p: &mut Printer, config: &ConfigWrapper, pin_option: &str, default_speed: i64, share_type: Option<&str>) -> Result<BusConfig> {
    p.lookup_object("pins")?;
    let cs_pin = config.get(pin_option).s()?;
    let cs = p.lookup_pin(&cs_pin, false, false, share_type)?;
    let mut pin = Some(cs.pin.clone());
    if cs.pin == "None" {
        let pins = p.pins()?;
        pins.borrow_mut().reset_pin_sharing(&p.shared, &cs.chip_name, &cs.pin);
        pin = None;
    }
    let speed = config.getint("spi_speed").d(default_speed).minval(100000).i()?;
    let (bus, sw_pins);
    if !config.get("spi_software_sclk_pin").none().val()?.is_none() {
        let mut params = Vec::new();
        for name in ["miso", "mosi", "sclk"] {
            let opt = format!("spi_software_{name}_pin");
            let desc = config.get(&opt).s()?;
            params.push(p.lookup_pin(&desc, false, false, Some(&opt))?);
        }
        for pp in &params {
            if !same_chip(pp, &cs) {
                return Err(Error::pins(format!("{}: spi pins must be on same mcu", config.get_name())));
            }
        }
        sw_pins = Some(params.iter().map(|x| x.pin.clone()).collect());
        bus = None;
    } else {
        bus = config.get("spi_bus").none().os()?;
        sw_pins = None;
    }
    // bus.MCU_SPI.__init__
    if let Some(cs_pin) = &pin {
        crate::connect_checks::add_config_cmd(&*cs.chip, format!("config_spi pin={cs_pin}"));
    }
    crate::connect_checks::register_config_callback(&*cs.chip, crate::connect_checks::Callback::Spi { bus: bus.clone(), sw_pins: sw_pins.clone() });
    Ok(BusConfig { chip_name: cs.chip_name, pin, speed, bus, sw_pins, addr: None })
}

// bus.MCU_I2C_from_config
pub fn mcu_i2c_from_config(p: &mut Printer, config: &ConfigWrapper, default_addr: Option<i64>, default_speed: i64) -> Result<BusConfig> {
    let mcu_name = config.get("i2c_mcu").d("mcu").s()?;
    let i2c_mcu = core::get_printer_mcu(p, &mcu_name)?;
    let speed = config.getint("i2c_speed").d(default_speed).minval(100000).i()?;
    let addr = match default_addr {
        None => config.getint("i2c_address").minval(0).maxval(127).i()?,
        Some(d) => config.getint("i2c_address").d(d).minval(0).maxval(127).i()?,
    };
    p.lookup_object("pins")?;
    let (bus, sw_pins);
    if !config.get("i2c_software_scl_pin").none().val()?.is_none() {
        let mut params = Vec::new();
        for name in ["scl", "sda"] {
            let opt = format!("i2c_software_{name}_pin");
            let desc = config.get(&opt).s()?;
            params.push(p.lookup_pin(&desc, false, false, Some(&opt))?);
        }
        let mcu_ptr = Rc::as_ptr(&i2c_mcu) as *const ();
        for pp in &params {
            if !std::ptr::addr_eq(Rc::as_ptr(&pp.chip), mcu_ptr) {
                return Err(Error::pins(format!("{}: i2c pins must be on same mcu", config.get_name())));
            }
        }
        sw_pins = Some(params.iter().map(|x| x.pin.clone()).collect());
        bus = None;
    } else {
        bus = config.get("i2c_bus").none().os()?;
        sw_pins = None;
    }
    // bus.MCU_I2C.__init__
    i2c_mcu.cfg.borrow_mut().register_config_callback(crate::connect_checks::Callback::I2c { bus: bus.clone(), sw_pins: sw_pins.clone() });
    Ok(BusConfig { chip_name: i2c_mcu.name.clone(), pin: None, speed, bus, sw_pins, addr: Some(addr) })
}

/// lis2dw.LIS2DW
pub struct Lis2dw {
    pub name: String,
    pub axes_map: Vec<(usize, f64)>,
    pub bus: BusConfig,
}

// lis2dw.LIS2DW.__init__ (load_config and load_config_prefix, LIS2DW type)
pub fn lis2dw_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    accel_command_helper(p, config)?;
    let axes_map = read_axes_map(config)?;
    let spi = !config.get("cs_pin").none().val()?.is_none();
    let bus = if spi {
        mcu_spi_from_config(p, config, "cs_pin", 5000000, None)?
    } else {
        mcu_i2c_from_config(p, config, Some(0x19), 400000)?
    };
    let name = split_ws(config.get_name()).last().unwrap().to_string();
    p.register_mux_endpoint("lis2dw/dump_lis2dw", "sensor", name.as_str())?;
    Ok(Rc::new(Lis2dw { name, axes_map, bus }))
}

// mpu9250.MPU9250.__init__ / icm20948.ICM20948.__init__: (rate's default
// and the one rate allowed, the dump endpoint)
fn mpu_load_config(p: &mut Printer, config: &ConfigWrapper, rate: i64, endpoint: &str) -> Result<Object> {
    accel_command_helper(p, config)?;
    let axes_map = read_axes_map(config)?;
    let data_rate = config.getint("rate").d(rate).i()?;
    if data_rate != rate {
        return Err(Error::config(format!("Invalid rate parameter: {data_rate}")));
    }
    let bus = mcu_i2c_from_config(p, config, Some(0x68), 400000)?;
    let name = split_ws(config.get_name()).last().unwrap().to_string();
    p.register_mux_endpoint(endpoint, "sensor", name.as_str())?;
    Ok(Rc::new(Lis2dw { name, axes_map, bus }))
}

pub fn mpu9250_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    mpu_load_config(p, config, 4000, "mpu9250/dump_mpu9250")
}

pub fn icm20948_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    mpu_load_config(p, config, 4500, "icm20948/dump_icm20948")
}

// bmi160.BMI160.__init__
pub fn bmi160_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    accel_command_helper(p, config)?;
    let axes_map = read_axes_map(config)?;
    let spi = !config.get("cs_pin").none().val()?.is_none();
    let bus = if spi {
        mcu_spi_from_config(p, config, "cs_pin", 1000000, None)?
    } else {
        mcu_i2c_from_config(p, config, Some(0x69), 400000)?
    };
    let name = split_ws(config.get_name()).last().unwrap().to_string();
    p.register_mux_endpoint("bmi160/dump_bmi160", "sensor", name.as_str())?;
    Ok(Rc::new(Lis2dw { name, axes_map, bus }))
}

// ----------------------------------------------------------------------
// tuning_tower.py, garbage_collection.py, statistics.py, print_stats.py
// ----------------------------------------------------------------------

/// A module whose config shape is commands and event handlers only
pub struct Plain(pub &'static str);

// tuning_tower.TuningTower.__init__ (kiln-host adds its runtime state)
pub fn tuning_tower_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.load_object(config, "gcode_move")?;
    p.lookup_object("gcode")?;
    p.register_command("TUNING_TOWER")?;
    Ok(Rc::new(Plain("tuning_tower")))
}

// garbage_collection.GarbageCollection.__init__
fn garbage_collection_load_config(_p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(Plain("garbage_collection")))
}

// probe_accuracy.ProbeAccuracy.__init__ (Klipper v0.14)
fn probe_accuracy_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    p.register_command("PROBE_ACCURACY")?;
    Ok(Rc::new(Plain("probe_accuracy")))
}

// statistics.load_config (PrinterSysStats, PrinterStats)
fn statistics_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    p.add_object("system_stats", Rc::new(Plain("system_stats")))?;
    Ok(Rc::new(Plain("statistics")))
}

// print_stats.PrintStats.__init__
fn print_stats_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.load_object(config, "gcode_move")?;
    p.lookup_object("gcode")?;
    p.register_command("SET_PRINT_STATS_INFO")?;
    Ok(Rc::new(Plain("print_stats")))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mesh_points() {
        let none = Faulty { regions: Vec::new() };
        let path = generate_points(3, 3, (0.0, 0.0), (200.0, 200.0), None, None, None, &none).unwrap().path;
        assert_eq!(path.len(), 9);
        assert_eq!(path[3], vec![200.0, 100.0]);
        let zref = [250.0, 250.0];
        let path = generate_points(3, 3, (0.0, 0.0), (200.0, 200.0), None, None, Some(&zref), &none).unwrap().path;
        assert_eq!(path.len(), 10);
        let f = Faulty { regions: vec![(vec![90.0, 90.0], vec![110.0, 110.0])] };
        let path = generate_points(3, 3, (0.0, 0.0), (200.0, 200.0), None, None, None, &f).unwrap().path;
        assert_eq!(path.len(), 12);
        assert_eq!(
            generate_points(3, 3, (0.0, 0.0), (1.0, 200.0), None, None, None, &none).err().unwrap(),
            "bed_mesh: min/max points too close together"
        );
        let round = generate_points(5, 5, (-100.0, -100.0), (100.0, 100.0), Some(100.0), Some(&[0.0, 0.0]), None, &none).unwrap().path;
        assert_eq!(round.len(), 13);
    }

    #[test]
    fn region_repr() {
        assert_eq!(repr_region(&[50.0, 50.0], &[100.0, 100.5]), "[[50.0, 50.0], [100.0, 100.5]]");
    }
}
