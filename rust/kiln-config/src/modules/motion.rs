//! Config shapes of toolhead.py (ToolHead, ToolHeadCommandHelper, the
//! kinematics, kinematics/extruder.py), stepper.py (motion_stepper.rs),
//! stepper_enable, force_move, manual_stepper, motion_queuing,
//! motion_report, homing, gcode_move, homing_override, query_endstops,
//! tmc2209 (motion_tmc.rs), input_shaper.

use super::motion_stepper::{McuStepper, PrinterRail, endstop_add_stepper, is_plain_error, lookup_multi_rail, lookup_rail, printer_stepper};
use super::{lc, lcp};
use crate::configfile::ConfigWrapper;
use crate::error::{Error, Result};
use crate::printer::{Object, Printer, Registry};
use kiln_motion::py::pow2;
use std::cell::RefCell;
use std::rc::Rc;

pub use super::motion_stepper::{ForceMove, VirtualEndstop};

pub fn register(r: &mut Registry) {
    r.after_sections.push(("toolhead", toolhead_add_printer_objects));
    r.register("motion_queuing", lc(motion_queuing_load_config));
    r.register("stepper_enable", lc(stepper_enable_load_config));
    r.register("force_move", lc(force_move_load_config));
    r.register("motion_report", lc(motion_report_load_config));
    r.register("query_endstops", lc(query_endstops_load_config));
    r.register("homing", lc(homing_load_config));
    r.register("gcode_move", lc(gcode_move_load_config));
    r.register("homing_override", lc(homing_override_load_config));
    r.register("manual_stepper", lcp(manual_stepper_load_config_prefix));
    r.register("tmc2209", lcp(super::motion_tmc::tmc2209_load_config_prefix));
    // batch hw
    r.register("tmc2208", lcp(super::motion_tmc::tmc2208_load_config_prefix));
    r.register("input_shaper", lc(input_shaper_load_config));
}

/// extras/motion_queuing.PrinterMotionQueuing
pub struct PrinterMotionQueuing;

// motion_queuing.load_config
fn motion_queuing_load_config(_p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(PrinterMotionQueuing))
}

/// extras/stepper_enable.PrinterStepperEnable
pub struct PrinterStepperEnable;

// stepper_enable.PrinterStepperEnable.__init__
fn stepper_enable_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    p.register_command("M18")?;
    p.register_command("M84")?;
    Ok(Rc::new(PrinterStepperEnable))
}

// force_move.ForceMove.__init__
pub fn force_move_config(p: &mut Printer, config: &ConfigWrapper) -> Result<ForceMove> {
    p.load_object(config, "motion_queuing")?;
    let enable_force_move = config.getboolean("enable_force_move").d(false).b()?;
    if enable_force_move {
        p.register_command("SET_KINEMATIC_POSITION")?;
    }
    Ok(ForceMove { enable_force_move })
}

fn force_move_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(force_move_config(p, config)?))
}

/// extras/motion_report.PrinterMotionReport
pub struct PrinterMotionReport;

// motion_report.PrinterMotionReport.__init__
fn motion_report_load_config(_p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(PrinterMotionReport))
}

/// extras/query_endstops.QueryEndstops
pub struct QueryEndstops;

// query_endstops.QueryEndstops.__init__
fn query_endstops_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    p.register_endpoint("query_endstops/status")?;
    p.register_command("QUERY_ENDSTOPS")?;
    p.register_command("M119")?;
    Ok(Rc::new(QueryEndstops))
}

/// extras/homing.PrinterHoming
pub struct PrinterHoming;

// homing.PrinterHoming.__init__
fn homing_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    p.register_command("G28")?;
    Ok(Rc::new(PrinterHoming))
}

/// extras/gcode_move.GCodeMove
pub struct GCodeMove {
    /// the module that set_move_transform installed
    pub move_transform: RefCell<Option<String>>,
}

// gcode_move.GCodeMove.__init__
fn gcode_move_load_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    for cmd in [
        "G1", "G20", "G21", "M82", "M83", "G90", "G91", "G92", "M220", "M221", "SET_GCODE_OFFSET", "SAVE_GCODE_STATE",
        "RESTORE_GCODE_STATE", "G0",
    ] {
        p.register_command(cmd)?;
    }
    p.register_command_not_ready("M114")?;
    p.register_command_not_ready("GET_POSITION")?;
    Ok(Rc::new(GCodeMove { move_transform: RefCell::new(None) }))
}

/// gcode_move.GCodeMove.set_move_transform(transform, force): `name`
/// stands for the transform object; the caller has loaded gcode_move.
pub fn set_move_transform(p: &mut Printer, name: &str, force: bool) -> Result<()> {
    let gm = p.lookup::<GCodeMove>("gcode_move")?;
    if gm.move_transform.borrow().is_some() && !force {
        return Err(Error::config("G-Code move transform already specified"));
    }
    let old = gm.move_transform.replace(Some(name.to_string()));
    if old.is_none() {
        p.lookup_object_opt("toolhead");
    }
    Ok(())
}

/// extras/homing_override.HomingOverride
pub struct HomingOverride {
    pub start_pos: Vec<Option<f64>>,
    pub axes: String,
    pub template: super::gcode_macro::Template,
}

// homing_override.HomingOverride.__init__
fn homing_override_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let mut start_pos = Vec::new();
    for a in ["x", "y", "z"] {
        start_pos.push(config.getfloat(&format!("set_position_{a}")).none().of()?);
    }
    let axes = config.get("axes").d("XYZ").s()?.to_uppercase();
    p.load_object(config, "gcode_macro")?;
    let template = super::gcode_macro::load_template(p, config, "gcode", None)?;
    p.load_object(config, "homing")?;
    p.lookup_object("gcode")?;
    p.unregister_command("G28")?;
    p.register_command("G28")?;
    Ok(Rc::new(HomingOverride { start_pos, axes, template }))
}

/// extras/manual_stepper.ManualStepper
pub struct ManualStepper {
    pub name: String,
    pub can_home: bool,
    pub rail: Option<PrinterRail>,
    pub steppers: Vec<Rc<McuStepper>>,
    pub velocity: f64,
    pub accel: f64,
    pub pos_min: Option<f64>,
    pub pos_max: Option<f64>,
}

fn manual_stepper_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(manual_stepper_config(p, config)?))
}

// manual_stepper.ManualStepper.__init__
pub fn manual_stepper_config(p: &mut Printer, config: &ConfigWrapper) -> Result<ManualStepper> {
    let name = config.get_name().to_string();
    let (can_home, rail, steppers) = if config.get("endstop_pin").none().os()?.is_some() {
        let rail = lookup_rail(p, config, false, Some(0.0), false)?;
        let s = rail.steppers.clone();
        (true, Some(rail), s)
    } else {
        let s = printer_stepper(p, config, false)?;
        (false, None, vec![s])
    };
    let velocity = config.getfloat("velocity").d(5.0).above(0.0).f()?;
    let accel = config.getfloat("accel").d(0.0).minval(0.0).f()?;
    let pos_min = config.getfloat("position_min").none().of()?;
    let pos_max = config.getfloat("position_max").none().of()?;
    p.load_object(config, "motion_queuing")?;
    let stepper_name = name.split(crate::py::isspace).filter(|s| !s.is_empty()).nth(1).unwrap_or("").to_string();
    p.lookup_object("gcode")?;
    p.register_mux_command("MANUAL_STEPPER", "STEPPER", stepper_name.as_str())?;
    Ok(ManualStepper { name, can_home, rail, steppers, velocity, accel, pos_min, pos_max })
}

/// shaper_defs.INPUT_SHAPERS: (name, max_damping_ratio)
const INPUT_SHAPERS: &[(&str, f64)] =
    &[("zv", 0.99), ("mzv", 0.99), ("zvd", 0.99), ("ei", 0.4), ("2hump_ei", 0.3), ("3hump_ei", 0.2)];

/// `(\w+)\s*\((.*)\)$` on a shaper name: (name, args)
fn shaper_name_args(s: &str) -> (String, Option<String>) {
    let w: String = s.chars().take_while(|c| c.is_alphanumeric() || *c == '_').collect();
    if !w.is_empty() {
        let rest = s[w.len()..].trim_start_matches(crate::py::isspace);
        if let Some(inner) = rest.strip_prefix('(')
            && let Some(args) = inner.strip_suffix(')')
        {
            return (w, Some(args.to_string()));
        }
    }
    (s.to_string(), None)
}

/// input_shaper.InputShaperParams (one axis)
pub struct InputShaperParams {
    pub axis: String,
    pub shaper_type: String,
    pub damping_ratio: f64,
    pub shaper_freq: f64,
}

// input_shaper.InputShaperParams.__init__
fn input_shaper_params(config: &ConfigWrapper, axis: &str) -> Result<InputShaperParams> {
    let shaper_type = config.get("shaper_type").d("mzv").s()?;
    let shaper_type = config.get(&format!("shaper_type_{axis}")).d(shaper_type).s()?;
    // shaper_defs.get_shaper_cfg
    let (name, args) = shaper_name_args(&shaper_type);
    let Some((_, max_dr)) = INPUT_SHAPERS.iter().find(|(n, _)| *n == name) else {
        return Err(Error::config(format!("Unsupported shaper type: {shaper_type}")));
    };
    let damping_ratio = config.getfloat(&format!("damping_ratio_{axis}")).d(0.1).minval(0.0).maxval(*max_dr).f()?;
    let shaper_freq = config.getfloat(&format!("shaper_freq_{axis}")).d(0.0).minval(0.0).f()?;
    // get_shaper(error=config.error): parameters in the name ("mzv(...)")
    // can fail in shaper_defs.init_shaper; not ported
    if shaper_freq != 0.0 && args.is_some_and(|a| !a.is_empty()) {
        return Err(Error::not_ported("input_shaper shaper parameters"));
    }
    Ok(InputShaperParams { axis: axis.to_string(), shaper_type, damping_ratio, shaper_freq })
}

/// extras/input_shaper.InputShaper
pub struct InputShaper {
    pub shapers: Vec<InputShaperParams>,
}

// input_shaper.InputShaper.__init__
pub fn input_shaper_config(p: &mut Printer, config: &ConfigWrapper) -> Result<InputShaper> {
    let mut shapers = Vec::new();
    for a in ["x", "y", "z"] {
        shapers.push(input_shaper_params(config, a)?);
    }
    p.register_command("SET_INPUT_SHAPER")?;
    Ok(InputShaper { shapers })
}

fn input_shaper_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(input_shaper_config(p, config)?))
}

/// toolhead.ToolHead
pub struct ToolHead {
    pub max_velocity: f64,
    pub max_accel: f64,
    pub min_cruise_ratio: f64,
    pub square_corner_velocity: f64,
    pub kin_name: String,
    pub kin: Kinematics,
}

/// The kinematics' config results
pub struct Kinematics {
    pub rails: Vec<PrinterRail>,
    pub max_z_velocity: f64,
    pub max_z_accel: f64,
}

/// kinematics/*.py that exist in klippy (load_kinematics or not)
const KLIPPY_KINEMATICS: &[&str] = &[
    "cartesian", "corexy", "corexz", "delta", "deltesian", "extruder", "generic_cartesian", "hybrid_corexy",
    "hybrid_corexz", "idex_modes", "kinematic_stepper", "none", "polar", "rotary_delta", "winch",
];

// kinematics/corexy.py CoreXYKinematics.__init__ and corexz.py's
// CoreXZKinematics (`pair` is the two rails sharing endstops)
fn core_kinematics(p: &mut Printer, config: &ConfigWrapper, th: &(f64, f64), pair: (usize, usize)) -> Result<Kinematics> {
    let mut rails = Vec::new();
    for n in ["x", "y", "z"] {
        rails.push(lookup_multi_rail(p, &config.getsection(&format!("stepper_{n}")), true, None, false)?);
    }
    let (a, b) = pair;
    for s in rails[b].steppers.clone() {
        let e = rails[a].endstops[0].0.clone();
        endstop_add_stepper(p, &e, &s)?;
    }
    for s in rails[a].steppers.clone() {
        let e = rails[b].endstops[0].0.clone();
        endstop_add_stepper(p, &e, &s)?;
    }
    max_z_limits(config, th, rails)
}

fn max_z_limits(config: &ConfigWrapper, th: &(f64, f64), rails: Vec<PrinterRail>) -> Result<Kinematics> {
    let (max_velocity, max_accel) = *th;
    let max_z_velocity = config.getfloat("max_z_velocity").d(max_velocity).above(0.0).maxval(max_velocity).f()?;
    let max_z_accel = config.getfloat("max_z_accel").d(max_accel).above(0.0).maxval(max_accel).f()?;
    Ok(Kinematics { rails, max_z_velocity, max_z_accel })
}

// kinematics/cartesian.py CartKinematics.__init__
fn cartesian_kinematics(p: &mut Printer, config: &ConfigWrapper, th: &(f64, f64)) -> Result<Kinematics> {
    let mut rails = Vec::new();
    for n in ["x", "y", "z"] {
        rails.push(lookup_multi_rail(p, &config.getsection(&format!("stepper_{n}")), true, None, false)?);
    }
    if config.has_section("dual_carriage") {
        return Err(Error::not_ported("cartesian dual_carriage (idex_modes)"));
    }
    max_z_limits(config, th, rails)
}

/// generic_cartesian.VALID_AXES
const VALID_AXES: [&str; 3] = ["x", "y", "z"];

// kinematics/kinematic_stepper.parse_carriages_string(carriages_str,
// printer_carriages, parse_error): the coefficients and the carriages
// referenced (indexes into `names`, whose axes are `axes`)
pub fn parse_carriages_string(carriages_str: &str, names: &[String], axes: &[usize]) -> Result<([f64; 3], Vec<usize>)> {
    let b = carriages_str.as_bytes();
    let mut nxt = 0usize;
    let mut coeffs = [0.0f64; 3];
    let mut ref_carriages = Vec::new();
    while nxt < carriages_str.len() {
        // pat.search(carriages_str, nxt+1): the next '+' or '-'
        let end = (nxt + 1..b.len()).find(|&k| b[k] == b'+' || b[k] == b'-').unwrap_or(b.len());
        let term = crate::py::strip(&carriages_str[nxt..end]).to_string();
        let mut term_lst: Vec<String> = term.split('*').map(str::to_string).collect();
        if term_lst.len() != 1 && term_lst.len() != 2 {
            return Err(Error::config(format!("Invalid term '{term}' in '{carriages_str}'")));
        }
        let coeff;
        if term_lst.len() == 2 {
            coeff = crate::py::parse_float(&term_lst[0]).map_err(|_| Error::config(format!("Invalid float '{}'", term_lst[0])))?;
        } else {
            coeff = if term_lst[0].starts_with('-') { -1. } else { 1. };
            if term_lst[0].starts_with('-') || term_lst[0].starts_with('+') {
                term_lst[0] = term_lst[0][1..].to_string();
            }
        }
        let c = term_lst.last().unwrap();
        let Some(k) = names.iter().position(|n| n == c) else {
            return Err(Error::config(format!("Invalid '{c}' carriage referenced in '{carriages_str}'")));
        };
        let j = axes[k];
        if coeffs[j] != 0. {
            return Err(Error::config(format!("Axis '{}' was referenced multiple times by carriages in '{carriages_str}'", VALID_AXES[j])));
        }
        coeffs[j] = coeff;
        ref_carriages.push(k);
        nxt = end;
    }
    Ok((coeffs, ref_carriages))
}

// mathutil.gaussian_solve(a, [[]] * len(a)): whether it is None (a pivot
// below 1e-10); the right-hand sides are empty
fn gaussian_singular(a: &[Vec<f64>]) -> bool {
    let mut m: Vec<Vec<f64>> = a.to_vec();
    let rows_m = m.len();
    for i in (0..rows_m).rev() {
        // Find a pivot and swap the corresponding rows
        let abs_col: Vec<f64> = m[..i + 1].iter().map(|m_j| m_j[i].abs()).collect();
        let mx = kiln_motion::py::max_of(&abs_col);
        let j = abs_col.iter().position(|&v| v == mx).unwrap_or(0);
        if i != j {
            m.swap(i, j);
        }
        // Scale the i-th row (and drop last column)
        let m_i = m[i].clone();
        if m_i[i].abs() < 1e-10 {
            return true;
        }
        let recipr = 1. / m_i[i];
        let m_i: Vec<f64> = m_i[..i].iter().map(|v| v * recipr).collect();
        m[i] = m_i.clone();
        // Zero-out the last column in rows prior to i, and remove last column
        for j in 0..i {
            let c = m[j][i];
            m[j] = m[j].iter().zip(&m_i).map(|(m_j_k, m_i_k)| m_j_k - c * m_i_k).collect();
        }
    }
    false
}

// kinematics/generic_cartesian.GenericCartesianKinematics.__init__ (its
// config: carriages, kinematic steppers and the checks; no
// dual_carriage or extra_carriage, which need a second carriage or
// endstop the AD5X has not)
fn generic_cartesian_kinematics(p: &mut Printer, config: &ConfigWrapper, th: &(f64, f64)) -> Result<Kinematics> {
    // _load_kinematics
    let mut rails: Vec<PrinterRail> = Vec::new();
    let mut axes: Vec<usize> = Vec::new();
    for mcconfig in config.get_prefix_sections("carriage ") {
        // MainCarriage.__init__
        let rail = PrinterRail::new(p, &mcconfig, true, None, false)?;
        let carriage_name = rail.get_name(true);
        let choices = || crate::configfile::Choices::List(VALID_AXES.iter().map(|&a| a.into()).collect());
        let axis_name = if VALID_AXES.contains(&carriage_name.as_str()) {
            mcconfig.getchoice("axis", choices()).d(carriage_name.as_str()).s()?
        } else {
            mcconfig.getchoice("axis", choices()).s()?
        };
        axes.push(VALID_AXES.iter().position(|&a| a == axis_name).unwrap_or(0));
        rails.push(rail);
    }
    for (axis, axis_name) in VALID_AXES.iter().enumerate() {
        let dups: Vec<String> = rails.iter().zip(&axes).filter(|(_, a)| **a == axis).map(|(r, _)| r.get_name(true)).collect();
        if dups.len() > 1 {
            return Err(Error::config(format!("Axis '{axis_name}' is set for multiple primary carriages ({})", dups.join(", "))));
        } else if dups.is_empty() {
            return Err(Error::config(format!("No carriage defined for axis '{axis_name}'")));
        }
    }
    if !config.get_prefix_sections("dual_carriage ").is_empty() {
        return Err(Error::not_ported("generic_cartesian dual_carriage (idex_modes)"));
    }
    let names: Vec<String> = rails.iter().map(|r| r.get_name(true)).collect();
    for (k, name) in names.iter().enumerate() {
        if names[..k].contains(name) {
            return Err(Error::config(format!("Redefinition of carriage {name}")));
        }
    }
    if !config.get_prefix_sections("extra_carriage ").is_empty() {
        return Err(Error::not_ported("generic_cartesian extra_carriage"));
    }
    // _load_steppers: KinematicStepper of each [stepper NAME]
    let mut kin_coeffs: Vec<[f64; 3]> = Vec::new();
    let mut referenced = vec![false; names.len()];
    for c in config.get_prefix_sections("stepper ") {
        let stepper = printer_stepper(p, &c, false)?;
        let cs = c.get("carriages").s()?;
        let (coeffs, carriages) = parse_carriages_string(&cs, &names, &axes)?;
        if coeffs.iter().all(|&v| v == 0.) {
            return Err(Error::config(format!("'{}' must provide a valid 'carriages' configuration", stepper.get_name(false))));
        }
        // Add stepper to the carriages it references
        for &k in &carriages {
            rails[k].add_stepper(p, stepper.clone(), None, None)?;
            referenced[k] = true;
        }
        kin_coeffs.push(coeffs);
    }
    // _check_carriages_references
    let unref: Vec<&str> = names.iter().zip(&referenced).filter(|(_, r)| !**r).map(|(n, _)| n.as_str()).collect();
    if !unref.is_empty() {
        return Err(Error::config(format!("Carriage(s) {} must be referenced by some stepper(s)", unref.join(", "))));
    }
    // _check_multi_mcu_homing: a carriage's one endstop and its steppers
    for r in &rails {
        let mut mcus: Vec<&str> = Vec::new();
        for s in &r.steppers {
            if !mcus.contains(&s.mcu.as_str()) {
                mcus.push(&s.mcu);
            }
        }
        if mcus.len() > 1 {
            return Err(Error::config(format!("Multi-mcu homing not supported on multi-mcu shared carriage {}", r.endstops[0].1)));
        }
    }
    // _check_kinematics: mtm = transp(matr) * matr must be solvable
    let mut mtm = vec![vec![0.0f64; 3]; 3];
    for (i, row) in mtm.iter_mut().enumerate() {
        for (j, v) in row.iter_mut().enumerate() {
            let prods: Vec<f64> = kin_coeffs.iter().map(|c| c[i] * c[j]).collect();
            *v = kiln_motion::py::sum(&prods);
        }
    }
    if gaussian_singular(&mtm) {
        return Err(Error::config(
            "Verify configured stepper(s) and their 'carriages' specifications, the current configuration does not allow independent movements of all printer axes.",
        ));
    }
    let k = max_z_limits(config, th, rails)?;
    p.lookup_object("gcode")?;
    p.register_command("SET_STEPPER_CARRIAGES")?;
    Ok(k)
}

// toolhead.ToolHead.__init__: the kinematics part
fn load_kinematics(p: &mut Printer, config: &ConfigWrapper, kin_name: &str, th: &(f64, f64)) -> Result<Kinematics> {
    let r = match kin_name {
        "corexy" => core_kinematics(p, config, th, (0, 1)),
        "corexz" => core_kinematics(p, config, th, (0, 2)),
        "cartesian" => cartesian_kinematics(p, config, th),
        "generic_cartesian" => generic_cartesian_kinematics(p, config, th),
        "none" => Ok(Kinematics { rails: Vec::new(), max_z_velocity: 0.0, max_z_accel: 0.0 }),
        k if KLIPPY_KINEMATICS.contains(&k) && !["extruder", "idex_modes", "kinematic_stepper"].contains(&k) => {
            Err(Error::not_ported(&format!("kinematics '{k}'")))
        }
        _ => Err(Error::internal("ImportError", "no such kinematics")),
    };
    match r {
        Err(e) if is_plain_error(&e) => Err(Error::config(format!("Error loading kinematics '{kin_name}'"))),
        r => r,
    }
}

// toolhead.ToolHead.__init__
fn toolhead_new(p: &mut Printer, config: &ConfigWrapper) -> Result<ToolHead> {
    p.lookup_object("mcu")?;
    let max_velocity = config.getfloat("max_velocity").above(0.0).f()?;
    let max_accel = config.getfloat("max_accel").above(0.0).f()?;
    let min_cruise_ratio = config.getfloat("minimum_cruise_ratio").d(0.5).below(1.0).minval(0.0).f()?;
    let square_corner_velocity = config.getfloat("square_corner_velocity").d(5.0).minval(0.0).f()?;
    p.load_object(config, "motion_queuing")?;
    p.lookup_object("gcode")?;
    let kin_name = config.get("kinematics").s()?;
    let kin = load_kinematics(p, config, &kin_name, &(max_velocity, max_accel))?;
    Ok(ToolHead { max_velocity, max_accel, min_cruise_ratio, square_corner_velocity, kin_name, kin })
}

/// kinematics/extruder.ExtruderStepper
pub struct ExtruderStepper {
    pub name: String,
    pub pressure_advance: f64,
    pub pressure_advance_smooth_time: f64,
    pub stepper: Rc<McuStepper>,
}

// kinematics/extruder.ExtruderStepper.__init__
pub fn extruder_stepper_new(p: &mut Printer, config: &ConfigWrapper) -> Result<ExtruderStepper> {
    let name = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).last().unwrap_or("").to_string();
    let pressure_advance = config.getfloat("pressure_advance").d(0.0).minval(0.0).f()?;
    let pressure_advance_smooth_time = config.getfloat("pressure_advance_smooth_time").d(0.040).above(0.0).maxval(0.200).f()?;
    let stepper = printer_stepper(p, config, false)?;
    p.lookup_object("gcode")?;
    if name == "extruder" {
        p.register_mux_command("SET_PRESSURE_ADVANCE", "EXTRUDER", crate::PyVal::None)?;
    }
    p.register_mux_command("SET_PRESSURE_ADVANCE", "EXTRUDER", name.as_str())?;
    p.register_mux_command("SET_EXTRUDER_ROTATION_DISTANCE", "EXTRUDER", name.as_str())?;
    p.register_mux_command("SYNC_EXTRUDER_MOTION", "EXTRUDER", name.as_str())?;
    Ok(ExtruderStepper { name, pressure_advance, pressure_advance_smooth_time, stepper })
}

/// kinematics/extruder.PrinterExtruder
pub struct PrinterExtruder {
    pub name: String,
    pub heater: Object,
    pub nozzle_diameter: f64,
    pub filament_diameter: f64,
    pub max_cross_section: f64,
    pub filament_area: f64,
    pub max_extrude_ratio: f64,
    pub max_e_velocity: f64,
    pub max_e_accel: f64,
    pub max_e_dist: f64,
    pub instant_corner_v: f64,
    pub extruder_stepper: Option<ExtruderStepper>,
}

// kinematics/extruder.PrinterExtruder.__init__
fn printer_extruder_new(p: &mut Printer, config: &ConfigWrapper, extruder_num: usize) -> Result<PrinterExtruder> {
    let name = config.get_name().to_string();
    p.load_object(config, "heaters")?;
    let gcode_id = format!("T{extruder_num}");
    let heater = super::heaters::setup_heater(p, config, Some(&gcode_id))?;
    let nozzle_diameter = config.getfloat("nozzle_diameter").above(0.0).f()?;
    let filament_diameter = config.getfloat("filament_diameter").minval(nozzle_diameter).f()?;
    let filament_area = std::f64::consts::PI * pow2(filament_diameter * 0.5);
    let def_max_cross_section = 4.0 * pow2(nozzle_diameter);
    let def_max_extrude_ratio = def_max_cross_section / filament_area;
    let max_cross_section = config.getfloat("max_extrude_cross_section").d(def_max_cross_section).above(0.0).f()?;
    let max_extrude_ratio = max_cross_section / filament_area;
    p.log(crate::printer::Level::Info, &format!("Extruder max_extrude_ratio={}", kiln_py::fmt_f(max_extrude_ratio, 6)));
    let th = p.lookup::<ToolHead>("toolhead")?;
    let (max_velocity, max_accel) = (th.max_velocity, th.max_accel);
    let max_e_velocity = config.getfloat("max_extrude_only_velocity").d(max_velocity * def_max_extrude_ratio).above(0.0).f()?;
    let max_e_accel = config.getfloat("max_extrude_only_accel").d(max_accel * def_max_extrude_ratio).above(0.0).f()?;
    let max_e_dist = config.getfloat("max_extrude_only_distance").d(50.0).minval(0.0).f()?;
    let instant_corner_v = config.getfloat("instantaneous_corner_velocity").d(1.0).minval(0.0).f()?;
    p.load_object(config, "motion_queuing")?;
    let has_stepper = !config.get("step_pin").none().val()?.is_none()
        || !config.get("dir_pin").none().val()?.is_none()
        || !config.get("rotation_distance").none().val()?.is_none();
    let extruder_stepper = if has_stepper { Some(extruder_stepper_new(p, config)?) } else { None };
    p.lookup_object("gcode")?;
    if name == "extruder" {
        p.register_command("M104")?;
        p.register_command("M109")?;
    }
    p.register_mux_command("ACTIVATE_EXTRUDER", "EXTRUDER", name.as_str())?;
    Ok(PrinterExtruder {
        name,
        heater,
        nozzle_diameter,
        filament_diameter,
        max_cross_section,
        filament_area,
        max_extrude_ratio,
        max_e_velocity,
        max_e_accel,
        max_e_dist,
        instant_corner_v,
        extruder_stepper,
    })
}

// kinematics/extruder.add_printer_objects
fn extruder_add_printer_objects(p: &mut Printer, config: &ConfigWrapper) -> Result<()> {
    for i in 0..99 {
        let section = if i == 0 { "extruder".to_string() } else { format!("extruder{i}") };
        if !config.has_section(&section) {
            break;
        }
        let pe = printer_extruder_new(p, &config.getsection(&section), i)?;
        p.add_object(&section, Rc::new(pe))?;
    }
    Ok(())
}

/// Where toolhead.add_printer_objects is, for a runtime port's hook
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ToolheadStep {
    /// the toolhead (kinematics and its steppers) and its commands are in
    ToolHead,
    /// the extruders are in; the modules the toolhead loads come next
    Extruders,
}

// toolhead.add_printer_objects
fn toolhead_add_printer_objects(p: &mut Printer, config: &ConfigWrapper) -> Result<()> {
    toolhead_add_steps(p, config, &mut |_, _| Ok(()))
}

/// toolhead.add_printer_objects with `hook` called after each step
pub fn toolhead_add_steps(
    p: &mut Printer,
    config: &ConfigWrapper,
    hook: &mut dyn FnMut(&mut Printer, ToolheadStep) -> Result<()>,
) -> Result<()> {
    let th = toolhead_new(p, config)?;
    p.add_object("toolhead", Rc::new(th))?;
    // ToolHeadCommandHelper.__init__
    p.lookup_object("toolhead")?;
    p.lookup_object("gcode")?;
    for cmd in ["G4", "M400", "SET_VELOCITY_LIMIT", "M204"] {
        p.register_command(cmd)?;
    }
    hook(p, ToolheadStep::ToolHead)?;
    extruder_add_printer_objects(p, config)?;
    hook(p, ToolheadStep::Extruders)?;
    for m in ["gcode_move", "homing", "idle_timeout", "statistics", "manual_probe", "tuning_tower", "garbage_collection"] {
        p.load_object(config, m)?;
    }
    Ok(())
}

#[cfg(test)]
mod generic_cartesian_tests {
    use super::*;

    // values from the pinned klippy's kinematic_stepper.parse_carriages_string
    #[test]
    fn carriages_strings() {
        let names: Vec<String> = ["x", "y", "z"].iter().map(|s| s.to_string()).collect();
        let axes = [0, 1, 2];
        let ok = |s: &str| parse_carriages_string(s, &names, &axes).unwrap();
        let err = |s: &str| parse_carriages_string(s, &names, &axes).unwrap_err().msg;
        assert_eq!(ok("x+y"), ([1., 1., 0.], vec![0, 1]));
        assert_eq!(ok("x-y"), ([1., -1., 0.], vec![0, 1]));
        assert_eq!(ok("-0.5*x+2*y"), ([-0.5, 2., 0.], vec![0, 1]));
        assert_eq!(ok("z"), ([0., 0., 1.], vec![2]));
        assert_eq!(ok(""), ([0., 0., 0.], vec![]));
        assert_eq!(err("x-2*x"), "Axis 'x' was referenced multiple times by carriages in 'x-2*x'");
        assert_eq!(err("x + y"), "Invalid ' y' carriage referenced in 'x + y'");
        assert_eq!(err("x+q"), "Invalid 'q' carriage referenced in 'x+q'");
        assert_eq!(err("2*3*x"), "Invalid term '2*3*x' in '2*3*x'");
        assert_eq!(err("x-abc*y"), "Invalid float '-abc'");
    }

    // mathutil.gaussian_solve(transp(m) * m, [[]] * 3) is None
    #[test]
    fn singular() {
        let mtm = |rows: &[[f64; 3]]| -> Vec<Vec<f64>> {
            (0..3).map(|i| (0..3).map(|j| rows.iter().map(|r| r[i] * r[j]).sum()).collect()).collect()
        };
        assert!(!gaussian_singular(&mtm(&[[1., 1., 0.], [1., -1., 0.], [0., 0., 1.]])));
        assert!(gaussian_singular(&mtm(&[[2., 2., 0.], [1., 1., 0.], [0., 0., 1.]])));
        assert!(gaussian_singular(&mtm(&[[1., 0., 0.], [0., 1., 0.]])));
    }
}
