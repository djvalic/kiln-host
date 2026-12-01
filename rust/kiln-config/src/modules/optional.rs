//! Config shapes of the optional upstream modules an AD5X can switch on
//! without new hardware (stage 9, docs/bleeding-edge.md "Stage 9: print
//! path", the module list): sdcard_loop, homing_heaters, board_pins,
//! skew_correction, static_digital_output, duplicate_pin_override
//! (safe_z_home stays refused: Kiln's G28 is
//! homing_override, which klippy refuses next to it). kiln-host adds their runtime
//! (kiln-host/src/extras/optional.rs).

use crate::configfile::ConfigWrapper;
use crate::error::Result;
use crate::modules::{lc, lcp};
use crate::printer::{Object, Printer, Registry};
use crate::PyVal;
use std::rc::Rc;

pub fn register(r: &mut Registry) {
    r.register("sdcard_loop", lc(sdcard_loop_load_config));
    r.register("homing_heaters", lc(homing_heaters_load_config));
    r.register("board_pins", crate::printer::Module { load_config: Some(board_pins_load_config), load_config_prefix: Some(board_pins_load_config) });
    r.register("skew_correction", lc(skew_correction_load_config));
    r.register("static_digital_output", lcp(static_digital_output_load_config_prefix));
    r.register("duplicate_pin_override", lc(duplicate_pin_override_load_config));
}

/// A module whose config shape is commands and handlers only
pub struct Plain(pub &'static str);

// sdcard_loop.SDCardLoop.__init__
pub fn sdcard_loop_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Plain> {
    p.load_object(config, "virtual_sdcard")?;
    p.lookup_object("gcode")?;
    for c in ["SDCARD_LOOP_BEGIN", "SDCARD_LOOP_END", "SDCARD_LOOP_DESIST"] {
        p.register_command(c)?;
    }
    Ok(Plain("sdcard_loop"))
}

fn sdcard_loop_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(sdcard_loop_config(p, config)?))
}

/// homing_heaters.HomingHeaters
pub struct HomingHeaters {
    /// heaters (None: every heater, at connect)
    pub heaters: Option<Vec<String>>,
    /// steppers (None: any homing)
    pub steppers: Option<Vec<String>>,
}

fn strs(v: PyVal) -> Option<Vec<String>> {
    match v {
        PyVal::None => None,
        PyVal::Tuple(l) | PyVal::List(l) => Some(
            l.into_iter()
                .map(|x| match x {
                    PyVal::Str(s) => s,
                    o => format!("{o:?}"),
                })
                .collect(),
        ),
        o => Some(vec![format!("{o:?}")]),
    }
}

// homing_heaters.HomingHeaters.__init__
pub fn homing_heaters_config(p: &mut Printer, config: &ConfigWrapper) -> Result<HomingHeaters> {
    let heaters = strs(config.getlist("heaters").none().val()?);
    let steppers = strs(config.getlist("steppers").none().val()?);
    p.load_object(config, "heaters")?;
    // HomingHeaters.handle_connect's checks (the runtime fills the
    // default heater list)
    let (hs, ss) = (heaters.clone(), steppers.clone());
    let repr = |v: &[String]| {
        let items: Vec<String> = v.iter().map(|s| crate::py::repr_str(s)).collect();
        if items.len() == 1 { format!("({},)", items[0]) } else { format!("({})", items.join(", ")) }
    };
    let h: crate::printer::Handler = Rc::new(move |p: &mut Printer, _| {
        if let Some(d) = &hs {
            let all = p.lookup::<super::heaters::Heaters>("heaters")?.borrow().available_heaters.clone();
            if !d.iter().all(|x| all.contains(x)) {
                return Err(crate::error::Error::config(format!("One or more of these heaters are unknown: {}", repr(d))));
            }
        }
        if let Some(f) = &ss {
            // kin.get_steppers(): the rails' steppers (stepper_*)
            let all: Vec<String> = super::motion_stepper::state(p)
                .borrow()
                .steppers
                .iter()
                .map(|(s, _)| s.name.clone())
                .filter(|n| n.starts_with("stepper_"))
                .collect();
            if !f.iter().all(|x| all.contains(x)) {
                return Err(crate::error::Error::config(format!("One or more of these steppers are unknown: {}", repr(f))));
            }
        }
        Ok(None)
    });
    p.register_event_handler("klippy:connect", h);
    Ok(HomingHeaters { heaters, steppers })
}

fn homing_heaters_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(homing_heaters_config(p, config)?))
}

// board_pins.PrinterBoardAliases.__init__
fn board_pins_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let pins = p.pins()?;
    let mcu_names = strs(config.getlist("mcu").d(PyVal::Tuple(vec!["mcu".into()])).val()?).unwrap_or_default();
    for n in &mcu_names {
        pins.borrow_mut().get_pin_resolver(n)?;
    }
    let mut options = vec!["aliases".to_string()];
    options.extend(config.get_prefix_options("aliases_")?);
    for opt in &options {
        let v = config.getlists(opt).seps(&["=", ","]).count(2).val()?;
        let PyVal::Tuple(pairs) = v else { continue };
        for pair in pairs {
            let PyVal::Tuple(nv) = pair else { continue };
            let (PyVal::Str(name), PyVal::Str(value)) = (&nv[0], &nv[1]) else { continue };
            for n in &mcu_names {
                let mut pp = pins.borrow_mut();
                let r = pp.get_pin_resolver(n)?;
                if value.starts_with('<') && value.ends_with('>') {
                    r.reserve_pin(&p.shared, name, value)?;
                } else {
                    r.alias_pin(&p.shared, name, value)?;
                }
            }
        }
    }
    Ok(Rc::new(Plain("board_pins")))
}

/// skew_correction.PrinterSkew
pub struct PrinterSkew {
    pub name: String,
    /// skew_profiles: (name, xy, xz, yz) in the config's order
    pub profiles: Vec<(String, f64, f64, f64)>,
}

// skew_correction.PrinterSkew.__init__ (its transform is set at connect)
pub fn skew_correction_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PrinterSkew> {
    let name = config.get_name().to_string();
    let mut profiles = Vec::new();
    for profile in config.get_prefix_sections(&name) {
        if profile.get_name() == name {
            continue;
        }
        let pname = profile.get_name().splitn(2, ' ').nth(1).unwrap_or("").to_string();
        let xy = profile.getfloat("xy_skew").f()?;
        let xz = profile.getfloat("xz_skew").f()?;
        let yz = profile.getfloat("yz_skew").f()?;
        match profiles.iter_mut().find(|(n, ..): &&mut (String, f64, f64, f64)| *n == pname) {
            Some(e) => *e = (pname, xy, xz, yz),
            None => profiles.push((pname, xy, xz, yz)),
        }
    }
    p.lookup_object("gcode")?;
    for c in ["GET_CURRENT_SKEW", "CALC_MEASURED_SKEW", "SET_SKEW", "SKEW_PROFILE"] {
        p.register_command(c)?;
    }
    Ok(PrinterSkew { name, profiles })
}

fn skew_correction_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(skew_correction_config(p, config)?))
}

// static_digital_output.PrinterStaticDigitalOut.__init__
fn static_digital_output_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let pins = strs(config.getlist("pins").val()?).unwrap_or_default();
    for pin_desc in pins {
        let pp = p.lookup_pin(&pin_desc, true, false, None)?;
        crate::connect_checks::add_config_cmd(&*pp.chip, format!("set_digital_out pin={} value={}", pp.pin, (pp.invert == 0) as i64));
    }
    Ok(Rc::new(Plain("static_digital_output")))
}

// duplicate_pin_override.PrinterDupPinOverride.__init__
fn duplicate_pin_override_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let pins = p.pins()?;
    for pin_desc in strs(config.getlist("pins").val()?).unwrap_or_default() {
        pins.borrow_mut().allow_multi_use_pin(&p.shared, &pin_desc)?;
    }
    Ok(Rc::new(Plain("duplicate_pin_override")))
}
