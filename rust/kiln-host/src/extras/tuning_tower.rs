//! extras/tuning_tower.py: TUNING_TOWER, a gcode_move transform that runs
//! `COMMAND PARAMETER=value` each time an extruding move reaches a new Z
//! height (HelixScreen's input shaper and pressure advance towers).
//!
//! The transform sits at the head of gcode_move's chain; its
//! normal_transform is what was there: exclude_object's transform, or None
//! for bed_mesh's base transform and the toolhead (kiln-motion's model:
//! the base transform is lent to the toolhead while the head transform
//! runs). exclude_object leaves its transform alone while a tower is
//! active (exclude_object.rs), as in Python.

use std::cell::RefCell;
use std::rc::Rc;

use kiln_motion::gcode::{Check, GCodeCommand};
use kiln_motion::gcode_move::MoveTransform;
use kiln_motion::py;
use kiln_motion::toolhead::{ThHost, ToolHead};
use kiln_motion::CommandError;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};

use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;

/// tuning_tower.CANCEL_Z_DELTA
const CANCEL_Z_DELTA: f64 = 2.0;

/// `class TuningTower`
pub struct TuningTower {
    /// normal_transform while a test runs (Some(None): bed_mesh's base
    /// transform or the toolhead); None: not active
    pub normal: Option<Option<Rc<dyn MoveTransform>>>,
    pub last_position: Vec<f64>,
    pub last_z: f64,
    pub start: f64,
    pub factor: f64,
    pub band: f64,
    pub step_delta: f64,
    pub step_height: f64,
    pub skip: f64,
    pub last_command_value: Option<f64>,
    /// command_fmt without its value: "CMD PARAM" or "CMD PARAM="
    pub command_prefix: String,
}

impl TuningTower {
    /// is_active()
    pub fn is_active(&self) -> bool {
        self.normal.is_some()
    }

    // TuningTower.calc_value(z)
    fn calc_value(&self, mut z: f64) -> Result<f64, CommandError> {
        if self.skip != 0. {
            z = py::max2(0., z - self.skip);
        }
        if self.step_height != 0. {
            return Ok(self.start + self.step_delta * py_floor(z / self.step_height)?);
        }
        if self.band != 0. {
            z = (py_floor(z / self.band)? + 0.5) * self.band;
        }
        Ok(self.start + z * self.factor)
    }
}

/// Python `math.floor(x)` (an int: exact as a float for every finite x)
fn py_floor(x: f64) -> Result<f64, CommandError> {
    if x.is_nan() {
        return Err(internal("ValueError: cannot convert float NaN to integer"));
    }
    if x.is_infinite() {
        return Err(internal("OverflowError: cannot convert float infinity to integer"));
    }
    Ok(x.floor())
}

// tuning_tower.TuningTower.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = kiln_config::modules::probe::tuning_tower_load_config(p, config)?;
    load::ported(p, &["TUNING_TOWER"])?;
    super::modules(p).borrow_mut().x.tower = Some(Rc::new(RefCell::new(TuningTower {
        normal: None,
        last_position: vec![0., 0., 0., 0.],
        last_z: 0.,
        start: 0.,
        factor: 0.,
        band: 0.,
        step_delta: 0.,
        step_height: 0.,
        skip: 0.,
        last_command_value: None,
        command_prefix: String::new(),
    })));
    Ok(o)
}

/// The transform object on gcode_move
struct Transform(Rc<RefCell<TuningTower>>);

impl MoveTransform for Transform {
    // TuningTower.move(newpos, speed)
    fn move_to(&self, h: &mut dyn ThHost, newpos: &[f64], speed: f64) -> Result<(), CommandError> {
        let host = h.as_any().and_then(|a| a.downcast_mut::<Host>()).expect("tuning_tower: the host is kiln-host's");
        // normal_transform = self.normal_transform (before an end_test)
        let normal = self.0.borrow().normal.clone().flatten();
        let (end, z) = {
            let tt = self.0.borrow();
            let lp = &tt.last_position;
            if newpos[3] > lp[3] && newpos[2] != tt.last_z && newpos[..3] != lp[..3] {
                // Extrusion move at new z height
                let z = newpos[2];
                (z < tt.last_z - CANCEL_Z_DELTA, Some(z))
            } else {
                (false, None)
            }
        };
        if let Some(z) = z {
            if end {
                // Extrude at a lower z height - probably start of new print
                host.tuning_tower_end_test();
            } else {
                // Process update
                let gcode_z = host.mh.gm.get_gcode_position()[2];
                let script = {
                    let mut tt = self.0.borrow_mut();
                    let newval = tt.calc_value(gcode_z)?;
                    tt.last_z = z;
                    if tt.last_command_value != Some(newval) {
                        tt.last_command_value = Some(newval);
                        Some(format!("{}{}", tt.command_prefix, py::fmt_f(newval, 9)))
                    } else {
                        None
                    }
                };
                if let Some(s) = script {
                    host.run_script_from_command(&s)?;
                }
            }
        }
        // Forward move to actual handler
        {
            let mut tt = self.0.borrow_mut();
            tt.last_position.clear();
            tt.last_position.extend_from_slice(newpos);
        }
        match normal {
            Some(t) => t.move_to(h, newpos, speed),
            None => kiln_motion::toolhead::move_to(h, newpos, speed),
        }
    }
    // TuningTower.get_position()
    fn get_position(&self, th: &ToolHead) -> Vec<f64> {
        let normal = self.0.borrow().normal.clone().flatten();
        let pos = match normal {
            Some(t) => t.get_position(th),
            None => th.get_position(),
        };
        self.0.borrow_mut().last_position = pos.clone();
        pos
    }
}

impl Host {
    fn tower(&self) -> Rc<RefCell<TuningTower>> {
        self.tower.clone().expect("tuning_tower loaded")
    }

    /// tuning_tower's is_active() (exclude_object's check)
    pub fn tuning_tower_active(&self) -> bool {
        self.tower.as_ref().is_some_and(|t| t.borrow().is_active())
    }

    // TuningTower.end_test
    pub fn tuning_tower_end_test(&mut self) {
        self.respond_info("Ending tuning test mode", true);
        let normal = self.tower().borrow_mut().normal.take().flatten();
        self.mh.gm.set_move_transform(normal);
    }

    /// TUNING_TOWER
    // TuningTower.cmd_TUNING_TOWER
    pub fn cmd_tuning_tower(&mut self, gcmd: &GCodeCommand) -> CResult {
        if self.tuning_tower_active() {
            self.tuning_tower_end_test();
        }
        // Get parameters
        let command = gcmd.get("COMMAND", None)?.unwrap();
        let parameter = gcmd.get("PARAMETER", None)?.unwrap();
        let start = gcmd.get_float("START", Some(Some(0.)), Check::NONE)?.unwrap();
        let factor = gcmd.get_float("FACTOR", Some(Some(0.)), Check::NONE)?.unwrap();
        let band = gcmd.get_float("BAND", Some(Some(0.)), Check::minval(0.))?.unwrap();
        let step_delta = gcmd.get_float("STEP_DELTA", Some(Some(0.)), Check::NONE)?.unwrap();
        let step_height = gcmd.get_float("STEP_HEIGHT", Some(Some(0.)), Check::minval(0.))?.unwrap();
        let skip = gcmd.get_float("SKIP", Some(Some(0.)), Check::minval(0.))?.unwrap();
        {
            // the values are set before the checks, as Python's self.x = ...
            let tr = self.tower();
            let mut tt = tr.borrow_mut();
            tt.start = start;
            tt.factor = factor;
            tt.band = band;
            tt.step_delta = step_delta;
            tt.step_height = step_height;
            tt.skip = skip;
        }
        if factor != 0. && (step_height != 0. || step_delta != 0.) {
            return Err(cerr("Cannot specify both FACTOR and STEP_DELTA/STEP_HEIGHT"));
        }
        if (step_delta != 0.) != (step_height != 0.) {
            return Err(cerr("Must specify both STEP_DELTA and STEP_HEIGHT"));
        }
        // Enable test mode
        let prefix = if kiln_config::gcode_commands::is_traditional_gcode(&command) {
            format!("{command} {parameter}")
        } else {
            format!("{command} {parameter}=")
        };
        let tr = self.tower();
        let nt = self.mh.gm.set_move_transform(Some(Rc::new(Transform(tr.clone()))));
        {
            let mut tt = tr.borrow_mut();
            tt.command_prefix = prefix;
            tt.normal = Some(nt);
            tt.last_z = -99999999.9;
            tt.last_command_value = None;
        }
        // self.get_position(): normal_transform.get_position() outside a
        // move (the base transform lent to the toolhead meanwhile)
        self.mh.gm.lend_base_transform(&self.mh.th);
        Transform(tr.clone()).get_position(&self.mh.th);
        self.mh.gm.restore_base_transform(&self.mh.th);
        let mut message_parts = vec![format!("start={}", py::fmt_f(start, 6))];
        if factor != 0. {
            message_parts.push(format!("factor={}", py::fmt_f(factor, 6)));
            if band != 0. {
                message_parts.push(format!("band={}", py::fmt_f(band, 6)));
            }
        } else {
            message_parts.push(format!("step_delta={}", py::fmt_f(step_delta, 6)));
            message_parts.push(format!("step_height={}", py::fmt_f(step_height, 6)));
        }
        if skip != 0. {
            message_parts.push(format!("skip={}", py::fmt_f(skip, 6)));
        }
        self.respond_info(&format!("Starting tuning test ({})", message_parts.join(" ")), true);
        Ok(())
    }
}
