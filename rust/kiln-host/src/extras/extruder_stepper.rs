//! extras/extruder_stepper.py (stage 15): PrinterExtruderStepper, a second
//! stepper on an extruder's motion queue (kinematics/extruder.py's
//! ExtruderStepper: SET_PRESSURE_ADVANCE, SET_EXTRUDER_ROTATION_DISTANCE,
//! SYNC_EXTRUDER_MOTION, the connect-time pressure advance), kept in
//! Host.extruder_steppers next to the extruder's own (printer.rs EsKey).
//! The config is kiln-config's shape (modules/optional.rs).

use std::rc::Rc;

use kiln_chelper::StepperKinematics;
use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::optional as sopt;
use kiln_config::printer::{Object, Printer};
use kiln_config::PyVal;

use crate::load::{self, build};
use crate::printer::{EsKey, ExtruderStepper, Host};

// extruder_stepper.load_config_prefix (PrinterExtruderStepper.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = sopt::extruder_stepper_config(p, config)?;
    let es = &c.extruder_stepper;
    let i = {
        let b = build(p);
        let mut b = b.borrow_mut();
        b.sync_steppers(p)?;
        let s = b.stepper_index(&es.stepper.name)?;
        // extruder_stepper_alloc(); stepper.set_stepper_kinematics(sk)
        let sk = StepperKinematics::extruder();
        b.w.borrow_mut().steppers[s].set_stepper_kinematics(sk.clone());
        let i = b.extruder_steppers.len();
        b.extruder_steppers.push(ExtruderStepper {
            stepper: s,
            sk,
            pressure_advance: 0.,
            smooth_time: 0.,
            config_pa: es.pressure_advance,
            config_smooth_time: es.pressure_advance_smooth_time,
            motion_queue: None,
            name: es.name.clone(),
        });
        i
    };
    let v = PyVal::Str(es.name.clone());
    p.gcode.set_mux_handler("SET_PRESSURE_ADVANCE", &v, Cmd::Ported("SET_PRESSURE_ADVANCE"))?;
    p.gcode.set_mux_handler("SET_EXTRUDER_ROTATION_DISTANCE", &v, Cmd::Ported("SET_EXTRUDER_ROTATION_DISTANCE"))?;
    p.gcode.set_mux_handler("SYNC_EXTRUDER_MOTION", &v, Cmd::Ported("SYNC_EXTRUDER_MOTION"))?;
    // ExtruderStepper._handle_connect
    load::on_with(p, "klippy:connect", move |h, _| {
        let es = &h.extruder_steppers[i];
        let (pa, st) = (es.config_pa, es.config_smooth_time);
        h.set_pressure_advance_of(EsKey::Extra(i), pa, st).map_err(load::cmd_err)
    });
    // PrinterExtruderStepper.handle_connect (the shape checked the name)
    let name = c.extruder_name.clone();
    load::on_with(p, "klippy:connect", move |h, _| h.extruder_sync_to(EsKey::Extra(i), &name).map_err(load::cmd_err));
    Ok(Rc::new(c))
}

impl Host {
    /// ExtruderStepper.get_status of [extruder_stepper NAME]; None: not one
    pub fn extruder_stepper_status(&self, name: &str) -> Option<crate::pyval::PyVal> {
        let short = name.strip_prefix("extruder_stepper ")?;
        let es = self.extruder_steppers.iter().find(|e| e.name == short.split_whitespace().last().unwrap_or(""))?;
        use crate::pyval::PyVal as V;
        Some(V::dict(vec![
            ("pressure_advance", V::Float(es.pressure_advance)),
            ("smooth_time", V::Float(es.smooth_time)),
            ("motion_queue", es.motion_queue.clone().map(V::Str).unwrap_or(V::None)),
        ]))
    }
}
