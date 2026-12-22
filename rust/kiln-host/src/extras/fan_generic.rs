//! extras/fan_generic.py: PrinterFanGeneric, SET_FAN_SPEED FAN=NAME (a mux
//! command).

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::heaters_fan;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};

use super::fan;
use super::output_pin;
use super::pkg_o::{self, Obj};
use crate::gcode::{cerr, CResult};
use crate::printer::Host;

/// fan_generic.PrinterFanGeneric
pub struct FanGeneric {
    pub fan_name: String,
    /// its Fan (Rt.fans)
    pub fan: usize,
}

// fan_generic.load_config_prefix (PrinterFanGeneric.__init__)
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = heaters_fan::fan_generic_config(p, config)?;
    if let Some(i) = fan::fan_new(p, &c.fan, config.get_name())? {
        let rt = pkg_o::rt(p);
        let mut r = rt.borrow_mut();
        r.generics.push(FanGeneric { fan_name: c.fan_name.clone(), fan: i });
        r.objs.push((config.get_name().to_string(), Obj::Fan(i)));
        // Template handling
        output_pin::lookup_template_eval(p, &mut r)?;
        drop(r);
        p.gcode.set_mux_handler("SET_FAN_SPEED", &kiln_config::PyVal::Str(c.fan_name.clone()), Cmd::Ported("SET_FAN_SPEED"))?;
    }
    Ok(Rc::new(c))
}

/// PrinterFanGeneric.cmd_SET_FAN_SPEED
pub fn cmd_set_fan_speed(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let fan = {
        let r = h.pkg_o.rt.borrow();
        let g = pkg_o::mux_index(h, &r.generics, |g| &g.fan_name)?;
        r.generics[g].fan
    };
    let speed = gcmd.get_float("SPEED", Some(None), Check::minval(0.))?;
    let template = gcmd.get_command_parameters().get("TEMPLATE").cloned();
    if speed.is_none() == template.is_none() {
        return Err(cerr("SET_FAN_SPEED must specify SPEED or TEMPLATE"));
    }
    // Check for template setting
    if template.is_some() {
        return output_pin::set_template(h, gcmd, super::hw_template::TCallback::Fan(fan), None);
    }
    fan::set_speed_from_command(h, fan, speed.unwrap());
    Ok(())
}
