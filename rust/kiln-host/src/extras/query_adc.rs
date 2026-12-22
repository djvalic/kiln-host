//! extras/query_adc.py: `QueryADC` (QUERY_ADC). The ADC names are
//! kiln-config's (connect_checks::QueryAdc, in register_adc order: the
//! adc_temperature sensors and heaters); their MCU_adc is
//! `Host::query_adc(name)`. In batch mode no ADC report arrives, so every
//! value is get_last_value()'s (0., 0.). Stage 7 package U1.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::connect_checks::QueryAdc;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};

use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;

// query_adc.load_config (QueryADC.__init__)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("query_adc").load_config.unwrap())(p, config)?;
    load::ported(p, &["QUERY_ADC"])?;
    Ok(o)
}

/// QueryADC.adc's keys, in insertion order
pub fn adc_names(h: &Host) -> Vec<String> {
    h.printer
        .lookup_object_opt("query_adc")
        .and_then(|o| o.downcast_ref::<QueryAdc>().map(|q| q.adc.borrow().clone()))
        .unwrap_or_default()
}

// QueryADC.cmd_QUERY_ADC
pub fn cmd_query_adc(h: &mut Host, gcmd: &GCodeCommand) -> CResult {
    let name = gcmd.get_command_parameters().get("NAME").cloned();
    let names = adc_names(h);
    let Some(name) = name.filter(|n| names.contains(n)) else {
        let mut sorted = names;
        kiln_py::sort(&mut sorted);
        let objs: Vec<String> = sorted.iter().map(|n| format!("\"{n}\"")).collect();
        let msg = format!("Available ADC objects: {}", objs.join(", "));
        h.respond_info(&msg, true);
        return Ok(());
    };
    // batch hw2: adc_scaled's vref, vssa and pin names (the raw values)
    let (timestamp, value) = match super::pkg_hw2::query_adc(h, &name) {
        Some(v) => v,
        None => {
            let Some(adc) = h.query_adc(&name) else {
                return Err(cerr(format!("kiln-host: QUERY_ADC of '{name}' (an ADC kiln-host has no object for) is not ported yet")));
            };
            adc.get_last_value()
        }
    };
    let f = kiln_py::fmt_f;
    let mut msg = format!("ADC object \"{name}\" has value {} (timestamp {})", f(value, 6), f(timestamp, 3));
    if let Some(pullup) = gcmd.get_float("PULLUP", Some(None), Check::above(0.))? {
        let v = kiln_motion::py::max2(0.00001, kiln_motion::py::min2(0.99999, value));
        let r = pullup * v / (1.0 - v);
        msg += &format!("\n resistance {} (with {} pullup)", f(r, 3), f(pullup, 0));
    }
    h.respond_info(&msg, true);
    Ok(())
}
