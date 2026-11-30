//! The oracle's test module tools/edge-oracle/kiln/edge_u1.py (stage 7
//! U1): EDGE_MCU_STATS EVENTTIME=T, each MCU's stats(T) in printer object
//! order with the status it leaves (last_stats), the serialqueue's
//! progress counters shown as their type only (they follow klippy's
//! background thread).

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};

use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::{repr, PyVal};

/// edge_u1.MASK
const MASK: [&str; 4] = ["bytes_write", "send_seq", "ready_bytes", "upcoming_bytes"];

// edge_u1.EdgeU1.__init__
pub fn load_config(p: &mut Printer, _config: &ConfigWrapper) -> kiln_config::Result<Object> {
    p.lookup_object("gcode")?;
    p.register_command("EDGE_MCU_STATS")?;
    load::ported(p, &["EDGE_MCU_STATS"])?;
    Ok(Rc::new(()))
}

// edge_u1._mask_text
fn mask_text(text: &str) -> String {
    let parts: Vec<String> = text
        .split(' ')
        .map(|part| {
            let k = part.split('=').next().unwrap_or("");
            if MASK.contains(&k) && part.contains('=') { format!("{k}=<n>") } else { part.to_string() }
        })
        .collect();
    parts.join(" ")
}

// EdgeU1.cmd_EDGE_MCU_STATS
pub fn cmd_edge_mcu_stats(h: &mut Host, gcmd: &GCodeCommand) -> CResult {
    let eventtime = gcmd.get_float("EVENTTIME", None, Check::NONE)?.unwrap();
    for name in h.printer.object_names() {
        if name != "mcu" && !name.starts_with("mcu ") {
            continue;
        }
        let Some(text) = super::pkg_u1::mcu_stats(h, &name) else {
            return Err(cerr(format!("kiln-host: the stats of '{name}' are not ported yet")));
        };
        h.respond_info(&format!("edge_u1: {name}: False {}", mask_text(&text)), true);
        let Some(PyVal::Dict(st)) = super::pkg_u1::mcu_status(h, &name, eventtime) else {
            return Err(cerr(format!("kiln-host: the status of '{name}' is not ported yet")));
        };
        let keys = PyVal::List(st.iter().map(|(k, _)| k.clone()).collect());
        let last = match st.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "last_stats")) {
            Some((_, PyVal::Dict(d))) => d
                .iter()
                .map(|(k, v)| match k {
                    PyVal::Str(s) if MASK.contains(&s.as_str()) => (k.clone(), PyVal::Str(format!("<{}>", crate::pyval::type_name(v)))),
                    _ => (k.clone(), v.clone()),
                })
                .collect(),
            _ => Vec::new(),
        };
        h.respond_info(&format!("edge_u1: {name} status {} last_stats {}", repr(&keys), repr(&PyVal::Dict(last))), true);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    // edge_u1._mask_text: the four counters only, "k=v" parts only
    #[test]
    fn mask_text() {
        let t = "mcu: mcu_awake=0.000 bytes_write=239 send_seq=15 receive_seq=4294967295 ready_bytes=0 upcoming_bytes=3 freq=144000000 send_seq";
        assert_eq!(
            super::mask_text(t),
            "mcu: mcu_awake=0.000 bytes_write=<n> send_seq=<n> receive_seq=4294967295 ready_bytes=<n> upcoming_bytes=<n> freq=144000000 send_seq"
        );
    }
}
