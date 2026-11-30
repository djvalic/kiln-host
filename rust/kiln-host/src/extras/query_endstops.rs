//! extras/query_endstops.py: QUERY_ENDSTOPS, M119 and the status (the
//! webhooks endpoint is stage 6). In batch mode every endstop reads 0
//! (open) without a query (endstop.rs).

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};

use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// query_endstops.py `QueryEndstops`
#[derive(Default)]
pub struct QueryEndstops {
    /// register_endstop order: (endstop, name)
    pub endstops: Vec<(usize, String)>,
    pub last_state: Vec<(String, i64)>,
}

// query_endstops.QueryEndstops.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("query_endstops").load_config.unwrap())(p, config)?;
    load::ported(p, &["QUERY_ENDSTOPS", "M119"])?;
    super::modules(p).borrow_mut().x.pkg_m1.query_endstops = Some(QueryEndstops::default());
    Ok(o)
}

impl Host {
    /// `QueryEndstops.cmd_QUERY_ENDSTOPS(gcmd)` (M119 too)
    pub fn cmd_query_endstops(&mut self) -> CResult {
        // Query the endstops
        let print_time = self.mh.th.get_last_move_time();
        let endstops = self.pkg_m1.query_endstops.as_ref().unwrap().endstops.clone();
        let mut last_state = Vec::new();
        for (e, name) in endstops {
            let t = self.query_endstop(e, print_time).map_err(cerr)?;
            last_state.push((name, t));
        }
        // Report results
        let msg: Vec<String> =
            last_state.iter().map(|(name, t)| format!("{name}:{}", if *t != 0 { "TRIGGERED" } else { "open" })).collect();
        self.pkg_m1.query_endstops.as_mut().unwrap().last_state = last_state;
        self.respond_raw(&msg.join(" "));
        Ok(())
    }

    /// `QueryEndstops.get_status(eventtime)`
    pub fn query_endstops_status(&self) -> PyVal {
        let qe = self.pkg_m1.query_endstops.as_ref().unwrap();
        let d = qe.last_state.iter().map(|(n, v)| (PyVal::str(n), PyVal::Int(*v as i128))).collect();
        PyVal::dict(vec![("last_query", PyVal::Dict(d))])
    }
}
