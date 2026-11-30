//! Stage 6 package L: its G-code commands, status objects and runtime
//! state (docs/bleeding-edge.md, "Stage 6 R0", in the layout of "Stage 4
//! S0"). Only package L edits this file; its modules go in their own
//! files, declared in mod.rs's "L" block.
//!
//! Package L: the live boards (mcu.py, serialhdl.py and clocksync.py live:
//! identify, clock sync, the board responses into the reactor; live/), the
//! statistics module (extras/statistics.rs) and klippy.py's live main loop
//! (live/mod.rs).

use kiln_motion::gcode::GCodeCommand;

use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The package's runtime state (Host.pkg_l; Modules.pkg_l while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// live mode: the MCUs on their serial ports (None: batch mode)
    pub live: Option<crate::live::mcu::Live>,
    /// statistics.py
    pub stats: super::statistics::Stats,
    /// live mode met a kiln-host limit (exit 3 after the run)
    pub not_ported: bool,
}

impl Host {
    /// Printer.invoke_shutdown(msg, details): an MCU's shutdown (from the
    /// dispatch thread through the reactor's async queue)
    pub fn invoke_shutdown_details(&mut self, msg: &str, details: Option<kiln_serial::mcu::ShutdownDetails>) {
        // the modules' printer.invoke_shutdown wrappers (stage 7)
        super::shutdown_first(self, msg);
        crate::live::replay::on_shutdown(self.printer.in_shutdown_state, msg);
        let arg = crate::live::mcu::details_arg(details);
        kiln_config::printer::invoke_shutdown_details_in(self, |h| &mut h.printer, msg, arg);
    }

    /// configfile.PrinterConfig.runtime_warning(msg)
    pub fn printer_runtime_warning(&mut self, msg: &str) {
        if let Some(pc) = self.printer.pconfig.clone() {
            pc.borrow().shared.runtime_warning(msg);
        }
    }
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    let _ = (h, name, gcmd);
    None
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    let _ = eventtime;
    if name == "system_stats" && h.printer.has_object("system_stats") {
        return Some(Ok(h.pkg_l.stats.sys.get_status()));
    }
    if name == "mcu" || name.starts_with("mcu ") {
        return crate::live::mcu::get_status(h, name).map(Ok);
    }
    None
}
