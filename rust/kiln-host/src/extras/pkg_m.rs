//! Stage 6 package M: its G-code commands, status objects and runtime
//! state (docs/bleeding-edge.md, "Stage 6 R0", in the layout of "Stage 4
//! S0"). Only package M edits this file; its modules go in their own
//! files, declared in mod.rs's "M" block.
//!
//! Package M: the modules' live parts (timers, board queries; live_m.rs)
//! and motion_report's status (motion_report.rs).

use kiln_motion::gcode::GCodeCommand;

use crate::gcode::CResult;
use crate::printer::Host;
use crate::pyval::PyVal;

/// The package's runtime state (Host.pkg_m; Modules.pkg_m while the
/// config loads)
#[derive(Default)]
pub struct State {
    /// motion_report.py's status state
    pub motion_report: super::motion_report::MotionReport,
}

/// The package's ported commands by name (`Cmd::Ported(name)`); None:
/// not one of them
pub fn command(h: &mut Host, name: &str, gcmd: &mut GCodeCommand) -> Option<CResult> {
    let _ = gcmd;
    match name {
        "SAVE_CONFIG" => Some(cmd_save_config(h)),
        _ => None,
    }
}

/// configfile.py ConfigAutoSave.cmd_SAVE_CONFIG (configfile's own; Kiln's
/// ad5x_setup wraps it: ad5x_setup.rs): the new file through kiln-config
/// (`save_config_data`), the backup and the swap, then a restart
pub fn cmd_save_config(h: &mut Host) -> CResult {
    // Kiln's patch 0015: nothing to save returns first, then the queued
    // moves finish (as M400): the checks and the write below block the
    // reactor, and a move still running would get its next steps late
    if h.printer.configfile().borrow().autosave.fileconfig.sections().is_empty() {
        return Ok(());
    }
    if h.printer.has_object("toolhead") {
        kiln_motion::toolhead::wait_moves(h);
    }
    let cfgname = h.printer.get_start_args().get("config_file").cloned().unwrap_or_default();
    let data = match h.printer.configfile().borrow().autosave.save_config_data(&cfgname) {
        Ok(Some(d)) => d,
        Ok(None) => return Ok(()),
        Err(e) => {
            // logging.exception(msg) for the read and parse errors
            kiln_serial::log::error(&e.msg);
            return Err(crate::gcode::cerr(e.msg));
        }
    };
    // Determine filenames
    // time.strftime("-%Y%m%d_%H%M%S")
    let tm = crate::live::log::localtime(crate::live::log::time_time() as i64);
    let datestr = format!("-{:04}{:02}{:02}_{:02}{:02}{:02}", tm.year, tm.mon, tm.mday, tm.hour, tm.min, tm.sec);
    let (backup_name, temp_name) = match cfgname.strip_suffix(".cfg") {
        Some(stem) => (format!("{stem}{datestr}.cfg"), format!("{stem}_autosave.cfg")),
        None => (format!("{cfgname}{datestr}"), format!("{cfgname}_autosave")),
    };
    // Create new config file with temporary name and swap with main config
    kiln_serial::log::info(&format!("SAVE_CONFIG to '{cfgname}' (backup in '{backup_name}')"));
    let r = std::fs::write(&temp_name, data.as_bytes())
        .and_then(|_| std::fs::rename(&cfgname, &backup_name))
        .and_then(|_| std::fs::rename(&temp_name, &cfgname));
    if let Err(e) = r {
        let msg = "Unable to write config file during SAVE_CONFIG";
        kiln_serial::log::error(&format!("{msg}: {e}"));
        return Err(crate::gcode::cerr(msg));
    }
    // Request a restart
    h.request_restart("restart");
    Ok(())
}

/// configfile's SAVE_CONFIG handler, as PrinterConfig.__init__
/// registers it before any config section loads (load.rs's mcu step:
/// a module that takes it over, as ad5x_setup does, wraps this one)
pub fn mark_save_config(p: &mut kiln_config::printer::Printer) -> kiln_config::Result<()> {
    p.gcode.set_handler("SAVE_CONFIG", kiln_config::gcode_commands::Cmd::Ported("SAVE_CONFIG"))
}

/// printer.lookup_object(name).get_status(eventtime) of the package's
/// objects; None: not one of them
pub fn status(h: &mut Host, name: &str, eventtime: f64) -> Option<Result<PyVal, String>> {
    match name {
        "motion_report" if h.printer.has_object("motion_report") => Some(Ok(h.motion_report_status(eventtime))),
        _ => None,
    }
}
