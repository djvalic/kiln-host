//! Config shapes of the G-code layer modules (stage 3b ports them in full;
//! these are their config reads only): save_variables, aio_executor,
//! delayed_gcode, pause_resume, virtual_sdcard, idle_timeout,
//! exclude_object, gcode_arcs, firmware_retraction, respond,
//! display_status.

use crate::configfile::{Choices, ConfigWrapper};
use crate::error::{Error, Result};
use crate::modules::gcode_macro::{Template, load_template};
use crate::modules::{lc, lcp};
use crate::printer::{Object, Printer, Registry};
use crate::py;
use crate::pyconf::RawConfigParser;
use crate::pyliteral::{LitError, literal_eval_json};
use std::rc::Rc;

pub fn register(r: &mut Registry) {
    r.register("save_variables", lc(save_variables_load_config));
    r.register("aio_executor", lc(aio_executor_load_config));
    r.register("delayed_gcode", lcp(delayed_gcode_load_config_prefix));
    r.register("pause_resume", lc(pause_resume_load_config));
    r.register("virtual_sdcard", lc(virtual_sdcard_load_config));
    r.register("idle_timeout", lc(idle_timeout_load_config));
    r.register("exclude_object", lc(exclude_object_load_config));
    r.register("gcode_arcs", lc(gcode_arcs_load_config));
    r.register("firmware_retraction", lc(firmware_retraction_load_config));
    r.register("respond", lc(respond_load_config));
    r.register("display_status", lc(display_status_load_config));
}

/// os.path.expanduser for "~" and "~/..." (the user's HOME)
fn expanduser(p: &str) -> String {
    if p == "~" || p.starts_with("~/") {
        if let Ok(home) = std::env::var("HOME") {
            return format!("{}{}", home.trim_end_matches('/'), &p[1..]);
        }
    }
    p.to_string()
}

/// A module whose config shape is commands and handlers only
pub struct Plain(pub &'static str);

/// save_variables.SaveVariables
pub struct SaveVariables {
    pub filename: String,
    /// the variables file's values (ast.literal_eval of each), as JSON
    pub variables: Vec<(String, serde_json::Value)>,
}

// save_variables.SaveVariables.loadVariables: ConfigParser over the file,
// each value through ast.literal_eval. Close to Python: this reader is
// klippy's RawConfigParser setup (no '%' interpolation, inline comments,
// duplicates merged), not ConfigParser's defaults.
fn load_variables(filename: &str) -> std::result::Result<Vec<(String, serde_json::Value)>, ()> {
    let mut out = Vec::new();
    let Ok(data) = std::fs::read_to_string(filename) else { return Ok(out) };
    let mut fc = RawConfigParser::new();
    fc.read_string(&data, filename).map_err(|_| ())?;
    if fc.has_section("Variables") {
        for name in fc.options("Variables").map_err(|_| ())? {
            let val = fc.get("Variables", &name).map_err(|_| ())?;
            if val.contains('%') && val.replace("%%", "").contains('%') {
                return Err(());
            }
            match literal_eval_json(&val) {
                Ok(v) => out.push((name, v)),
                // sets, bytes, complex are fine for literal_eval
                Err(LitError::Type(_)) => out.push((name, serde_json::Value::Null)),
                Err(_) => return Err(()),
            }
        }
    }
    Ok(out)
}

// save_variables.SaveVariables.__init__
pub fn save_variables_config(p: &mut Printer, config: &ConfigWrapper) -> Result<SaveVariables> {
    let filename = expanduser(&config.get("filename").s()?);
    p.load_object(config, "aio_executor")?;
    if !std::path::Path::new(&filename).exists() && std::fs::File::create(&filename).is_err() {
        return Err(Error::internal("FileNotFoundError", format!("[Errno 2] No such file or directory: '{filename}'")));
    }
    let variables = load_variables(&filename).map_err(|_| Error::config("Unable to parse existing variable file"))?;
    p.lookup_object("gcode")?;
    p.register_command("SAVE_VARIABLE")?;
    Ok(SaveVariables { filename, variables })
}

fn save_variables_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(save_variables_config(p, config)?))
}

// aio_executor.Dispatcher.__init__
fn aio_executor_load_config(_p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(Plain("aio_executor")))
}

/// delayed_gcode.DelayedGcode
pub struct DelayedGcode {
    pub name: String,
    pub timer_gcode: Template,
    pub duration: f64,
}

// delayed_gcode.DelayedGcode.__init__
pub fn delayed_gcode_config(p: &mut Printer, config: &ConfigWrapper) -> Result<DelayedGcode> {
    let full = config.get_name().to_string();
    let name = full.split(py::isspace).filter(|s| !s.is_empty()).nth(1).unwrap_or("").to_string();
    p.lookup_object("gcode")?;
    p.load_object(config, "gcode_macro")?;
    let timer_gcode = load_template(p, config, "gcode", None)?;
    let duration = config.getfloat("initial_duration").d(0.0).minval(0.0).f()?;
    p.register_mux_command("UPDATE_DELAYED_GCODE", "ID", name.as_str())?;
    Ok(DelayedGcode { name, timer_gcode, duration })
}

fn delayed_gcode_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(delayed_gcode_config(p, config)?))
}

/// pause_resume.PauseResume
pub struct PauseResume {
    pub recover_velocity: f64,
}

// pause_resume.PauseResume.__init__
pub fn pause_resume_config(p: &mut Printer, config: &ConfigWrapper) -> Result<PauseResume> {
    p.lookup_object("gcode")?;
    let recover_velocity = config.getfloat("recover_velocity").d(50.0).f()?;
    for c in ["PAUSE", "RESUME", "CLEAR_PAUSE", "CANCEL_PRINT"] {
        p.register_command(c)?;
    }
    p.lookup_object("webhooks")?;
    for e in ["pause_resume/cancel", "pause_resume/pause", "pause_resume/resume"] {
        p.register_endpoint(e)?;
    }
    Ok(PauseResume { recover_velocity })
}

fn pause_resume_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(pause_resume_config(p, config)?))
}

pub const DEFAULT_ERROR_GCODE: &str = "\n{% if 'heaters' in printer %}\n   TURN_OFF_HEATERS\n{% endif %}\n";
pub const DEFAULT_IDLE_GCODE: &str = "\n{% if 'heaters' in printer %}\n   TURN_OFF_HEATERS\n{% endif %}\nM84\n";

/// virtual_sdcard.VirtualSD
pub struct VirtualSD {
    pub sdcard_dirname: String,
    pub on_error_gcode: Template,
}

// virtual_sdcard.VirtualSD.__init__
pub fn virtual_sdcard_config(p: &mut Printer, config: &ConfigWrapper) -> Result<VirtualSD> {
    let sd = config.get("path").s()?;
    let sdcard_dirname = crate::pyos::normpath(&expanduser(&sd));
    p.load_object(config, "print_stats")?;
    p.load_object(config, "gcode_macro")?;
    p.load_object(config, "aio_executor")?;
    let on_error_gcode = load_template(p, config, "on_error_gcode", Some(DEFAULT_ERROR_GCODE))?;
    p.lookup_object("gcode")?;
    for c in ["M20", "M21", "M23", "M24", "M25", "M26", "M27", "M28", "M29", "M30", "SDCARD_RESET_FILE", "SDCARD_PRINT_FILE"] {
        p.register_command(c)?;
    }
    Ok(VirtualSD { sdcard_dirname, on_error_gcode })
}

fn virtual_sdcard_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(virtual_sdcard_config(p, config)?))
}

/// idle_timeout.IdleTimeout
pub struct IdleTimeout {
    pub idle_timeout: f64,
    pub idle_gcode: Template,
}

// idle_timeout.IdleTimeout.__init__
pub fn idle_timeout_config(p: &mut Printer, config: &ConfigWrapper) -> Result<IdleTimeout> {
    p.lookup_object("gcode")?;
    let idle_timeout = config.getfloat("timeout").d(600.0).above(0.0).f()?;
    p.load_object(config, "gcode_macro")?;
    let idle_gcode = load_template(p, config, "gcode", Some(DEFAULT_IDLE_GCODE))?;
    p.register_command("SET_IDLE_TIMEOUT")?;
    Ok(IdleTimeout { idle_timeout, idle_gcode })
}

fn idle_timeout_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(idle_timeout_config(p, config)?))
}

// exclude_object.ExcludeObject.__init__
pub fn exclude_object_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Plain> {
    p.lookup_object("gcode")?;
    p.load_object(config, "gcode_move")?;
    for c in ["EXCLUDE_OBJECT_START", "EXCLUDE_OBJECT_END", "EXCLUDE_OBJECT", "EXCLUDE_OBJECT_DEFINE"] {
        p.register_command(c)?;
    }
    Ok(Plain("exclude_object"))
}

fn exclude_object_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(exclude_object_config(p, config)?))
}

/// gcode_arcs.ArcSupport
pub struct ArcSupport {
    pub mm_per_arc_segment: f64,
}

// gcode_arcs.ArcSupport.__init__
pub fn gcode_arcs_config(p: &mut Printer, config: &ConfigWrapper) -> Result<ArcSupport> {
    let mm_per_arc_segment = config.getfloat("resolution").d(1.0).above(0.0).f()?;
    p.load_object(config, "gcode_move")?;
    p.lookup_object("gcode")?;
    for c in ["G2", "G3", "G17", "G18", "G19"] {
        p.register_command(c)?;
    }
    Ok(ArcSupport { mm_per_arc_segment })
}

fn gcode_arcs_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(gcode_arcs_config(p, config)?))
}

/// firmware_retraction.FirmwareRetraction
pub struct FirmwareRetraction {
    pub retract_length: f64,
    pub retract_speed: f64,
    pub unretract_extra_length: f64,
    pub unretract_speed: f64,
}

// firmware_retraction.FirmwareRetraction.__init__
pub fn firmware_retraction_config(p: &mut Printer, config: &ConfigWrapper) -> Result<FirmwareRetraction> {
    let retract_length = config.getfloat("retract_length").d(0.0).minval(0.0).f()?;
    let retract_speed = config.getfloat("retract_speed").d(20.0).minval(1).f()?;
    let unretract_extra_length = config.getfloat("unretract_extra_length").d(0.0).minval(0.0).f()?;
    let unretract_speed = config.getfloat("unretract_speed").d(10.0).minval(1).f()?;
    p.lookup_object("gcode")?;
    for c in ["SET_RETRACTION", "GET_RETRACTION", "G10", "G11"] {
        p.register_command(c)?;
    }
    Ok(FirmwareRetraction { retract_length, retract_speed, unretract_extra_length, unretract_speed })
}

fn firmware_retraction_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(firmware_retraction_config(p, config)?))
}

/// respond.HostResponder
pub struct HostResponder {
    pub default_prefix: String,
}

// respond.HostResponder.__init__
pub fn respond_config(p: &mut Printer, config: &ConfigWrapper) -> Result<HostResponder> {
    let types = Choices::dict(&[("echo", "echo:"), ("command", "//"), ("error", "!!")]);
    let prefix = config.getchoice("default_type", types).d("echo").s()?;
    let default_prefix = config.get("default_prefix").d(prefix.as_str()).s()?;
    p.lookup_object("gcode")?;
    p.register_command_not_ready("M118")?;
    p.register_command_not_ready("RESPOND")?;
    Ok(HostResponder { default_prefix })
}

fn respond_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(respond_config(p, config)?))
}

// display_status.DisplayStatus.__init__
pub fn display_status_config(p: &mut Printer, _config: &ConfigWrapper) -> Result<Plain> {
    p.lookup_object("gcode")?;
    for c in ["M73", "M117", "SET_DISPLAY_TEXT"] {
        p.register_command(c)?;
    }
    Ok(Plain("display_status"))
}

fn display_status_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(display_status_config(p, config)?))
}
