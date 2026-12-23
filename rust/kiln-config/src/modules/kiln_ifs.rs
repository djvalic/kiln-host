//! Config shape of Kiln's klipper/extras/ifs.py (the IFS module):
//! load_config and IFS.__init__'s reads, objects and commands. The serial
//! link, MCU mode, timers and swaps are runtime, not ported.

use super::gcode_macro::{Template, load_template};
use super::kiln::PyNone;
use crate::configfile::{Choices, ConfigWrapper};
use crate::error::{Error, Result};
use crate::printer::{Object, Printer, Registry};
use crate::py::PyVal;
use std::rc::Rc;

#[optimize(size)]
pub fn register(r: &mut Registry) {
    r.register("ifs", super::lc(load_config));
}

/// ifs.py BAUDS
const IFS_BAUDS: [i64; 4] = [9600, 57600, 115200, 230400];

/// ifs.py MAX_CHANNELS (a splitter's four units)
pub const MAX_CHANNELS: i128 = 16;

/// ifs.py MATERIAL_TEMPS
const MATERIAL_TEMPS: [(&str, f64); 7] =
    [("PLA", 220.), ("PLA-CF", 220.), ("SILK", 230.), ("TPU", 230.), ("ABS", 250.), ("PETG", 250.), ("PETG-CF", 250.)];

/// ifs.py IFS as far as the config goes
pub struct Ifs {
    pub name: String,
    pub mode: PyVal,
    /// every option read, in order, with its value
    pub values: Vec<(&'static str, PyVal)>,
    pub material_temps: Vec<(String, f64)>,
    pub templates: Vec<Template>,
}

impl Ifs {
    /// The value read for option `name` (every option of IFS.__init__ is
    /// in `values`); None for a name that isn't
    #[optimize(size)]
    pub fn value(&self, name: &str) -> Option<&PyVal> {
        self.values.iter().find(|(k, _)| *k == name).map(|(_, v)| v)
    }
    /// A float option's value
    #[optimize(size)]
    pub fn float(&self, name: &str) -> f64 {
        self.value(name).and_then(PyVal::as_f64).unwrap_or_else(|| panic!("ifs: option {name} is not a float"))
    }
    /// An int option's value
    #[optimize(size)]
    pub fn int(&self, name: &str) -> i64 {
        self.value(name).and_then(PyVal::as_i64).unwrap_or_else(|| panic!("ifs: option {name} is not an int"))
    }
    /// An int option's value, None for the option's None
    #[optimize(size)]
    pub fn int_opt(&self, name: &str) -> Option<i64> {
        self.value(name).and_then(PyVal::as_i64)
    }
    /// A boolean option's value
    #[optimize(size)]
    pub fn bool(&self, name: &str) -> bool {
        self.value(name).and_then(PyVal::as_bool).unwrap_or_else(|| panic!("ifs: option {name} is not a bool"))
    }
    /// A str option's value (None: the option's default None)
    #[optimize(size)]
    pub fn str(&self, name: &str) -> Option<String> {
        self.value(name).and_then(PyVal::as_str).map(str::to_string)
    }
}

/// ifs.py IfsMaterials (printer.ifs_materials)
pub struct IfsMaterials;

// ifs.py load_config: enable: False (a plugin drives the IFS) reads every
// option of the section and makes no object (None)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    if !config.getboolean("enable").d(true).b()? {
        for option in config.get_prefix_options("")? {
            config.get(&option).none().val()?;
        }
        return Ok(Rc::new(PyNone));
    }
    ifs_new(p, config)
}

// ifs.py IFS.__init__
#[optimize(size)]
fn ifs_new(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let modes = Choices::dict(&[("auto", "auto"), ("mcu", "mcu"), ("serial", "serial")]);
    let mode = config.getchoice("mode", modes).d("auto").val()?;
    let mut v: Vec<(&'static str, PyVal)> = Vec::new();
    v.push(("presence_interval", config.getfloat("presence_interval").d(0.25).above(0.0).val()?));
    v.push(("feeder_stepper", config.get("feeder_stepper").d("ifs_feeder").val()?));
    v.push(("selector_stepper", config.get("selector_stepper").d("ifs_selector").val()?));
    v.push(("selector_channel_dist", config.getfloat("selector_channel_dist").d(10.24).above(0.0).val()?));
    v.push(("selector_release_offset", config.getfloat("selector_release_offset").d(5.12).above(0.0).val()?));
    v.push(("serial", config.get("serial").d("/dev/ttyS4").val()?));
    let baud = config.getint("baud").d(115200).i()?;
    if !IFS_BAUDS.contains(&baud) {
        return Err(Error::config(format!("ifs: unsupported baud {baud}")));
    }
    v.push(("baud", PyVal::Int(baud)));
    v.push(("reply_timeout", config.getfloat("reply_timeout").d(2.0).above(0.0).val()?));
    v.push(("poll_interval", config.getfloat("poll_interval").d(0.5).above(0.0).val()?));
    v.push(("status_interval", config.getfloat("status_interval").d(5.0).minval(0.0).val()?));
    // channels: auto (None: F13's channel_count, else 4) or 1-16
    let channels = crate::py::lower(kiln_py::strip(&config.get("channels").d("auto").s()?));
    let fixed = if channels == "auto" {
        PyVal::None
    } else {
        let n = kiln_py::parse_int(&channels).unwrap_or(0);
        if !(1..=MAX_CHANNELS).contains(&n) {
            return Err(Error::config(format!("ifs: channels must be auto or 1-{MAX_CHANNELS}")));
        }
        PyVal::Int(n as i64)
    };
    v.push(("channels", fixed));
    v.push(("load_length", config.getfloat("load_length").d(1000.0).above(0.0).val()?));
    v.push(("load_speed", config.getfloat("load_speed").d(1200.0).above(0.0).val()?));
    v.push(("unload_length", config.getfloat("unload_length").d(60.0).above(0.0).val()?));
    v.push(("unload_speed", config.getfloat("unload_speed").d(600.0).above(0.0).val()?));
    v.push(("backoff_length", config.getfloat("backoff_length").d(50.0).above(0.0).val()?));
    v.push(("retract_length", config.getfloat("retract_length").d(70.0).minval(0.0).val()?));
    v.push(("retract_speed", config.getfloat("retract_speed").d(1200.0).above(0.0).val()?));
    v.push(("purge_rounds", config.getint("purge_rounds").d(0).minval(0).val()?));
    v.push(("purge_volume_threshold", config.getint("purge_volume_threshold").d(400).minval(0).val()?));
    v.push(("stock_color_quirk", config.getboolean("stock_color_quirk").d(false).val()?));
    v.push(("load_retries", config.getint("load_retries").d(3).minval(0).val()?));
    v.push(("head_sensor", config.get("head_sensor").none().val()?));
    v.push(("head_sensor_present_below", config.getfloat("head_sensor_present_below").d(0.3).minval(0.0).maxval(1.0).val()?));
    v.push(("head_sensor_present_above", config.getfloat("head_sensor_present_above").d(0.72).minval(0.0).maxval(1.0).val()?));
    v.push(("push_length", config.getfloat("push_length").d(90.0).minval(0.0).val()?));
    v.push(("push_speed", config.getfloat("push_speed").d(300.0).above(0.0).val()?));
    v.push(("flush_length", config.getfloat("flush_length").d(90.0).minval(0.0).val()?));
    v.push(("flush_speed", config.getfloat("flush_speed").d(300.0).above(0.0).val()?));
    v.push(("prefeed_on_insert", config.getboolean("prefeed_on_insert").d(true).val()?));
    v.push(("prefeed_length", config.getfloat("prefeed_length").d(600.0).above(0.0).val()?));
    v.push(("prefeed_speed", config.getfloat("prefeed_speed").d(1200.0).above(0.0).val()?));
    v.push(("prefeed_backoff", config.getfloat("prefeed_backoff").d(100.0).minval(0.0).val()?));
    v.push(("eject_length", config.getfloat("eject_length").d(1000.0).above(0.0).val()?));
    v.push(("eject_speed", config.getfloat("eject_speed").d(1200.0).above(0.0).val()?));
    v.push(("eject_timeout", config.getfloat("eject_timeout").d(120.0).above(0.0).val()?));
    v.push(("default_temp", config.getfloat("default_temp").d(220.0).above(0.0).val()?));
    v.push(("find_temp", config.getfloat("find_temp").d(240.0).above(0.0).val()?));
    v.push(("find_settle", config.getfloat("find_settle").d(0.4).minval(0.0).val()?));
    let mut material_temps: Vec<(String, f64)> = MATERIAL_TEMPS.iter().map(|(k, t)| (k.to_string(), *t)).collect();
    for opt in config.get_prefix_options("temp_")? {
        let t = config.getfloat(&opt).above(0.).f()?;
        let key = opt[5..].to_uppercase();
        match material_temps.iter_mut().find(|(k, _)| *k == key) {
            Some(e) => e.1 = t,
            None => material_temps.push((key, t)),
        }
    }
    v.push(("sensor_poll", config.getfloat("sensor_poll").d(0.05).above(0.0).val()?));
    v.push(("tune_max_speed", config.getfloat("tune_max_speed").d(3000.0).above(0.0).val()?));
    v.push(("tune_load_margin", config.getfloat("tune_load_margin").d(20.0).minval(0.0).val()?));
    v.push(("sensor_purge", config.getboolean("sensor_purge").d(false).val()?));
    v.push(("purge_step", config.getfloat("purge_step").d(5.0).above(0.0).val()?));
    v.push(("purge_confirm", config.getfloat("purge_confirm").d(15.0).minval(0.0).val()?));
    v.push(("purge_finish", config.getfloat("purge_finish").d(15.0).minval(0.0).val()?));
    v.push(("purge_mode_variable", config.get("purge_mode_variable").none().val()?));
    v.push(("prime_at_print", config.getboolean("prime_at_print").d(false).val()?));
    v.push(("auto_refill", config.getboolean("auto_refill").d(false).val()?));
    v.push(("refill_color_tolerance", config.getfloat("refill_color_tolerance").d(40.0).minval(0.0).val()?));
    let refill = Choices::dict(&[("exact", "exact"), ("similar", "similar"), ("any", "any")]);
    v.push(("refill_match", config.getchoice("refill_match", refill).d("similar").val()?));
    v.push(("refill_poll", config.getfloat("refill_poll").d(1.0).above(0.0).val()?));
    v.push(("prime_length", config.getfloat("prime_length").d(12.0).minval(0.0).val()?));
    v.push(("pre_cut_retract_length", config.getfloat("pre_cut_retract_length").d(0.0).minval(0.0).maxval(20.0).val()?));
    v.push(("pre_cut_retract_speed", config.getfloat("pre_cut_retract_speed").d(600.0).maxval(600.0).above(0.0).val()?));
    v.push(("select_timeout", config.getfloat("select_timeout").d(30.0).above(0.0).val()?));
    v.push(("load_timeout", config.getfloat("load_timeout").d(60.0).above(0.0).val()?));
    v.push(("unload_timeout", config.getfloat("unload_timeout").d(60.0).above(0.0).val()?));
    v.push(("release_timeout", config.getfloat("release_timeout").d(30.0).above(0.0).val()?));
    p.load_object(config, "gcode_macro")?;
    let before_gcode = load_template(p, config, "before_gcode", Some(""))?;
    let cut_gcode = load_template(p, config, "cut_gcode", Some(""))?;
    let unload_gcode = load_template(p, config, "unload_gcode", Some(""))?;
    let purge_start_gcode = load_template(p, config, "purge_start_gcode", Some(""))?;
    let purge_gcode = load_template(p, config, "purge_gcode", Some(""))?;
    let prime_gcode = load_template(p, config, "prime_gcode", Some(""))?;
    let prime_at_print_gcode = load_template(p, config, "prime_at_print_gcode", Some(""))?;
    let after_gcode = load_template(p, config, "after_gcode", Some(""))?;
    let abort_gcode = load_template(p, config, "abort_gcode", Some(""))?;

    p.add_object("ifs_materials", Rc::new(IfsMaterials))?;
    for cmd in [
        "IFS_SEND", "IFS_STATUS", "IFS_SELECT", "IFS_FEED", "IFS_RETRACT", "IFS_RELEASE", "IFS_RESET",
        "IFS_RESET_DRIVER", "IFS_STOP", "IFS_SET_CURRENT", "IFS_SWAP", "IFS_LOAD", "IFS_UNLOAD", "IFS_EJECT",
        "IFS_MAP_TOOL", "IFS_SET_CHANNEL", "IFS_SET_COLOR", "IFS_SET_MATERIAL", "IFS_MATERIALS", "IFS_PREFEED",
        "IFS_TUNE", "IFS_TUNE_SPEED", "IFS_TUNE_LOAD", "IFS_TUNE_UNLOAD", "IFS_TUNE_RESET", "IFS_SET_FLUSH",
        "IFS_AUTO_REFILL", "IFS_RUNOUT", "IFS_MAP_MODE", "IFS_FIND_HEAD_SLOT", "IFS_LED",
        "IFS_FILE_FIRST_TOOL",
    ] {
        p.register_command(cmd)?;
    }
    // Internal: ifs.cfg's IFS_PURGE_TEST, ad5x.cfg's _KILN_RESUME (Kiln 4966a53e)
    p.register_command("_IFS_HEAT_GUARD")?;
    p.register_command("_IFS_RESUME_CHECK")?;
    // print_start.cfg's PRINT_START (Kiln a1a360e1)
    p.register_command("_IFS_FIRST_LOADED")?;
    let templates = vec![before_gcode, cut_gcode, unload_gcode, purge_start_gcode, purge_gcode, prime_gcode, prime_at_print_gcode, after_gcode, abort_gcode];
    Ok(Rc::new(Ifs { name: config.get_name().to_string(), mode, values: v, material_temps, templates }))
}
