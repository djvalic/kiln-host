//! Config shapes of Kiln's extras (klipper/extras): ad5x_weight,
//! ad5x_zestimate, ad5x_sound, ad5x_soak, ad5x_resume, ad5x_log,
//! ad5x_mlock, ad5x_setup, ad5x_config, ad5x_nozzle, adc_filament_sensor
//! (with klippy's filament_switch_sensor.RunoutHelper), pcb_fan_watch,
//! ad5x_envelope.
//! ifs is in kiln_ifs.rs, ad5x_plugins (and the plugin modules it loads,
//! ad5x_nozzle_guard) in kiln_plugins.rs. Only the config reads: no
//! serial links, files, timers or commands' behaviour.

use super::gcode_macro::{Template, load_template};
use super::lc;
use crate::configfile::ConfigWrapper;
use crate::error::{Error, Result};
use crate::printer::{Module, Object, Printer, Registry};
use crate::py::PyVal;
use std::rc::Rc;

#[optimize(size)]
pub fn register(r: &mut Registry) {
    r.register("ad5x_weight", lc(ad5x_weight_load_config));
    r.register("ad5x_zestimate", lc(ad5x_zestimate_load_config));
    r.register("ad5x_sound", lc(ad5x_sound_load_config));
    r.register("ad5x_soak", lc(ad5x_soak_load_config));
    r.register("ad5x_resume", lc(ad5x_resume_load_config));
    r.register("ad5x_log", lc(ad5x_log_load_config));
    r.register("ad5x_mlock", lc(ad5x_mlock_load_config));
    r.register("ad5x_setup", lc(ad5x_setup_load_config));
    r.register("ad5x_config", lc(ad5x_config_load_config));
    r.register("ad5x_nozzle", lc(ad5x_nozzle_load_config));
    r.register("adc_filament_sensor", Module { load_config: None, load_config_prefix: Some(adc_filament_sensor_load_config_prefix) });
    r.register("pcb_fan_watch", lc(pcb_fan_watch_load_config));
    r.register("ad5x_envelope", lc(ad5x_envelope_load_config));
    super::kiln_ifs::register(r);
    super::kiln_plugins::register(r);
}

/// A module's load_config that returned None (objects[section] = None).
pub struct PyNone;

/// A module object kept only as its name and the values it read.
pub struct Plain {
    pub name: String,
    pub values: Vec<(String, PyVal)>,
}

#[optimize(size)]
fn plain(config: &ConfigWrapper, values: Vec<(&str, PyVal)>) -> Object {
    Rc::new(Plain { name: config.get_name().to_string(), values: values.into_iter().map(|(k, v)| (k.to_string(), v)).collect() })
}

#[optimize(size)]
fn tuple_f(a: f64, b: f64) -> PyVal {
    PyVal::Tuple(vec![PyVal::Float(a), PyVal::Float(b)])
}

/// ad5x_weight.py BAUDS
const WEIGHT_BAUDS: [i64; 4] = [9600, 19200, 57600, 115200];

// ad5x_weight.py AD5XWeight.__init__
#[optimize(size)]
fn ad5x_weight_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let serial = config.get("serial").d("/dev/ttyS7").val()?;
    let baud = config.getint("baud").d(9600).i()?;
    if !WEIGHT_BAUDS.contains(&baud) {
        return Err(Error::config(format!("ad5x_weight: unsupported baud {baud}")));
    }
    let reply_timeout = config.getfloat("reply_timeout").d(1.).above(0.).val()?;
    let send_attempts = config.getint("send_attempts").d(5).minval(1).val()?;
    let tare_attempts = config.getint("tare_attempts").d(10).minval(1).val()?;
    let tare_tolerance = config.getint("tare_tolerance").d(31).minval(1).val()?;
    let counts_per_gram = config.getfloat("counts_per_gram").d(56.).above(0.).val()?;
    let monitor_rate = config.getfloat("monitor_rate").d(5.).minval(0.5).maxval(10.).val()?;
    let monitor_timeout = config.getfloat("monitor_timeout").d(0.3).above(0.).val()?;
    let baseline_tc = config.getfloat("baseline_tc").d(30.).above(0.).val()?;
    let baseline_band = config.getfloat("baseline_band").d(100.).above(0.).val()?;
    for cmd in ["WEIGHT_TARE", "WEIGHT_READ", "WEIGHT_SEND", "WEIGHT_MONITOR"] {
        p.register_command(cmd)?;
    }
    Ok(plain(
        config,
        vec![
            ("serial", serial),
            ("baud", PyVal::Int(baud)),
            ("reply_timeout", reply_timeout),
            ("send_attempts", send_attempts),
            ("tare_attempts", tare_attempts),
            ("tare_tolerance", tare_tolerance),
            ("counts_per_gram", counts_per_gram),
            ("monitor_rate", monitor_rate),
            ("monitor_timeout", monitor_timeout),
            ("baseline_tc", baseline_tc),
            ("baseline_band", baseline_band),
        ],
    ))
}

// ad5x_zestimate.py AD5XZEstimate.__init__
#[optimize(size)]
fn ad5x_zestimate_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let position = config.getfloatlist("position").d(tuple_f(107.5, 107.5)).count(2).val()?;
    let start = config.getfloat("start_above").d(1.2).above(0.).val()?;
    let step = config.getfloat("step").d(0.02).above(0.).val()?;
    let max_force = config.getfloat("max_force").d(300.).above(0.).val()?;
    let min_force = config.getfloat("min_force").d(23.).above(0.).val()?;
    let below = config.getfloat("max_below_trigger").d(0.).minval(0.).val()?;
    let samples = config.getint("samples").d(3).minval(1).val()?;
    let counts_per_gram = config.getfloat("counts_per_gram").none().above(0.).val()?;
    let fit_from = config.getfloat("fit_from").d(0.25).minval(0.).maxval(0.9).val()?;
    let settle = config.getfloat("settle").d(0.3).minval(0.).val()?;
    let tare_wait = config.getfloat("tare_wait").d(3.).minval(0.).val()?;
    p.register_command("Z_OFFSET_ESTIMATE")?;
    Ok(plain(
        config,
        vec![
            ("position", position),
            ("start_above", start),
            ("step", step),
            ("max_force", max_force),
            ("min_force", min_force),
            ("max_below_trigger", below),
            ("samples", samples),
            ("counts_per_gram", counts_per_gram),
            ("fit_from", fit_from),
            ("settle", settle),
            ("tare_wait", tare_wait),
        ],
    ))
}

// ad5x_sound.py AD5XSound.__init__
#[optimize(size)]
pub fn ad5x_sound_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let player = config.get("player").d("/usr/bin/ad5x-sound").val()?;
    let shipped_dir = config.get("shipped_dir").d("/usr/share/ad5x/sounds").val()?;
    let user_dir = config.get("user_dir").d("/home/klipper/printer_data/config/midi").val()?;
    let speaker_conf = config.get("speaker_conf").d("/run/ad5x-sound.conf").val()?;
    for cmd in ["M300", "PLAY_MIDI", "PLAY_SOUND", "SOUND_STOP", "SOUND_SETUP"] {
        p.register_command(cmd)?;
    }
    let obj = plain(config, vec![("player", player), ("shipped_dir", shipped_dir), ("user_dir", user_dir), ("speaker_conf", speaker_conf)]);
    kiln_name(p, config, "ad5x_sound", "kiln_sound", &obj)?;
    Ok(obj)
}

// load_config: Kiln's name too (Kiln 28457542, 240fc9fc; docs/devices.md
// "Kiln names"): [ad5x_X] is also printer.kiln_X on the AD5X; a config's
// [kiln_X] section (klipper/common/extras/kiln_X.py) is the other printers' and
// not ported (klippy_modules.rs lists it)
#[optimize(size)]
fn kiln_name(p: &mut Printer, config: &ConfigWrapper, section: &str, name: &str, obj: &Object) -> Result<()> {
    if config.get_name() == section {
        p.add_object(name, obj.clone())?;
    }
    Ok(())
}

// ad5x_soak.py BedSoak.__init__ (webhooks endpoint ad5x_soak/abort)
#[optimize(size)]
fn ad5x_soak_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    if p.lookup_object_opt("webhooks").is_some() {
        p.register_endpoint("ad5x_soak/abort")?;
    }
    for cmd in ["BED_SOAK_CALIBRATE", "BED_SOAK_START", "BED_SOAK_ENABLE", "BED_SOAK_WAIT", "_PRINT_START_HEAT"] {
        p.register_command(cmd)?;
    }
    Ok(plain(config, vec![]))
}

// ad5x_resume.py load_config and Ad5xResume.__init__
#[optimize(size)]
fn ad5x_resume_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let state_file = config.get("state_file").d("/home/klipper/printer_data/print_resume.json").val()?;
    let interval = config.getfloat("interval").d(10.).minval(1.).val()?;
    let lift = config.getfloat("lift").d(5.).minval(0.).val()?;
    let prime = config.getfloat("prime").d(3.).minval(0.).val()?;
    for cmd in ["RESUME_INTERRUPTED", "CLEAR_INTERRUPTED", "_KILN_RESUME_SELECT", "_KILN_RESUME_MESH", "_KILN_RESUME_Y_BACKOFF"] {
        p.register_command(cmd)?;
    }
    let obj = plain(config, vec![("state_file", state_file), ("interval", interval), ("lift", lift), ("prime", prime)]);
    kiln_name(p, config, "ad5x_resume", "kiln_resume", &obj)?;
    Ok(obj)
}

// ad5x_log.py load_config (loads ad5x_mlock first) and LogMode.__init__
#[optimize(size)]
pub fn ad5x_log_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.load_object_opt(config, "ad5x_mlock")?;
    p.lookup_object("gcode")?;
    let mode_file = config.get("mode_file").d("/home/klipper/printer_data/comms/log-mode").val()?;
    let every = config.getfloat("short_interval").d(60.).minval(1.).val()?;
    p.register_command("LOG_MODE")?;
    Ok(plain(config, vec![("mode_file", mode_file), ("short_interval", every)]))
}

// ad5x_mlock.py MemoryLock.__init__ (no config options; batch mode
// doesn't lock)
#[optimize(size)]
pub fn ad5x_mlock_load_config(_p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    Ok(plain(config, vec![]))
}

// ad5x_setup.py AD5XSetup.__init__ (webhooks endpoint ad5x_setup/control)
#[optimize(size)]
fn ad5x_setup_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let mut v = Vec::new();
    v.push(("pid_nozzle_temp", config.getfloat("pid_nozzle_temp").d(220.).above(0.).val()?));
    v.push(("pid_bed_temp", config.getfloat("pid_bed_temp").d(60.).above(0.).val()?));
    v.push(("pid_fan_speed", config.getfloat("pid_fan_speed").d(1.).minval(0.).maxval(1.).val()?));
    v.push(("check_time", config.getfloat("check_time").d(10.).above(0.).val()?));
    v.push(("check_watch", config.getfloat("check_watch").d(10.).minval(0.).val()?));
    v.push(("check_nozzle_temp", config.getfloat("check_nozzle_temp").d(120.).above(0.).val()?));
    v.push(("check_bed_temp", config.getfloat("check_bed_temp").d(50.).above(0.).val()?));
    v.push(("check_nozzle_rise", config.getfloat("check_nozzle_rise").d(3.).above(0.).val()?));
    v.push(("check_bed_rise", config.getfloat("check_bed_rise").d(0.5).above(0.).val()?));
    v.push(("check_fans", config.get("check_fans").d("fanM106, pcb_fan").val()?));
    v.push(("filament_sensor", config.get("filament_sensor").d("toolhead").val()?));
    v.push(("require_ifs", config.getboolean("require_ifs").d(true).val()?));
    v.push(("mesh_bed_temp", config.getfloat("mesh_bed_temp").d(60.).above(0.).val()?));
    v.push(("mesh_nozzle_temp", config.getfloat("mesh_nozzle_temp").d(140.).minval(0.).val()?));
    v.push(("heat_timeout", config.getfloat("heat_timeout").d(900.).above(0.).val()?));
    v.push(("patch_center", config.getfloatlist("patch_center").d(tuple_f(107.5, 107.5)).count(2).val()?));
    // where the nozzle parks after a patch (Kiln aaa33ba0)
    v.push(("patch_park_y", config.getfloat("patch_park_y").d(215.).val()?));
    v.push(("patch_size", config.getfloat("patch_size").d(30.).above(5.).val()?));
    v.push(("patch_speed", config.getfloat("patch_speed").d(1800.).above(0.).val()?));
    v.push(("patch_start_z", config.getfloat("patch_start_z").d(0.1).val()?));
    v.push(("zoffset_estimate", config.getboolean("zoffset_estimate").d(false).val()?));
    v.push(("max_adjust", config.getfloat("max_adjust").d(0.5).above(0.).val()?));
    v.push(("max_total_adjust", config.getfloat("max_total_adjust").d(1.).above(0.).val()?));
    v.push(("user_timeout", config.getfloat("user_timeout").d(900.).above(0.).val()?));
    // the patch guard (v1.0.1-next fdb5b0f6: the weighing board stops a
    // patch pressed into the bed)
    v.push(("patch_guard_force", config.getfloat("patch_guard_force").d(600.).minval(0.).val()?));
    v.push(("patch_guard_samples", config.getint("patch_guard_samples").d(3).minval(1).maxval(20).val()?));
    v.push(("tuning_file", config.get("tuning_file").d("/home/klipper/printer_data/config/ad5x-tuning.cfg").val()?));
    v.push(("wizard_flag", config.get("wizard_flag").d("/home/klipper/printer_data/comms/run-setup-wizard").val()?));
    p.register_command("SETUP_WIZARD_STEP")?;
    // its SAVE_CONFIG wraps configfile's
    p.unregister_command("SAVE_CONFIG")?;
    p.register_command("SAVE_CONFIG")?;
    p.lookup_object("webhooks")?;
    p.register_endpoint("ad5x_setup/control")?;
    let obj = plain(config, v);
    kiln_name(p, config, "ad5x_setup", "kiln_setup", &obj)?;
    Ok(obj)
}

// ad5x_config.py AD5XConfig.__init__
#[optimize(size)]
fn ad5x_config_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = ad5x_config_read(p, config)?;
    // _ready_guards' _install_guards: the commands move to the end of the
    // registry (the guard's checks themselves are stage 7)
    let h: crate::printer::Handler = Rc::new(|p: &mut Printer, _| {
        for cmd in ["BED_MESH_CALIBRATE", "LINE_PURGE", "VORON_PURGE"] {
            let sh = p.shared.clone();
            p.gcode.reregister(&sh, cmd)?;
        }
        Ok(None)
    });
    p.register_event_handler("klippy:ready", h);
    Ok(o)
}

/// AD5XConfig.__init__ up to its event handlers (kiln-host registers its
/// own: the notices and the runtime guards)
#[optimize(size)]
pub fn ad5x_config_read(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let config_dir = config.get("config_dir").d("/home/klipper/printer_data/config").val()?;
    p.lookup_object("gcode")?;
    p.register_command("CONFIG_BACKUPS")?;
    Ok(plain(config, vec![("config_dir", config_dir)]))
}

// ad5x_nozzle.py AD5XNozzle.__init__ (nozzle.cfg / local.cfg are read
// for the status only)
#[optimize(size)]
pub fn ad5x_nozzle_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let config_dir = config.get("config_dir").d("/home/klipper/printer_data/config").val()?;
    p.register_command("SET_NOZZLE_SIZE")?;
    let obj = plain(config, vec![("config_dir", config_dir)]);
    kiln_name(p, config, "ad5x_nozzle", "kiln_nozzle", &obj)?;
    Ok(obj)
}

// ad5x_envelope.py AD5XEnvelope.__init__ (the hooks are kiln-host's, at
// klippy:connect)
#[optimize(size)]
pub fn ad5x_envelope_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    p.lookup_object("gcode")?;
    let x_min = config.getfloat("x_min").d(0.).f()?;
    let x_max = config.getfloat("x_max").d(220.).f()?;
    let y_min = config.getfloat("y_min").d(0.).f()?;
    let y_max = config.getfloat("y_max").d(220.).f()?;
    if x_min >= x_max || y_min >= y_max {
        return Err(Error::config("ad5x_envelope: x_min/y_min must be below x_max/y_max"));
    }
    let margin = config.getfloat("z_floor_margin").d(0.5).minval(0.).f()?;
    let enable = config.getboolean("enable").d(true).b()?;
    p.register_command("SAFE_AREA")?;
    Ok(plain(
        config,
        vec![
            ("x_min", PyVal::Float(x_min)),
            ("x_max", PyVal::Float(x_max)),
            ("y_min", PyVal::Float(y_min)),
            ("y_max", PyVal::Float(y_max)),
            ("z_floor_margin", PyVal::Float(margin)),
            ("enable", PyVal::Bool(enable)),
        ],
    ))
}

/// filament_switch_sensor.RunoutHelper (klippy), as far as the config goes
pub struct RunoutHelper {
    pub name: String,
    pub runout_pause: bool,
    pub runout_gcode: Option<Template>,
    pub insert_gcode: Option<Template>,
    pub pause_delay: f64,
    pub event_delay: f64,
}

// filament_switch_sensor.py RunoutHelper.__init__
#[optimize(size)]
pub fn runout_helper(p: &mut Printer, config: &ConfigWrapper) -> Result<RunoutHelper> {
    let name = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).last().unwrap_or("").to_string();
    p.lookup_object("gcode")?;
    let runout_pause = config.getboolean("pause_on_runout").d(true).b()?;
    if runout_pause {
        p.load_object(config, "pause_resume")?;
    }
    let mut runout_gcode = None;
    let mut insert_gcode = None;
    p.load_object(config, "gcode_macro")?;
    if runout_pause || config.get("runout_gcode").none().os()?.is_some() {
        runout_gcode = Some(load_template(p, config, "runout_gcode", Some(""))?);
    }
    if config.get("insert_gcode").none().os()?.is_some() {
        insert_gcode = Some(load_template(p, config, "insert_gcode", None)?);
    }
    let pause_delay = config.getfloat("pause_delay").d(0.5).above(0.).f()?;
    let event_delay = config.getfloat("event_delay").d(3.).minval(0.).f()?;
    p.register_mux_command("QUERY_FILAMENT_SENSOR", "SENSOR", name.as_str())?;
    p.register_mux_command("SET_FILAMENT_SENSOR", "SENSOR", name.as_str())?;
    Ok(RunoutHelper { name, runout_pause, runout_gcode, insert_gcode, pause_delay, event_delay })
}

/// adc_filament_sensor.AdcFilamentSensor
pub struct AdcFilamentSensor {
    pub adc_name: String,
    pub below: f64,
    pub above: f64,
    pub interval: f64,
    pub runout_helper: RunoutHelper,
}

// adc_filament_sensor.py AdcFilamentSensor.__init__ (its klippy:connect
// check is in connect_checks.rs)
#[optimize(size)]
pub fn adc_filament_sensor_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let adc_name = config.get("adc").s()?;
    let below = config.getfloat("present_below").minval(0.).maxval(1.).f()?;
    let above = config.getfloat("present_above").minval(0.).maxval(1.).f()?;
    let interval = config.getfloat("check_interval").d(0.5).above(0.).f()?;
    let runout_helper = runout_helper(p, config)?;
    let last = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).last().unwrap_or("").to_string();
    let obj: Object = Rc::new(AdcFilamentSensor { adc_name: adc_name.clone(), below, above, interval, runout_helper });
    p.add_object(&format!("filament_switch_sensor {last}"), obj.clone())?;
    crate::connect_checks::adc_filament_sensor_connect(p, adc_name);
    Ok(obj)
}

// pcb_fan_watch.py PCBFanWatch.__init__
#[optimize(size)]
pub fn pcb_fan_watch_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let fan = config.get("fan").d("pcb_fan").val()?;
    let heater = config.getlist("heater").d(PyVal::Tuple(vec!["extruder".into(), "heater_bed".into()])).val()?;
    let idle = config.getfloat("idle_timeout").d(30.).minval(0.).val()?;
    let poll = config.getfloat("poll").d(1.).above(0.).val()?;
    // a hotend cooling down and a warm sensor (Kiln e591e6ed, 74565607)
    let hot_heater = config.getlist("hot_heater").d(PyVal::Tuple(vec![])).val()?;
    let hot_temp = config.getfloat("hot_temp").d(50.).minval(0.).val()?;
    let sensor = config.get("sensor").none().val()?;
    let sensor_temp = config.getfloat("sensor_temp").d(60.).minval(0.).val()?;
    let hysteresis = config.getfloat("hysteresis").d(0.).minval(0.).val()?;
    p.load_object(config, "stepper_enable")?;
    p.load_object(config, "heaters")?;
    let names = |v: &PyVal| -> Vec<String> { v.items().unwrap_or(&[]).iter().map(|x| x.py_str()).collect() };
    crate::connect_checks::pcb_fan_watch_connect(p, fan.py_str(), names(&heater), names(&hot_heater), sensor.as_str().map(str::to_string));
    Ok(plain(
        config,
        vec![
            ("fan", fan),
            ("heater", heater),
            ("idle_timeout", idle),
            ("poll", poll),
            ("hot_heater", hot_heater),
            ("hot_temp", hot_temp),
            ("sensor", sensor),
            ("sensor_temp", sensor_temp),
            ("hysteresis", hysteresis),
        ],
    ))
}
