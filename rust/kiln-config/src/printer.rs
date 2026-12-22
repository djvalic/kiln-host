//! The printer object core of klippy/klippy.py's `Printer`: named
//! objects (add_object, lookup_object, lookup_objects), load_object with
//! a module registry, the event handler registry, `_read_config`'s order
//! and `_connect`'s config error text.
//!
//! Modules register in a `Registry` (Python name -> load_config /
//! load_config_prefix). A module klippy has but nobody registered stops
//! the load with a "not ported" error instead of being silently skipped.
//! A runtime port (kiln-host) registers its modules over the config shapes
//! under the same names (`override_module`) and calls the shape through
//! `Registry::shape`.
//!
//! Event handlers come in two kinds, in one list per event (klippy's
//! registration order): `Handler` gets the Printer, `CtxHandler` gets the
//! sender's context (`send_event_in`): the Printer at config time,
//! kiln-host's Host at runtime, nothing (`()`) for the toolhead's events.
//! Printer state (state_message, in_shutdown_state, run_result,
//! invoke_shutdown, request_exit) is klippy.py's.

use crate::configfile::{ConfigWrapper, PrinterConfig, Shared};
use crate::error::{Error, Result};
use crate::gcode_commands::GCodeCommands;
use crate::pins::PrinterPins;
use crate::py::PyVal;
use crate::pyconf::OrderedMap;
use serde_json::json;
use std::any::Any;
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

/// A printer object (klippy stores any Python object).
pub type Object = Rc<dyn Any>;

/// `load_config(config)` / `load_config_prefix(config)`
pub type LoadFn = fn(&mut Printer, &ConfigWrapper) -> Result<Object>;

/// `m.add_printer_objects(config)` (pins, mcu, toolhead)
pub type AddFn = fn(&mut Printer, &ConfigWrapper) -> Result<()>;

#[derive(Clone, Copy, Default)]
pub struct Module {
    pub load_config: Option<LoadFn>,
    pub load_config_prefix: Option<LoadFn>,
}

/// What `extras/<name>.py` (or `extras/<name>/__init__.py`) defines in
/// Python klippy, for modules not registered here.
#[derive(Clone, Copy)]
pub struct PyModule {
    pub name: &'static str,
    pub load_config: bool,
    pub load_config_prefix: bool,
}

/// Modules the printer can load, by klippy module name.
#[derive(Default)]
pub struct Registry {
    pub modules: HashMap<String, Module>,
    /// klippy's extras (every module Python klippy could import)
    pub python: HashMap<String, PyModule>,
    /// pins, mcu, toolhead in `_read_config`'s order
    pub before_sections: Vec<(&'static str, AddFn)>,
    pub after_sections: Vec<(&'static str, AddFn)>,
    /// the config shapes a runtime port registered over
    pub shapes: HashMap<String, Module>,
    pub add_shapes: Vec<(&'static str, AddFn)>,
    /// plugins' extras modules a runtime port registered over
    /// kiln_plugins::plugin_module's shapes (the loader asks `plugin`)
    pub plugins: HashMap<String, Module>,
}

impl Registry {
    // (not inlined: every module's registration would carry its own copy
    // of the HashMap insert; the registry is built once at startup)
    #[inline(never)]
    pub fn register(&mut self, name: &str, m: Module) {
        self.modules.insert(name.to_string(), m);
    }

    /// A runtime module in place of the config shape of the same name
    /// (the shape stays callable: `shape`)
    #[inline(never)]
    pub fn override_module(&mut self, name: &str, m: Module) {
        match self.modules.insert(name.to_string(), m) {
            Some(old) => {
                self.shapes.insert(name.to_string(), old);
            }
            None => panic!("override_module: no config shape '{name}'"),
        }
    }

    /// The same for an add_printer_objects step (pins, mcu, toolhead)
    pub fn override_add(&mut self, label: &'static str, f: AddFn) {
        for list in [&mut self.before_sections, &mut self.after_sections] {
            if let Some(e) = list.iter_mut().find(|(l, _)| *l == label) {
                self.add_shapes.push((label, e.1));
                e.1 = f;
                return;
            }
        }
        panic!("override_add: no config shape '{label}'");
    }

    /// The config shape a runtime module replaced
    pub fn shape(&self, name: &str) -> Module {
        *self.shapes.get(name).unwrap_or_else(|| panic!("no config shape '{name}' was overridden"))
    }

    /// A runtime module in place of a plugin module's config shape
    /// (kiln_plugins::plugin_module; the shape stays callable: `shape`).
    /// Also over the same name in `modules` (kiln-host's live replay
    /// registers a scenario's plugin modules there).
    pub fn override_plugin(&mut self, name: &str, m: Module) {
        let shape = crate::modules::kiln_plugins::plugin_module(name).unwrap_or_else(|| panic!("override_plugin: no plugin module '{name}'"));
        self.plugins.insert(name.to_string(), m);
        self.shapes.insert(name.to_string(), shape);
        if let Some(e) = self.modules.get_mut(name) {
            *e = m;
        }
    }

    /// A plugin's extras module: the runtime port, else kiln-config's shape
    pub fn plugin(&self, name: &str) -> Option<Module> {
        self.plugins.get(name).copied().or_else(|| crate::modules::kiln_plugins::plugin_module(name))
    }

    /// The add_printer_objects shape a runtime step replaced
    pub fn add_shape(&self, label: &str) -> AddFn {
        self.add_shapes.iter().find(|(l, _)| *l == label).map(|(_, f)| *f).unwrap_or_else(|| panic!("no add shape '{label}'"))
    }
}

/// An event handler: `callback(*params)`.
pub type Handler = Rc<dyn Fn(&mut Printer, &[EventArg]) -> Result<Option<Object>>>;

/// The objects klippy has without get_status (GetStatusWrapper: KeyError,
/// so a template sees Undefined; temperature_combined: "does not have a
/// status"): by module, the name's first word
pub const NO_STATUS: &[&str] = &[
    "gcode_io", "pins", "error_mcu", "aio_executor", "motion_queuing", "display_template", "template_evaluator",
    "force_move", "manual_stepper", "tmc_uart", "adc_temperature", "bme280", "ds18b20", "htu21d", "sht3x",
    "aht10", "lm75", "spi_temperature", "temperature_host", "temperature_mcu", "temperature_combined",
    "thermistor", "query_adc", "homing", "homing_override", "verify_heater", "pid_calibrate", "delayed_gcode",
    "pcb_fan_watch", "lis2dw", "resonance_tester", "input_shaper", "gcode_arcs", "respond", "statistics",
    "tuning_tower", "garbage_collection", "edge_trace", "bus",
    // stage 15
    "multi_pin", "axis_twist_compensation",
    // batch hw
    "adxl345", "lis3dh", "mpu9250", "icm20948", "bmi160", "static_pwm_clock", "tsl1401cl_filament_width_sensor",
    // batch hw2
    "adc_scaled", "ads1x1x", "sx1509",
    // the oracle's test modules without get_status (kiln/edge_u1.py,
    // edge_p.py, edge_v.py; stage 8 F: objects/list in set 8 f-owner-ui)
    "edge_u1", "edge_p", "edge_v",
];

/// Sensor factory modules whose module object (load_config's None) has no
/// status while their sensors ("temperature_host NAME", batch hw: "bme280
/// NAME" and the other I2C/1-wire sensors' objects) have get_status
const NO_STATUS_MODULE_ONLY: &[&str] = &["temperature_host", "temperature_combined", "bme280", "ds18b20", "htu21d", "sht3x", "aht10", "lm75"];

/// Whether klippy's object of this name has no get_status
pub fn has_no_status(name: &str) -> bool {
    if name == "gcode_macro" {
        return true;
    }
    let mut words = name.split(' ');
    let first = words.next().unwrap_or("");
    let named = words.next().is_some();
    if NO_STATUS_MODULE_ONLY.contains(&first) && named {
        return false;
    }
    // stage 15: endstop_phase's sections (EndstopPhase) have no status,
    // its module object (EndstopPhases) has
    if first == "endstop_phase" {
        return named;
    }
    NO_STATUS.contains(&first)
}

/// An event handler of a runtime port: gets the sender's context
pub type CtxHandler = Rc<dyn Fn(&mut dyn Any, &[EventArg]) -> Result<Option<Object>>>;

#[derive(Clone)]
pub enum EventHandler {
    Printer(Handler),
    Ctx(CtxHandler),
}

/// Log levels of the runtime log hook
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Level {
    Info,
    Warning,
    Error,
}

#[derive(Clone)]
pub enum EventArg {
    Val(PyVal),
    Obj(Object),
}

/// klippy.py `Printer`
pub struct Printer {
    pub shared: Rc<Shared>,
    objects: OrderedMap<Object>,
    event_handlers: HashMap<String, Vec<EventHandler>>,
    /// start_args (config_file, debuginput, ...)
    pub start_args: HashMap<String, String>,
    pub registry: Rc<Registry>,
    pub pconfig: Option<Rc<RefCell<PrinterConfig>>>,
    /// G-code command names (gcode.py's registry, for its config errors)
    pub gcode: GCodeCommands,
    /// webhooks.py's endpoints (WebHooks' registry, for its errors)
    pub webhooks: crate::webhooks::Endpoints,
    /// development aid: klippy's trace, to replay modules not ported
    #[cfg(feature = "test-harness")]
    pub replay: Option<Rc<crate::replay::Replay>>,
    /// klippy.py state_message / in_shutdown_state / run_result
    pub state_message: String,
    pub in_shutdown_state: bool,
    pub run_result: Option<&'static str>,
    /// the runtime port's config-time context (kiln-host's build state),
    /// for its modules' load functions
    pub host: Option<Rc<dyn Any>>,
    /// reactor.end() (request_exit)
    pub reactor_end: Option<Rc<dyn Fn()>>,
    /// the runtime log (logging.info/warning/error)
    pub log: Rc<dyn Fn(Level, &str)>,
    /// a runtime port sends klippy:ready itself, with its context, after
    /// the connect handlers (connect_checks' stand-in does nothing then)
    pub ready_by_runtime: bool,
    /// configfile.log_config, called after read_main_config when klippy
    /// has a log file (bglogger) in live mode
    pub log_config: Option<Rc<dyn Fn(&Printer, &ConfigWrapper)>>,
}

/// klippy.py message_ready
pub const MESSAGE_READY: &str = "Printer is ready";
/// klippy.py message_startup
pub const MESSAGE_STARTUP: &str =
    "\nPrinter is not ready\nThe klippy host software is attempting to connect.  Please\nretry in a few moments.\n";

pub const MESSAGE_RESTART: &str = "\nOnce the underlying issue is corrected, use the \"RESTART\"\ncommand to reload the config and restart the host software.\nPrinter is halted\n";

impl Printer {
    /// Printer.__init__ (gcode and webhooks add their early objects: here
    /// placeholders until the G-code layer registers real ones)
    pub fn new(registry: Rc<Registry>, start_args: HashMap<String, String>) -> Printer {
        let mut p = Printer {
            shared: Rc::new(Shared::default()),
            objects: OrderedMap::new(),
            event_handlers: HashMap::new(),
            start_args,
            registry,
            pconfig: None,
            gcode: GCodeCommands::new(),
            webhooks: crate::webhooks::Endpoints::new(),
            #[cfg(feature = "test-harness")]
            replay: None,
            state_message: MESSAGE_STARTUP.to_string(),
            in_shutdown_state: false,
            run_result: None,
            host: None,
            reactor_end: None,
            log: Rc::new(|_, _| {}),
            ready_by_runtime: false,
            log_config: None,
        };
        for n in ["gcode", "gcode_io", "webhooks"] {
            p.objects.insert(n, Rc::new(()));
        }
        p
    }

    pub fn get_start_args(&self) -> &HashMap<String, String> {
        &self.start_args
    }

    /// Printer.add_object
    pub fn add_object(&mut self, name: &str, obj: Object) -> Result<()> {
        self.shared.rec("add_object", vec![("name", json!(name))]);
        if self.objects.contains(name) {
            return Err(Error::config(format!("Printer object '{name}' already created")));
        }
        self.objects.insert(name, obj);
        Ok(())
    }

    /// Replace an object (Python code that assigns printer.objects[name]).
    pub fn set_object(&mut self, name: &str, obj: Object) {
        self.objects.insert(name, obj);
    }

    /// Printer.lookup_object without a default
    pub fn lookup_object(&self, name: &str) -> Result<Object> {
        match self.objects.get(name) {
            Some(o) => Ok(o.clone()),
            None => {
                self.shared.rec("lookup_missing", vec![("name", json!(name)), ("has_default", json!(false))]);
                Err(Error::config(format!("Unknown config object '{name}'")))
            }
        }
    }

    /// Printer.lookup_object(name, default): None when missing
    pub fn lookup_object_opt(&self, name: &str) -> Option<Object> {
        let o = self.objects.get(name).cloned();
        if o.is_none() {
            self.shared.rec("lookup_missing", vec![("name", json!(name)), ("has_default", json!(true))]);
        }
        o
    }

    /// lookup_object and downcast (a wrong type is a port bug)
    pub fn lookup<T: 'static>(&self, name: &str) -> Result<Rc<T>> {
        let o = self.lookup_object(name)?;
        o.downcast::<T>().map_err(|_| Error::internal("TypeError", format!("printer object '{name}' has another type")))
    }

    pub fn has_object(&self, name: &str) -> bool {
        self.objects.contains(name)
    }

    /// Printer.lookup_objects(module)
    pub fn lookup_objects(&self, module: Option<&str>) -> Vec<(String, Object)> {
        let all = self.objects.iter().map(|(k, v)| (k.clone(), v.clone()));
        let Some(module) = module else { return all.collect() };
        let prefix = format!("{module} ");
        let mut objs: Vec<(String, Object)> = all.filter(|(n, _)| n.starts_with(&prefix)).collect();
        if let Some(o) = self.objects.get(module) {
            objs.insert(0, (module.to_string(), o.clone()));
        }
        objs
    }

    pub fn object_names(&self) -> Vec<String> {
        self.objects.keys().cloned().collect()
    }

    /// Printer.load_object(config, section): Err if the module is missing
    pub fn load_object(&mut self, config: &ConfigWrapper, section: &str) -> Result<Object> {
        self.load_object_inner(config, section, false).map(|o| o.unwrap())
    }

    /// Printer.load_object(config, section, None)
    pub fn load_object_opt(&mut self, config: &ConfigWrapper, section: &str) -> Result<Option<Object>> {
        self.load_object_inner(config, section, true)
    }

    fn load_object_inner(&mut self, config: &ConfigWrapper, section: &str, has_default: bool) -> Result<Option<Object>> {
        let loaded = self.objects.contains(section);
        let i = self.shared.rec(
            "load",
            vec![("sec", json!(section)), ("has_default", json!(has_default)), ("loaded", json!(loaded))],
        );
        if let Some(o) = self.objects.get(section) {
            return Ok(Some(o.clone()));
        }
        self.shared.trace.borrow_mut().ctx.push(section.to_string());
        let r = self.load_module(config, section, has_default);
        // a refusal names the innermost section and where it is
        let r = r.map_err(|e| e.locate(section, config.origin(section).as_deref()));
        self.shared.trace.borrow_mut().ctx.pop();
        match &r {
            Err(e) => self.shared.trace.borrow_mut().set(i, "err", json!(e.msg)),
            Ok(_) => {
                let found = self.objects.contains(section);
                self.shared.trace.borrow_mut().set(i, "found", json!(found));
                self.shared.rec("end_load", vec![("sec", json!(section)), ("found", json!(found))]);
            }
        }
        r
    }

    fn load_module(&mut self, config: &ConfigWrapper, section: &str, has_default: bool) -> Result<Option<Object>> {
        let parts: Vec<&str> = section.split(crate::py::isspace).filter(|s| !s.is_empty()).collect();
        let module_name = parts.first().copied().unwrap_or("");
        let prefix = parts.len() > 1;
        let unable = || Error::config(format!("Unable to load module '{section}'"));
        let reg = self.registry.clone();
        let init = match reg.modules.get(module_name) {
            Some(m) => {
                if prefix { m.load_config_prefix } else { m.load_config }
            }
            None => match reg.python.get(module_name) {
                None => None,
                Some(pm) => {
                    let has = if prefix { pm.load_config_prefix } else { pm.load_config };
                    if has {
                        #[cfg(feature = "test-harness")]
                        if let Some(rp) = self.replay.clone()
                            && rp.has_block(section)
                        {
                            let obj = rp.run_block(self, config, section)?;
                            self.objects.insert(section, obj.clone());
                            return Ok(Some(obj));
                        }
                        return Err(Error::not_ported(&format!("klippy module '{module_name}'")));
                    }
                    None
                }
            },
        };
        let Some(init) = init else {
            return if has_default { Ok(None) } else { Err(unable()) };
        };
        let obj = init(self, &config.getsection(section))?;
        self.objects.insert(section, obj.clone());
        Ok(Some(obj))
    }

    /// Printer.register_event_handler
    pub fn register_event_handler(&mut self, event: &str, cb: Handler) {
        self.event_handlers.entry(event.to_string()).or_default().push(EventHandler::Printer(cb));
    }

    /// Printer.register_event_handler for a runtime port's handler
    pub fn register_ctx_event_handler(&mut self, event: &str, cb: CtxHandler) {
        self.event_handlers.entry(event.to_string()).or_default().push(EventHandler::Ctx(cb));
    }

    /// The handlers of an event, in registration order
    pub fn event_handlers(&self, event: &str) -> Vec<EventHandler> {
        self.event_handlers.get(event).cloned().unwrap_or_default()
    }

    /// Printer.send_event: every handler's result (CtxHandlers get the
    /// Printer as their context)
    pub fn send_event(&mut self, event: &str, params: &[EventArg]) -> Result<Vec<Option<Object>>> {
        if self.ready_by_runtime && event == "klippy:ready" {
            return Ok(Vec::new());
        }
        send_event_in(self, |p| p, event, params)
    }

    /// logging.info/warning/error through the runtime's log
    pub fn log(&self, level: Level, msg: &str) {
        (self.log)(level, msg)
    }

    /// Printer._set_state
    pub fn set_state(&mut self, msg: &str) {
        if self.state_message == MESSAGE_READY || self.state_message == MESSAGE_STARTUP {
            self.state_message = msg.to_string();
        }
        if msg != MESSAGE_READY && self.start_args.contains_key("debuginput") {
            self.request_exit("error_exit");
        }
    }

    /// Printer.update_error_msg
    pub fn update_error_msg(&mut self, oldmsg: &str, newmsg: &str) {
        let special = |m: &str| m == MESSAGE_READY || m == MESSAGE_STARTUP;
        if self.state_message != oldmsg || special(&self.state_message) || special(newmsg) {
            return;
        }
        self.state_message = newmsg.to_string();
        self.log(Level::Error, newmsg);
    }

    /// Printer.request_exit
    pub fn request_exit(&mut self, result: &'static str) {
        if self.run_result.is_none() {
            self.run_result = Some(result);
        }
        if let Some(end) = self.reactor_end.clone() {
            end();
        }
    }

    pub fn has_event_handlers(&self, event: &str) -> usize {
        self.event_handlers.get(event).map(|v| v.len()).unwrap_or(0)
    }

    /// The "pins" object
    pub fn pins(&self) -> Result<Rc<RefCell<PrinterPins>>> {
        self.lookup::<RefCell<PrinterPins>>("pins")
    }

    /// PrinterPins.setup_pin: the chip's pin object
    pub fn setup_pin(&mut self, pin_type: &str, pin_desc: &str) -> Result<Object> {
        let pins = self.pins()?;
        let params = pins.borrow_mut().setup_pin_params(&self.shared, pin_type, pin_desc)?;
        let i = self.shared.trace.borrow().ops.len().wrapping_sub(1);
        let r = params.chip.setup_pin(pin_type, &params);
        if let Err(e) = &r {
            self.shared.trace.borrow_mut().set(i, "err", json!(e.msg));
        }
        let obj = r?;
        params.chip.clone().after_setup(self, &obj)?;
        Ok(obj)
    }

    /// PrinterPins.lookup_pin
    pub fn lookup_pin(&mut self, pin_desc: &str, can_invert: bool, can_pullup: bool, share_type: Option<&str>) -> Result<crate::pins::PinParams> {
        let pins = self.pins()?;
        let r = pins.borrow_mut().lookup_pin(&self.shared, pin_desc, can_invert, can_pullup, share_type);
        r
    }

    /// gcode.register_command(cmd, func)
    pub fn register_command(&mut self, cmd: &str) -> Result<()> {
        self.gcode.register_command(&self.shared, cmd, false, false)
    }

    /// gcode.register_command(cmd, func, when_not_ready=True)
    pub fn register_command_not_ready(&mut self, cmd: &str) -> Result<()> {
        self.gcode.register_command(&self.shared, cmd, false, true)
    }

    /// gcode.register_command(cmd, None)
    pub fn unregister_command(&mut self, cmd: &str) -> Result<()> {
        self.gcode.register_command(&self.shared, cmd, true, false)
    }

    /// gcode.register_mux_command(cmd, key, value, func)
    pub fn register_mux_command(&mut self, cmd: &str, key: &str, value: impl Into<PyVal>) -> Result<()> {
        self.gcode.register_mux_command(&self.shared, cmd, key, &value.into())
    }

    /// webhooks.register_endpoint(path, callback)
    pub fn register_endpoint(&mut self, path: &str) -> Result<()> {
        self.webhooks.register_endpoint(&self.shared, path)
    }

    /// webhooks.register_mux_endpoint(path, key, value, callback)
    pub fn register_mux_endpoint(&mut self, path: &str, key: &str, value: impl Into<PyVal>) -> Result<()> {
        self.webhooks.register_mux_endpoint(&self.shared, path, key, &value.into())
    }

    /// The "configfile" object
    pub fn configfile(&self) -> Rc<RefCell<PrinterConfig>> {
        self.pconfig.clone().expect("configfile")
    }

    /// Printer._read_config
    pub fn read_config(&mut self) -> Result<ConfigWrapper> {
        self.shared.set_phase("read");
        let pconfig = Rc::new(RefCell::new(PrinterConfig::new(self.shared.clone())));
        self.objects.insert("configfile", pconfig.clone());
        self.pconfig = Some(pconfig.clone());
        // PrinterConfig.__init__: SAVE_CONFIG (before the trace starts)
        self.gcode.register_untraced("SAVE_CONFIG")?;
        let filename = self.start_args.get("config_file").cloned().unwrap_or_default();
        // Kiln's patch 0009: ad5x_plugins.before_config_read first
        crate::modules::kiln_plugins::before_config_read(&filename, &|l, m| self.log(l, m));
        let config = pconfig.borrow_mut().read_main_config(&filename)?;
        // `if self.bglogger is not None: pconfig.log_config(config)`
        if let Some(f) = self.log_config.clone() {
            f(self, &config);
        }
        self.shared.set_phase("load");
        let reg = self.registry.clone();
        for (label, f) in &reg.before_sections {
            self.add_printer_objects(label, *f, &config)?;
        }
        for section_config in config.get_prefix_sections("") {
            self.load_object_opt(&config, section_config.get_name())?;
        }
        for (label, f) in &reg.after_sections {
            self.add_printer_objects(label, *f, &config)?;
        }
        #[cfg(feature = "test-harness")]
        if let Some(rp) = self.replay.clone() {
            // modules klippy adds after the sections that aren't ported
            for label in rp.add_blocks() {
                if !reg.after_sections.iter().any(|(l, _)| *l == label) && !reg.before_sections.iter().any(|(l, _)| *l == label) {
                    self.shared.rec("begin_add_printer_objects", vec![("module", json!(label))]);
                    self.shared.trace.borrow_mut().ctx.push(format!("<{label}>"));
                    let r = rp.run_add_block(self, &config, &label);
                    self.shared.trace.borrow_mut().ctx.pop();
                    self.shared.rec("end_add_printer_objects", vec![("module", json!(label))]);
                    r?;
                }
            }
        }
        let names = self.object_names();
        self.shared.set_phase("check_unused");
        pconfig.borrow_mut().check_unused_options(&config, &names)?;
        self.shared.set_phase("connect");
        Ok(config)
    }

    fn add_printer_objects(&mut self, label: &str, f: AddFn, config: &ConfigWrapper) -> Result<()> {
        self.shared.rec("begin_add_printer_objects", vec![("module", json!(label))]);
        self.shared.trace.borrow_mut().ctx.push(format!("<{label}>"));
        let r = f(self, config);
        self.shared.trace.borrow_mut().ctx.pop();
        self.shared.rec("end_add_printer_objects", vec![("module", json!(label))]);
        r
    }

    /// The config part of Printer._connect: `_read_config`, then
    /// "klippy:mcu_identify" and the "klippy:connect" handlers. The error
    /// text is what klippy puts first in its state message.
    pub fn connect(&mut self) -> std::result::Result<(), Error> {
        self.read_config()?;
        connect_events(self, |p| p)
    }

    /// config_trace.py's result and ops (kiln-config-check --json)
    pub fn trace_json(&self, res: &Result<()>, tool: &str) -> serde_json::Value {
        use crate::error::ErrorKind;
        use serde_json::Value as Json;
        let shared = &self.shared;
        let warnings: Vec<String> =
            shared.warnings.borrow().status.iter().map(|w| w["message"].as_str().unwrap_or("").to_string()).collect();
        let log_warnings: Vec<(&str, String)> = shared.warnings.borrow().log.clone();
        let (mut error, mut internal, mut not_ported, mut ready) = (Json::Null, Json::Null, Json::Null, Json::Null);
        if let Err(e) = res {
            match &e.kind {
                ErrorKind::Config | ErrorKind::Pins => error = json!(e.state_text()),
                ErrorKind::NotPorted => not_ported = json!(e.msg),
                ErrorKind::Ready => ready = json!(e.state_text()),
                _ => internal = json!(e.state_text()),
            }
        }
        let status: Vec<Json> = shared.warnings.borrow().status.clone();
        json!({
            "format": "kiln-edge-config-trace 1",
            "tool": tool,
            "result": {
                "error": error,
                "internal_error": internal,
                "not_ported": not_ported,
                "ready_error": ready,
                "error_phase": if res.is_err() { json!(shared.phase.get()) } else { Json::Null },
                "warnings": warnings,
                "status_warnings": status,
                "log_warnings": log_warnings.iter().map(|(p, m)| json!({"phase": p, "msg": m})).collect::<Vec<_>>(),
                "phase": shared.phase.get(),
            },
            "ops": shared.trace.borrow().ops,
        })
    }
}

/// One handler with the sender's context
fn call_handler<C: Any>(cx: &mut C, printer: fn(&mut C) -> &mut Printer, h: &EventHandler, params: &[EventArg]) -> Result<Option<Object>> {
    match h {
        EventHandler::Printer(h) => h(printer(cx), params),
        EventHandler::Ctx(h) => h(cx, params),
    }
}

/// Printer.send_event from a context that holds the Printer (`printer`
/// reaches it): Handlers get the Printer, CtxHandlers the context.
pub fn send_event_in<C: Any>(
    cx: &mut C,
    printer: fn(&mut C) -> &mut Printer,
    event: &str,
    params: &[EventArg],
) -> Result<Vec<Option<Object>>> {
    let hs = printer(cx).event_handlers(event);
    let mut out = Vec::new();
    for h in &hs {
        out.push(call_handler(cx, printer, h, params)?);
    }
    Ok(out)
}

/// Printer._connect after _read_config: "klippy:mcu_identify", then the
/// "klippy:connect" handlers while the state is still the startup one.
pub fn connect_events<C: Any>(cx: &mut C, printer: fn(&mut C) -> &mut Printer) -> Result<()> {
    send_event_in(cx, printer, "klippy:mcu_identify", &[])?;
    // the connect-phase checks of the MCU port (connect_checks.rs)
    crate::connect_checks::connect(printer(cx))?;
    for h in printer(cx).event_handlers("klippy:connect") {
        if printer(cx).state_message != MESSAGE_STARTUP {
            return Ok(());
        }
        call_handler(cx, printer, &h, &[])?;
    }
    Ok(())
}

/// Printer.invoke_shutdown(msg): the klippy:shutdown handlers, then
/// klippy:analyze_shutdown(msg, details); a failing handler is logged.
pub fn invoke_shutdown_in<C: Any>(cx: &mut C, printer: fn(&mut C) -> &mut Printer, msg: &str) {
    invoke_shutdown_details_in(cx, printer, msg, EventArg::Val(PyVal::Repr("{}".to_string())))
}

/// Printer.invoke_shutdown(msg, details) (details: an MCU's shutdown, as
/// the runtime passes it)
pub fn invoke_shutdown_details_in<C: Any>(cx: &mut C, printer: fn(&mut C) -> &mut Printer, msg: &str, details: EventArg) {
    let p = printer(cx);
    if p.in_shutdown_state {
        return;
    }
    p.log(Level::Error, &format!("Transition to shutdown state: {msg}"));
    p.in_shutdown_state = true;
    p.set_state(msg);
    for h in printer(cx).event_handlers("klippy:shutdown") {
        if call_handler(cx, printer, &h, &[]).is_err() {
            // logging.exception (the traceback is Python's)
            printer(cx).log(Level::Error, "Exception during shutdown handler");
        }
    }
    let args = [EventArg::Val(PyVal::Str(msg.to_string())), details];
    for h in printer(cx).event_handlers("klippy:analyze_shutdown") {
        if call_handler(cx, printer, &h, &args).is_err() {
            printer(cx).log(Level::Error, "Exception in analyze_shutdown handler");
        }
    }
}
