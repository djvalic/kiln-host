//! Config shapes of klippy/stepper.py (PrinterStepper, parse_step_distance,
//! GenericPrinterRail, LookupRail, LookupMultiRail) and the stepper
//! registration helpers (stepper_enable, force_move, motion_report), plus
//! mcu.py's endstop stepper bookkeeping (TriggerDispatch.add_stepper).

use crate::configfile::ConfigWrapper;
use crate::error::{Error, ErrorKind, Result};
use crate::modules::core::McuPin;
use crate::pins::{PinParams, PrinterPins};
use crate::printer::{Object, Printer};
use crate::py::PyVal;
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

/// An endstop that knows its own position (probe.py's
/// ProbeEndstopWrapper has get_position_endstop): a pin chip whose
/// endstops have a position returns this from setup_pin.
pub struct VirtualEndstop {
    pub position_endstop: f64,
    /// the object the chip made, for its own use
    pub inner: Option<Object>,
}

/// Per-printer state Python keeps inside shared dicts and objects: the
/// "class" stored in a shared pin's pin_params (stepper_enable's shared
/// enable line, tmc_uart's shared uart) and each MCU endstop's trsyncs.
#[derive(Default)]
pub struct MotionState {
    /// share name ("chip:pin") -> pin_params['class']
    pub pin_class: HashMap<String, Object>,
    /// endstop object address -> [(mcu, [stepper names])]
    pub trsyncs: HashMap<usize, Vec<(String, Vec<String>)>>,
    /// every MCU_stepper in creation order, with its stepper_enable pin
    /// (a StepperEnablePin, shared by the steppers of one enable line)
    pub steppers: Vec<(Rc<McuStepper>, Object)>,
    /// the MCU objects of steppers and rails in creation order (each
    /// registers its MCU config callback in its constructor, so this is
    /// the callback order on each MCU)
    pub mcu_objects: Vec<MotionObj>,
}

/// One entry of MotionState.mcu_objects
#[derive(Clone)]
pub enum MotionObj {
    /// MCU_stepper.__init__ (MotionState.steppers[i]; its enable pin's
    /// MCU_digital_out follows it)
    Stepper(usize),
    /// a new endstop (setup_pin 'endstop': an MCU_endstop and its
    /// TriggerDispatch's first MCU_trsync, on the endstop's MCU) and the
    /// name it registers with query_endstops (GenericPrinterRail.
    /// lookup_endstop does; None: not registered, e.g. a probe's)
    Endstop(Object, Option<String>),
    /// TriggerDispatch.add_stepper: a new MCU_trsync for the endstop on
    /// this MCU
    Trsync(Object, String),
}

impl MotionState {
    /// The endstop's trsyncs (TriggerDispatch._trsyncs): (MCU, stepper
    /// names) in order, the endstop's own MCU first
    pub fn trsyncs_of(&self, endstop: &Object) -> Vec<(String, Vec<String>)> {
        self.trsyncs.get(&obj_key(endstop)).cloned().unwrap_or_default()
    }
}

thread_local! {
    static STATE: RefCell<HashMap<usize, Rc<RefCell<MotionState>>>> = RefCell::new(HashMap::new());
}

/// A printer's end (kiln-host's restart loop makes a new Printer in the
/// same process): its MotionState goes, so a later Printer that gets the
/// same address never sees it
pub fn forget(p: &Printer) {
    let key = Rc::as_ptr(&p.shared) as usize;
    STATE.with(|s| s.borrow_mut().remove(&key));
}

/// The printer's MotionState.
pub fn state(p: &Printer) -> Rc<RefCell<MotionState>> {
    let key = Rc::as_ptr(&p.shared) as usize;
    STATE.with(|s| s.borrow_mut().entry(key).or_default().clone())
}

fn obj_key(o: &Object) -> usize {
    Rc::as_ptr(o) as *const () as usize
}

/// pins.PrinterPins.lookup_pin without a trace record (a lookup made
/// inside a call that is already recorded, as config_trace.py's guard).
pub fn lookup_pin_quiet(pins: &mut PrinterPins, pin_desc: &str, can_invert: bool, can_pullup: bool, share_type: Option<&str>) -> Result<PinParams> {
    let mut pin_params = pins.parse_pin(pin_desc, can_invert, can_pullup)?;
    let pin = pin_params.pin.clone();
    let share_name = format!("{}:{}", pin_params.chip_name, pin);
    if let Some(share) = pins.active_pins.get(&share_name) {
        if pins.allow_multi_use_pins.contains_key(&share_name) {
        } else if share_type.is_none() || share_type != share.share_type.as_deref() {
            return Err(Error::pins(format!("pin {pin} used multiple times in config")));
        } else if pin_params.invert != share.invert || pin_params.pullup != share.pullup {
            return Err(Error::pins(format!("Shared pin {pin} must have same polarity")));
        }
        return Ok(share.clone());
    }
    pin_params.share_type = share_type.map(str::to_string);
    pins.active_pins.insert(share_name, pin_params.clone());
    Ok(pin_params)
}

/// stepper.MCU_stepper (what the config gives it)
pub struct McuStepper {
    pub name: String,
    pub mcu: String,
    pub step_pin: String,
    pub invert_step: i64,
    pub dir_pin: String,
    pub invert_dir: i64,
    pub rotation_dist: f64,
    pub steps_per_rotation: f64,
    pub step_pulse_duration: Option<f64>,
    pub units_in_radians: bool,
}

impl McuStepper {
    /// MCU_stepper.get_name
    pub fn get_name(&self, short: bool) -> String {
        if short && self.name.starts_with("stepper") {
            return self.name.chars().skip(8).collect();
        }
        self.name.clone()
    }
}

// stepper.parse_gear_ratio
fn parse_gear_ratio(config: &ConfigWrapper, note_valid: bool) -> Result<f64> {
    let gr = config
        .getlists("gear_ratio")
        .d(PyVal::Tuple(vec![]))
        .seps(&[":", ","])
        .count(2)
        .parser(crate::ListParser::Float)
        .note_valid(note_valid)
        .val()?;
    let mut result = 1.0f64;
    for pair in gr.items().unwrap_or(&[]) {
        let it = pair.items().unwrap_or(&[]);
        let g1 = it.first().and_then(PyVal::as_f64).unwrap_or(0.0);
        let g2 = it.get(1).and_then(PyVal::as_f64).unwrap_or(0.0);
        if g2 == 0.0 {
            return Err(Error::internal("ZeroDivisionError", "division by zero"));
        }
        result *= g1 / g2;
    }
    Ok(result)
}

/// stepper.parse_step_distance: (rotation_dist, steps_per_rotation)
pub fn parse_step_distance(config: &ConfigWrapper, units_in_radians: Option<bool>, note_valid: bool) -> Result<(f64, f64)> {
    let units_in_radians = match units_in_radians {
        Some(u) => u,
        None => {
            let rd = config.get("rotation_distance").none().nv().val()?;
            let gr = config.get("gear_ratio").none().nv().val()?;
            rd.is_none() && !gr.is_none()
        }
    };
    let rotation_dist = if units_in_radians {
        config.get("gear_ratio").note_valid(note_valid).val()?;
        2.0 * std::f64::consts::PI
    } else {
        config.getfloat("rotation_distance").above(0.0).note_valid(note_valid).f()?
    };
    let microsteps = config.getint("microsteps").minval(1).note_valid(note_valid).i()?;
    let full_steps = config.getint("full_steps_per_rotation").d(200).minval(1).note_valid(note_valid).i()?;
    if full_steps % 4 != 0 {
        return Err(Error::config(format!("full_steps_per_rotation invalid in section '{}'", config.get_name())));
    }
    let gearing = parse_gear_ratio(config, note_valid)?;
    Ok((rotation_dist, (full_steps * microsteps) as f64 * gearing))
}

/// stepper.PrinterStepper
pub fn printer_stepper(p: &mut Printer, config: &ConfigWrapper, units_in_radians: bool) -> Result<Rc<McuStepper>> {
    let step_pin = config.get("step_pin").s()?;
    let step = p.lookup_pin(&step_pin, true, false, None)?;
    let dir_pin = config.get("dir_pin").s()?;
    let dir = p.lookup_pin(&dir_pin, true, false, None)?;
    let (rotation_dist, steps_per_rotation) = parse_step_distance(config, Some(units_in_radians), true)?;
    let step_pulse_duration = config.getfloat("step_pulse_duration").none().minval(0.0).maxval(0.001).of()?;
    // MCU_stepper.__init__ (mcu.create_oid() on the step pin's chip)
    crate::pins::multi_pin_attr(&step, "create_oid")?;
    if dir.chip_name != step.chip_name {
        return Err(Error::config("Stepper dir pin must be on same mcu as step pin"));
    }
    crate::connect_checks::register_config_callback(
        &*step.chip,
        crate::connect_checks::Callback::Cmd(format!("config_stepper step_pin={} dir_pin={}", step.pin, dir.pin)),
    );
    p.load_object(config, "motion_queuing")?;
    let s = Rc::new(McuStepper {
        name: config.get_name().to_string(),
        mcu: step.chip_name.clone(),
        step_pin: step.pin.clone(),
        invert_step: step.invert,
        dir_pin: dir.pin.clone(),
        invert_dir: dir.invert,
        rotation_dist,
        steps_per_rotation,
        step_pulse_duration,
        units_in_radians,
    });
    // Register with helper modules
    p.load_object(config, "stepper_enable")?;
    let enable = stepper_enable_register_stepper(p, config, &s)?;
    {
        let st = state(p);
        let mut st = st.borrow_mut();
        let i = st.steppers.len();
        st.steppers.push((s.clone(), enable));
        st.mcu_objects.push(MotionObj::Stepper(i));
    }
    let fm = p.load_object(config, "force_move")?;
    force_move_register_stepper(p, &fm, &s)?;
    p.load_object(config, "motion_report")?;
    // motion_report.register_stepper: DumpStepper's mux endpoint
    p.register_mux_endpoint("motion_report/dump_stepper", "name", s.name.as_str())?;
    Ok(s)
}

/// stepper_enable.StepperEnablePin
pub struct StepperEnablePin {
    pub mcu_enable: Option<Object>,
    pub enable_count: i64,
}

// stepper_enable.setup_enable_pin
fn setup_enable_pin(p: &mut Printer, pin: Option<String>) -> Result<Object> {
    let Some(pin) = pin else {
        return Ok(Rc::new(StepperEnablePin { mcu_enable: None, enable_count: 9999 }));
    };
    let params = p.lookup_pin(&pin, true, false, Some("stepper_enable"))?;
    let share = format!("{}:{}", params.chip_name, params.pin);
    let st = state(p);
    if let Some(e) = st.borrow().pin_class.get(&share) {
        return Ok(e.clone());
    }
    let mcu_enable = params.chip.setup_pin("digital_out", &params)?;
    crate::connect_checks::setup_max_duration(&mcu_enable, 0.);
    let e: Object = Rc::new(StepperEnablePin { mcu_enable: Some(mcu_enable), enable_count: 0 });
    st.borrow_mut().pin_class.insert(share, e.clone());
    Ok(e)
}

// stepper_enable.PrinterStepperEnable.register_stepper: the enable pin
fn stepper_enable_register_stepper(p: &mut Printer, config: &ConfigWrapper, s: &McuStepper) -> Result<Object> {
    p.register_mux_command("SET_STEPPER_ENABLE", "STEPPER", s.name.as_str())?;
    let pin = config.get("enable_pin").none().os()?;
    setup_enable_pin(p, pin)
}

/// force_move.ForceMove
pub struct ForceMove {
    pub enable_force_move: bool,
}

// force_move.ForceMove.register_stepper
fn force_move_register_stepper(p: &mut Printer, fm: &Object, s: &McuStepper) -> Result<()> {
    let enabled = fm.downcast_ref::<ForceMove>().map(|f| f.enable_force_move).unwrap_or(false);
    p.register_mux_command("STEPPER_BUZZ", "STEPPER", s.name.as_str())?;
    if enabled {
        p.register_mux_command("FORCE_MOVE", "STEPPER", s.name.as_str())?;
    }
    Ok(())
}

/// mcu.MCU_endstop.add_stepper (TriggerDispatch.add_stepper): the
/// multi-mcu shared axis check. Other endstop objects keep their own.
pub fn endstop_add_stepper(p: &Printer, endstop: &Object, s: &McuStepper) -> Result<()> {
    let Some(pin) = endstop.downcast_ref::<McuPin>() else { return Ok(()) };
    let st = state(p);
    let mut st = st.borrow_mut();
    let st = &mut *st;
    let trs = st.trsyncs.entry(obj_key(endstop)).or_insert_with(|| vec![(pin.mcu.clone(), Vec::new())]);
    let idx = match trs.iter().position(|(m, _)| *m == s.mcu) {
        Some(i) => i,
        None => {
            trs.push((s.mcu.clone(), Vec::new()));
            st.mcu_objects.push(MotionObj::Trsync(endstop.clone(), s.mcu.clone()));
            trs.len() - 1
        }
    };
    if !trs[idx].1.contains(&s.name) {
        trs[idx].1.push(s.name.clone());
    }
    let sname = &s.name;
    if sname.starts_with("stepper_") {
        let prefix: String = sname.chars().take(9).collect();
        for (i, (_, steppers)) in trs.iter().enumerate() {
            if i != idx && steppers.iter().any(|n| n.starts_with(&prefix)) {
                return Err(Error::config("Multi-mcu homing not supported on multi-mcu shared axis"));
            }
        }
    }
    Ok(())
}

struct EndstopEntry {
    endstop: Object,
    invert: i64,
    pullup: i64,
}

/// stepper.GenericPrinterRail
pub struct PrinterRail {
    pub name: String,
    pub units_in_radians: bool,
    pub steppers: Vec<Rc<McuStepper>>,
    pub endstops: Vec<(Object, String)>,
    endstop_map: HashMap<String, EndstopEntry>,
    pub endstop_pin: String,
    pub position_endstop: f64,
    pub position_min: f64,
    pub position_max: f64,
    pub homing_speed: f64,
    pub second_homing_speed: f64,
    pub homing_retract_speed: f64,
    pub homing_retract_dist: f64,
    pub homing_positive_dir: bool,
}

impl PrinterRail {
    // stepper.GenericPrinterRail.__init__
    pub fn new(p: &mut Printer, config: &ConfigWrapper, need_position_minmax: bool, default_position_endstop: Option<f64>, units_in_radians: bool) -> Result<PrinterRail> {
        let name = config.get_name().to_string();
        let endstop_pin = config.get("endstop_pin").s()?;
        p.load_object(config, "query_endstops")?;
        let mut rail = PrinterRail {
            name: name.clone(),
            units_in_radians,
            steppers: Vec::new(),
            endstops: Vec::new(),
            endstop_map: HashMap::new(),
            endstop_pin: endstop_pin.clone(),
            position_endstop: 0.0,
            position_min: 0.0,
            position_max: 0.0,
            homing_speed: 0.0,
            second_homing_speed: 0.0,
            homing_retract_speed: 0.0,
            homing_retract_dist: 0.0,
            homing_positive_dir: false,
        };
        let mcu_endstop = rail.lookup_endstop(p, &endstop_pin, &name)?;
        rail.position_endstop = if let Some(v) = mcu_endstop.downcast_ref::<VirtualEndstop>() {
            v.position_endstop
        } else if let Some(d) = default_position_endstop {
            config.getfloat("position_endstop").d(d).f()?
        } else {
            config.getfloat("position_endstop").f()?
        };
        if need_position_minmax {
            rail.position_min = config.getfloat("position_min").d(0.0).f()?;
            rail.position_max = config.getfloat("position_max").above(rail.position_min).f()?;
        } else {
            rail.position_min = 0.0;
            rail.position_max = rail.position_endstop;
        }
        let pe = rail.position_endstop;
        if pe < rail.position_min || pe > rail.position_max {
            return Err(Error::config(format!(
                "position_endstop in section '{name}' must be between position_min and position_max"
            )));
        }
        rail.homing_speed = config.getfloat("homing_speed").d(5.0).above(0.0).f()?;
        rail.second_homing_speed = config.getfloat("second_homing_speed").d(rail.homing_speed / 2.0).above(0.0).f()?;
        rail.homing_retract_speed = config.getfloat("homing_retract_speed").d(rail.homing_speed).above(0.0).f()?;
        rail.homing_retract_dist = config.getfloat("homing_retract_dist").d(5.0).minval(0.0).f()?;
        let hpd = config.getboolean("homing_positive_dir").none().val()?;
        if hpd.is_none() {
            let axis_len = rail.position_max - rail.position_min;
            if pe <= rail.position_min + axis_len / 4.0 {
                rail.homing_positive_dir = false;
            } else if pe >= rail.position_max - axis_len / 4.0 {
                rail.homing_positive_dir = true;
            } else {
                return Err(Error::config(format!("Unable to infer homing_positive_dir in section '{name}'")));
            }
            config.getboolean("homing_positive_dir").d(rail.homing_positive_dir).val()?;
        } else {
            rail.homing_positive_dir = hpd.truthy();
            if (rail.homing_positive_dir && pe == rail.position_min) || (!rail.homing_positive_dir && pe == rail.position_max) {
                return Err(Error::config(format!("Invalid homing_positive_dir / position_endstop in '{name}'")));
            }
        }
        Ok(rail)
    }

    /// GenericPrinterRail.get_name
    pub fn get_name(&self, short: bool) -> String {
        if short {
            if self.name.starts_with("stepper") {
                return self.name.chars().skip(8).collect();
            }
            return self.name.split(crate::py::isspace).filter(|s| !s.is_empty()).last().unwrap_or("").to_string();
        }
        self.name.clone()
    }

    // stepper.GenericPrinterRail.lookup_endstop
    fn lookup_endstop(&mut self, p: &mut Printer, endstop_pin: &str, name: &str) -> Result<Object> {
        let pin_params = p.pins()?.borrow().parse_pin(endstop_pin, true, true)?;
        let pin_name = format!("{}:{}", pin_params.chip_name, pin_params.pin);
        if let Some(e) = self.endstop_map.get(&pin_name) {
            if pin_params.invert != e.invert || pin_params.pullup != e.pullup {
                return Err(Error::config(format!(
                    "Printer rail {} shared endstop pin {pin_name} must specify the same pullup/invert settings",
                    self.get_name(false)
                )));
            }
            return Ok(e.endstop.clone());
        }
        let mcu_endstop = p.setup_pin("endstop", endstop_pin)?;
        // (query_endstops.register_endstop(mcu_endstop, name))
        state(p).borrow_mut().mcu_objects.push(MotionObj::Endstop(mcu_endstop.clone(), Some(name.to_string())));
        self.endstop_map.insert(pin_name, EndstopEntry { endstop: mcu_endstop.clone(), invert: pin_params.invert, pullup: pin_params.pullup });
        self.endstops.push((mcu_endstop.clone(), name.to_string()));
        Ok(mcu_endstop)
    }

    // stepper.GenericPrinterRail.add_stepper
    pub fn add_stepper(&mut self, p: &mut Printer, stepper: Rc<McuStepper>, endstop_pin: Option<String>, endstop_name: Option<&str>) -> Result<()> {
        self.steppers.push(stepper.clone());
        let mcu_endstop = match endstop_pin {
            Some(pin) => {
                let n = endstop_name.map(str::to_string).unwrap_or_else(|| stepper.get_name(true));
                self.lookup_endstop(p, &pin, &n)?
            }
            None => {
                let (pin, name) = (self.endstop_pin.clone(), self.name.clone());
                self.lookup_endstop(p, &pin, &name)?
            }
        };
        endstop_add_stepper(p, &mcu_endstop, &stepper)
    }

    // stepper.GenericPrinterRail.add_stepper_from_config
    pub fn add_stepper_from_config(&mut self, p: &mut Printer, config: &ConfigWrapper) -> Result<()> {
        let stepper = printer_stepper(p, config, self.units_in_radians)?;
        let pin = config.get("endstop_pin").none().os()?;
        self.add_stepper(p, stepper, pin, None)
    }

    /// GenericPrinterRail.get_range
    pub fn get_range(&self) -> (f64, f64) {
        (self.position_min, self.position_max)
    }
}

/// stepper.LookupRail
pub fn lookup_rail(p: &mut Printer, config: &ConfigWrapper, need_position_minmax: bool, default_position_endstop: Option<f64>, units_in_radians: bool) -> Result<PrinterRail> {
    let mut rail = PrinterRail::new(p, config, need_position_minmax, default_position_endstop, units_in_radians)?;
    rail.add_stepper_from_config(p, config)?;
    Ok(rail)
}

/// stepper.LookupMultiRail
pub fn lookup_multi_rail(p: &mut Printer, config: &ConfigWrapper, need_position_minmax: bool, default_position_endstop: Option<f64>, units_in_radians: bool) -> Result<PrinterRail> {
    let mut rail = lookup_rail(p, config, need_position_minmax, default_position_endstop, units_in_radians)?;
    for i in 1..99 {
        let sec = format!("{}{}", config.get_name(), i);
        if !config.has_section(&sec) {
            break;
        }
        rail.add_stepper_from_config(p, &config.getsection(&sec))?;
    }
    Ok(rail)
}

/// An error raised inside a kinematics module that isn't a config or
/// pins error: toolhead.py turns it into "Error loading kinematics".
pub fn is_plain_error(e: &Error) -> bool {
    matches!(e.kind, ErrorKind::Internal(_) | ErrorKind::Command)
}
