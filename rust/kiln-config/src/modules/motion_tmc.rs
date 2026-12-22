//! Config shapes of extras/tmc2209.py with the helpers it uses:
//! tmc_uart.py (lookup_tmc_uart_bitbang, MCU_TMC_uart_bitbang,
//! MCU_analog_mux), tmc.py (FieldHelper.set_config_field,
//! TMCVirtualPinHelper, TMCCommandHelper, TMCMicrostepHelper,
//! TMCtstepHelper, TMCStealthchopHelper, TMCVcoolthrsHelper) and
//! tmc2130.py's TMCCurrentHelper. Register values aren't computed here
//! (kiln-host's extras/tmc*.rs do it from the pub fields).

use super::motion_stepper::{lookup_pin_quiet, parse_step_distance, state};
use crate::configfile::{Choices, ConfigWrapper, Shared};
use crate::error::{Error, Result};
use crate::pins::{PinChip, PinParams, PrinterPins};
use crate::printer::{Object, Printer};
use crate::py::PyVal;
use std::cell::RefCell;
use std::rc::Rc;

/// tmc_uart.PrinterTMCUartMutexes
pub struct PrinterTMCUartMutexes;

/// tmc_uart.MCU_analog_mux (its select pins)
pub struct AnalogMux {
    pub mcu: String,
    pub pins: Vec<String>,
}

/// tmc_uart.MCU_TMC_uart_bitbang
pub struct TmcUartBitbang {
    pub mcu: String,
    pub rx_pin: String,
    /// rx_pin_params['pullup']
    pub pullup: i64,
    pub tx_pin: String,
    pub analog_mux: Option<AnalogMux>,
    instances: RefCell<Vec<(Option<Vec<bool>>, i64)>>,
}

// tmc_uart.lookup_tmc_uart_mutex
fn lookup_tmc_uart_mutex(p: &mut Printer) -> Result<()> {
    if p.lookup_object_opt("tmc_uart").is_none() {
        p.add_object("tmc_uart", Rc::new(PrinterTMCUartMutexes))?;
    }
    Ok(())
}

impl TmcUartBitbang {
    // tmc_uart.MCU_TMC_uart_bitbang.__init__
    fn new(p: &mut Printer, rx: &PinParams, tx: &PinParams, select_pins: Option<&[String]>) -> Result<TmcUartBitbang> {
        lookup_tmc_uart_mutex(p)?;
        let analog_mux = match select_pins {
            None => None,
            Some(sp) => {
                // MCU_analog_mux.__init__
                let mut pins = Vec::new();
                for spd in sp {
                    pins.push(p.lookup_pin(spd, true, false, None)?.pin);
                }
                for pin in &pins {
                    crate::connect_checks::add_config_cmd(&*rx.chip, format!("config_digital_out pin={pin}"));
                }
                Some(AnalogMux { mcu: rx.chip_name.clone(), pins })
            }
        };
        crate::connect_checks::register_config_callback(
            &*rx.chip,
            crate::connect_checks::Callback::Cmd(format!("config_tmcuart rx_pin={} tx_pin={}", rx.pin, tx.pin)),
        );
        Ok(TmcUartBitbang {
            mcu: rx.chip_name.clone(),
            rx_pin: rx.pin.clone(),
            pullup: rx.pullup,
            tx_pin: tx.pin.clone(),
            analog_mux,
            instances: RefCell::new(Vec::new()),
        })
    }

    // tmc_uart.MCU_TMC_uart_bitbang.register_instance
    fn register_instance(&self, p: &Printer, rx: &PinParams, tx: &PinParams, select_pins: Option<&[String]>, addr: i64) -> Result<Option<Vec<bool>>> {
        if rx.pin != self.rx_pin || tx.pin != self.tx_pin || select_pins.is_none() != self.analog_mux.is_none() {
            return Err(Error::config("Shared TMC uarts must use the same pins"));
        }
        let mut instance_id = None;
        if let (Some(mux), Some(sp)) = (&self.analog_mux, select_pins) {
            // MCU_analog_mux.get_instance_id
            let pins = p.pins()?;
            let mut params = Vec::new();
            for spd in sp {
                params.push(pins.borrow().parse_pin(spd, true, false)?);
            }
            if params.iter().any(|pp| pp.chip_name != mux.mcu) {
                return Err(Error::config("TMC mux pins must be on the same mcu"));
            }
            let names: Vec<String> = params.iter().map(|pp| pp.pin.clone()).collect();
            if names != mux.pins {
                return Err(Error::config("All TMC mux instances must use identical pins"));
            }
            instance_id = Some(params.iter().map(|pp| pp.invert == 0).collect());
        }
        let key = (instance_id.clone(), addr);
        if self.instances.borrow().contains(&key) {
            return Err(Error::config("Shared TMC uarts need unique address or select_pins polarity"));
        }
        self.instances.borrow_mut().push(key);
        let _ = &self.mcu;
        Ok(instance_id)
    }
}

// tmc_uart.lookup_tmc_uart_bitbang: (instance_id, addr, mcu_uart)
pub(crate) fn lookup_tmc_uart_bitbang(p: &mut Printer, config: &ConfigWrapper, max_addr: i64) -> Result<(Option<Vec<bool>>, i64, Rc<TmcUartBitbang>)> {
    let uart_pin = config.get("uart_pin").s()?;
    let rx = p.lookup_pin(&uart_pin, false, true, Some("tmc_uart_rx"))?;
    let tx = match config.get("tx_pin").none().os()? {
        None => rx.clone(),
        Some(d) => p.lookup_pin(&d, false, false, Some("tmc_uart_tx"))?,
    };
    if rx.chip_name != tx.chip_name {
        return Err(Error::pins("TMC uart rx and tx pins must be on the same mcu"));
    }
    let select_pins: Option<Vec<String>> = config
        .getlist("select_pins")
        .none()
        .val()?
        .items()
        .map(|v| v.iter().map(|x| x.py_str()).collect());
    let addr = config.getint("uart_address").d(0).minval(0).maxval(max_addr).i()?;
    let share = format!("{}:{}", rx.chip_name, rx.pin);
    let st = state(p);
    let existing = st.borrow().pin_class.get(&share).cloned();
    let uart: Object = match existing {
        Some(u) => u,
        None => {
            let u: Object = Rc::new(TmcUartBitbang::new(p, &rx, &tx, select_pins.as_deref())?);
            st.borrow_mut().pin_class.insert(share, u.clone());
            u
        }
    };
    let Ok(uart) = uart.downcast::<TmcUartBitbang>() else {
        // the rx pin's pin_params['class'] is another module's object
        return Err(Error::internal("AttributeError", "pin class has no attribute 'register_instance'"));
    };
    let id = uart.register_instance(p, &rx, &tx, select_pins.as_deref(), addr)?;
    Ok((id, addr, uart))
}

/// tmc.TMCVirtualPinHelper: the "tmc2209_NAME" pin chip
pub struct TmcVirtualPin {
    pins: Rc<RefCell<PrinterPins>>,
    shared: Rc<Shared>,
    pub diag_pin: Option<String>,
    /// the driver's section (batch hw: its host runtime)
    section: String,
    /// diag_pin_field ("diag0_stall", "diag1_stall"; None on a TMC2209)
    diag_pin_field: Option<&'static str>,
}

impl PinChip for TmcVirtualPin {
    // tmc.TMCVirtualPinHelper.setup_pin
    fn setup_pin(&self, pin_type: &str, params: &PinParams) -> Result<Object> {
        if pin_type != "endstop" || params.pin != "virtual_endstop" {
            return Err(Error::pins("tmc virtual endstop only useful as endstop"));
        }
        if params.invert != 0 || params.pullup != 0 {
            return Err(Error::pins("Can not pullup/invert tmc virtual pin"));
        }
        let Some(diag) = &self.diag_pin else {
            return Err(Error::pins("tmc virtual endstop requires diag pin config"));
        };
        // ppins.setup_pin('endstop', diag_pin) inside the recorded call
        let pp = lookup_pin_quiet(&mut self.pins.borrow_mut(), diag, true, true, None)?;
        let _ = &self.shared;
        pp.chip.setup_pin("endstop", &pp)
    }

    // the homing:homing_move_begin/_end handlers setup_pin registers
    fn after_setup(&self, p: &mut Printer, obj: &Object) -> Result<()> {
        let hook = self.pins.borrow().virtual_endstop_hook;
        match hook {
            Some(f) => f(p, &self.section, self.diag_pin_field, obj),
            None => Ok(()),
        }
    }
}

// tmc.TMCVirtualPinHelper.__init__ (TMC2209: no diag0/diag1 fields;
// batch hw: the SPI drivers have them)
pub(crate) fn tmc_virtual_pin_helper(p: &mut Printer, config: &ConfigWrapper, has_diag0: bool) -> Result<()> {
    let (diag_pin, diag_pin_field) = if has_diag0 {
        match config.get("diag0_pin").none().os()? {
            // config.get('diag0_pin') read again, without a default
            Some(_) => (Some(config.get("diag0_pin").s()?), Some("diag0_stall")),
            None => (config.get("diag1_pin").none().os()?, Some("diag1_stall")),
        }
    } else {
        (config.get("diag_pin").none().os()?, None)
    };
    let parts: Vec<&str> = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).collect();
    let name = format!("{}_{}", parts[0], parts[parts.len() - 1]);
    let pins = p.pins()?;
    let chip = Rc::new(TmcVirtualPin { pins: pins.clone(), shared: p.shared.clone(), diag_pin, section: config.get_name().to_string(), diag_pin_field });
    pins.borrow_mut().register_chip(&p.shared, &name, chip)
}

/// tmc2130.MAX_CURRENT
const MAX_CURRENT: f64 = 2.0;

// tmc2130.TMCCurrentHelper.__init__
fn tmc_current_helper(config: &ConfigWrapper) -> Result<(f64, f64, f64)> {
    let run_current = config.getfloat("run_current").above(0.0).maxval(MAX_CURRENT).f()?;
    let hold_current = config.getfloat("hold_current").d(MAX_CURRENT).above(0.0).maxval(MAX_CURRENT).f()?;
    let sense_resistor = config.getfloat("sense_resistor").d(0.110).above(0.0).f()?;
    Ok((run_current, hold_current, sense_resistor))
}

pub(crate) fn stepper_name_of(config: &ConfigWrapper) -> String {
    let parts: Vec<&str> = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).collect();
    parts[1..].join(" ")
}

// tmc.TMCMicrostepHelper: the mres and interpolate values
pub(crate) fn tmc_microstep_helper(config: &ConfigWrapper) -> Result<(i64, bool)> {
    let stepper_name = stepper_name_of(config);
    if !config.has_section(&stepper_name) {
        return Err(Error::config(format!(
            "Could not find config section '[{stepper_name}]' required by tmc driver"
        )));
    }
    let sconfig = config.getsection(&stepper_name);
    let steps = Choices::dict(&[(256, 0), (128, 1), (64, 2), (32, 3), (16, 4), (8, 5), (4, 6), (2, 7), (1, 8)]);
    let mres = sconfig.getchoice("microsteps", steps).i()?;
    let interpolate = config.getboolean("interpolate").d(true).b()?;
    Ok((mres, interpolate))
}

// tmc.TMCtstepHelper (config path): its config reads; the step_dist
// (None: velocity <= 0, no reads)
pub(crate) fn tmc_tstep_helper(config: &ConfigWrapper, velocity: f64) -> Result<Option<f64>> {
    if velocity <= 0.0 {
        return Ok(None);
    }
    let sconfig = config.getsection(&stepper_name_of(config));
    let (rd, spr) = parse_step_distance(&sconfig, None, false)?;
    if spr == 0.0 {
        return Err(Error::internal("ZeroDivisionError", "division by zero"));
    }
    Ok(Some(rd / spr))
}

/// TMC2209 fields settable from the config: name, default, maxval
/// (mask >> ffs(mask); 1 means a boolean), in tmc2209.py's order.
const TMC2209_CONFIG_FIELDS: &[(&str, i64, i64)] = &[
    ("multistep_filt", 1, 1),
    ("toff", 3, 15),
    ("hstrt", 5, 7),
    ("hend", 0, 15),
    ("tbl", 2, 3),
    ("semin", 0, 15),
    ("seup", 0, 3),
    ("semax", 0, 15),
    ("sedn", 0, 3),
    ("seimin", 0, 1),
    ("iholddelay", 8, 15),
    ("pwm_ofs", 36, 255),
    ("pwm_grad", 14, 255),
    ("pwm_freq", 1, 3),
    ("pwm_autoscale", 1, 1),
    ("pwm_autograd", 1, 1),
    ("freewheel", 0, 3),
    ("pwm_reg", 8, 15),
    ("pwm_lim", 12, 15),
    ("tpowerdown", 20, 255),
    ("sgthrs", 0, 255),
];

/// batch hw: the TMC2208's config fields (tmc2208.py's order; the masks
/// are tmc2209's)
const TMC2208_CONFIG_FIELDS: &[(&str, i64, i64)] = &[
    ("multistep_filt", 1, 1),
    ("toff", 3, 15),
    ("hstrt", 5, 7),
    ("hend", 0, 15),
    ("tbl", 2, 3),
    ("iholddelay", 8, 15),
    ("pwm_ofs", 36, 255),
    ("pwm_grad", 14, 255),
    ("pwm_freq", 1, 3),
    ("pwm_autoscale", 1, 1),
    ("pwm_autograd", 1, 1),
    ("freewheel", 0, 3),
    ("pwm_reg", 8, 15),
    ("pwm_lim", 12, 15),
    ("tpowerdown", 20, 255),
];

/// Fields whose tmc2209.py default is True (passed as a bool, not 1).
const BOOL_TRUE_DEFAULTS: &[&str] = &["multistep_filt", "pwm_autoscale", "pwm_autograd"];

/// tmc2209.TMC2209 (batch hw: also tmc2208.TMC2208)
pub struct Tmc2209 {
    pub stepper_name: String,
    pub instance_id: Option<Vec<bool>>,
    pub addr: i64,
    /// the (possibly shared) MCU_TMC_uart_bitbang
    pub uart: Rc<TmcUartBitbang>,
    pub run_current: f64,
    pub hold_current: f64,
    pub sense_resistor: f64,
    pub mres: i64,
    /// TMCMicrostepHelper's `interpolate`
    pub interpolate: bool,
    pub stealthchop_threshold: Option<f64>,
    /// TMCtstepHelper's step_dist for stealthchop_threshold (None: <= 0)
    pub stealthchop_step_dist: Option<f64>,
    pub coolstep_threshold: Option<f64>,
    pub coolstep_step_dist: Option<f64>,
    /// set_config_field values in tmc2209.py's order (bool or int)
    pub fields: Vec<(String, PyVal)>,
}

// tmc2209.TMC2209.__init__
pub fn tmc2209_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    tmc_uart_load(p, config, true)
}

// batch hw: tmc2208.TMC2208.__init__ (no address, no diag pin, no
// coolstep, its own config fields)
pub fn tmc2208_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    tmc_uart_load(p, config, false)
}

// TMC2209.__init__ (is_2209) or TMC2208.__init__
fn tmc_uart_load(p: &mut Printer, config: &ConfigWrapper, is_2209: bool) -> Result<Object> {
    // MCU_TMC_uart
    let (instance_id, addr, uart) = lookup_tmc_uart_bitbang(p, config, if is_2209 { 3 } else { 0 })?;
    if is_2209 {
        tmc_virtual_pin_helper(p, config, false)?;
    }
    let (run_current, hold_current, sense_resistor) = tmc_current_helper(config)?;
    // TMCCommandHelper
    let name = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).last().unwrap_or("").to_string();
    p.load_object(config, "stepper_enable")?;
    // TMCStallguardDump (BatchBulkHelper.add_mux_endpoint)
    p.register_mux_endpoint("tmc/stallguard_dump", "name", stepper_name_of(config).as_str())?;
    let (mres, interpolate) = tmc_microstep_helper(config)?;
    p.register_mux_command("SET_TMC_FIELD", "STEPPER", name.as_str())?;
    p.register_mux_command("INIT_TMC", "STEPPER", name.as_str())?;
    p.register_mux_command("SET_TMC_CURRENT", "STEPPER", name.as_str())?;
    // TMCCommandHelper.setup_register_dump
    p.register_mux_command("DUMP_TMC", "STEPPER", name.as_str())?;
    // TMCStealthchopHelper
    let stealthchop_threshold = config.getfloat("stealthchop_threshold").none().minval(0.0).of()?;
    let mut stealthchop_step_dist = None;
    if let Some(v) = stealthchop_threshold {
        stealthchop_step_dist = tmc_tstep_helper(config, v)?;
    }
    // TMCVcoolthrsHelper
    let mut coolstep_threshold = None;
    let mut coolstep_step_dist = None;
    if is_2209 {
        coolstep_threshold = config.getfloat("coolstep_threshold").none().minval(0.0).of()?;
        if let Some(v) = coolstep_threshold {
            coolstep_step_dist = tmc_tstep_helper(config, v)?;
        }
    }
    // FieldHelper.set_config_field for each field
    let mut fields = Vec::new();
    let config_fields = if is_2209 { TMC2209_CONFIG_FIELDS } else { TMC2208_CONFIG_FIELDS };
    for (f, default, maxval) in config_fields {
        let config_name = format!("driver_{}", f.to_uppercase());
        let v = if *maxval == 1 {
            let d: PyVal = if BOOL_TRUE_DEFAULTS.contains(f) { PyVal::Bool(*default != 0) } else { PyVal::Int(*default) };
            config.getboolean(&config_name).d(d).val()?
        } else {
            config.getint(&config_name).d(*default).minval(0).maxval(*maxval).val()?
        };
        fields.push((f.to_string(), v));
    }
    Ok(Rc::new(Tmc2209 {
        stepper_name: stepper_name_of(config),
        instance_id,
        addr,
        uart,
        run_current,
        hold_current,
        sense_resistor,
        mres,
        interpolate,
        stealthchop_threshold,
        stealthchop_step_dist,
        coolstep_threshold,
        coolstep_step_dist,
        fields,
    }))
}
