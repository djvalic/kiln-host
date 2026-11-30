//! Config shapes of klippy's core files: pins.py and mcu.py
//! add_printer_objects, extras/error_mcu.py. (toolhead.py's is in
//! toolhead.rs.)

use crate::configfile::ConfigWrapper;
use crate::connect_checks::{Callback, McuConfig, PinSetup};
use crate::error::{Error, Result};
use crate::pins::{PinChip, PinParams, PrinterPins};
use crate::printer::{Object, Printer, Registry};
use std::cell::RefCell;
use std::rc::Rc;

pub fn register(r: &mut Registry) {
    r.before_sections.push(("pins", pins_add_printer_objects));
    r.before_sections.push(("mcu", mcu_add_printer_objects));
    r.register("error_mcu", super::lc(error_mcu_load_config));
}

// pins.add_printer_objects
fn pins_add_printer_objects(p: &mut Printer, _config: &ConfigWrapper) -> Result<()> {
    p.add_object("pins", Rc::new(RefCell::new(PrinterPins::default())))
}

/// mcu.MCU, as far as the config goes: its name and pins.
pub struct Mcu {
    pub name: String,
    pub serialport: String,
    pub baud: i64,
    pub restart_method: Option<String>,
    pub fileoutput: bool,
    /// MCUConfigHelper's config commands and callbacks (connect_checks.rs)
    pub cfg: RefCell<McuConfig>,
}

impl PinChip for Mcu {
    // MCUConfigHelper.setup_pin (the pin object registers its config
    // callback in its constructor)
    fn setup_pin(&self, pin_type: &str, params: &PinParams) -> Result<Object> {
        if !["endstop", "digital_out", "pwm", "adc"].contains(&pin_type) {
            return Err(Error::pins(format!("pin type {pin_type} not supported on mcu")));
        }
        let pin = Rc::new(McuPin {
            mcu: self.name.clone(),
            pin_type: pin_type.to_string(),
            pin: params.pin.clone(),
            invert: params.invert,
            pullup: params.pullup,
            setup: RefCell::new(PinSetup::new(pin_type, params.invert)),
        });
        self.cfg.borrow_mut().register_config_callback(Callback::Pin(pin.clone()));
        Ok(pin)
    }

    fn as_mcu(&self) -> Option<&Mcu> {
        Some(self)
    }
}

/// An MCU_endstop / MCU_digital_out / MCU_pwm / MCU_adc
pub struct McuPin {
    pub mcu: String,
    pub pin_type: String,
    pub pin: String,
    pub invert: i64,
    pub pullup: i64,
    /// setup_max_duration, setup_cycle_time, setup_start_value, setup_adc_sample
    pub setup: RefCell<PinSetup>,
}

// mcu.MCU.__init__ (MCUConnectHelper, MCURestartHelper, MCUConfigHelper)
fn mcu_new(p: &mut Printer, config: &ConfigWrapper) -> Result<Rc<Mcu>> {
    let mut name = config.get_name().to_string();
    if let Some(n) = name.strip_prefix("mcu ") {
        name = n.to_string();
    }
    // MCUConnectHelper
    let canbus_uuid = config.get("canbus_uuid").none().os()?;
    let mut baud = 0;
    let serialport;
    if canbus_uuid.is_some() {
        config.get("canbus_interface").d("can0").s()?;
        p.load_object(config, "canbus_ids")?;
        return Err(Error::not_ported("canbus (mcu canbus_uuid)"));
    } else {
        serialport = config.get("serial").s()?;
        if !(serialport.starts_with("/dev/rpmsg_") || serialport.starts_with("/tmp/klipper_host_")) {
            baud = config.getint("baud").d(250000).minval(2400).i()?;
        }
    }
    // MCURestartHelper
    let mut restart_method = Some("command".to_string());
    if baud != 0 {
        let choices = crate::configfile::Choices::List(vec![
            crate::PyVal::None,
            "arduino".into(),
            "cheetah".into(),
            "command".into(),
            "rpi_usb".into(),
        ]);
        restart_method = config.getchoice("restart_method", choices).none().os()?;
    }
    let fileoutput = p.start_args.contains_key("debugoutput");
    let mcu = Rc::new(Mcu { name: name.clone(), serialport, baud, restart_method, fileoutput, cfg: RefCell::new(McuConfig::default()) });
    // MCUConfigHelper
    let pins = p.pins()?;
    pins.borrow_mut().register_chip(&p.shared, &name, mcu.clone())?;
    p.load_object(config, "error_mcu")?;
    Ok(mcu)
}

// mcu.add_printer_objects
fn mcu_add_printer_objects(p: &mut Printer, config: &ConfigWrapper) -> Result<()> {
    let m = mcu_new(p, &config.getsection("mcu"))?;
    p.add_object("mcu", m)?;
    for s in config.get_prefix_sections("mcu ") {
        let m = mcu_new(p, &s)?;
        p.add_object(&s.section, m)?;
    }
    Ok(())
}

/// mcu.get_printer_mcu
pub fn get_printer_mcu(p: &Printer, name: &str) -> Result<Rc<Mcu>> {
    if name == "mcu" {
        return p.lookup::<Mcu>(name);
    }
    p.lookup::<Mcu>(&format!("mcu {name}"))
}

// extras/error_mcu.py load_config
fn error_mcu_load_config(_p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(()))
}
