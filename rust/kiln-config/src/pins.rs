//! Port of klippy/pins.py: pin descriptions (`^`/`~` pull-up/down, `!`
//! invert, `chip:pin`), pin sharing and its errors, per-chip pin
//! resolvers (aliases, reserved pins).

use crate::configfile::Shared;
use crate::error::{Error, Result};
use crate::printer::Object;
use serde_json::{Value as Json, json};
use std::collections::HashMap;
use std::rc::Rc;

/// A chip pins can be set up on (mcu.MCU, or another chip module).
pub trait PinChip {
    /// chip.setup_pin(pin_type, pin_params)
    fn setup_pin(&self, pin_type: &str, params: &PinParams) -> Result<Object>;
    /// batch hw: the rest of a chip's setup_pin that needs the printer
    /// (TMCVirtualPinHelper's homing event handlers), after it returned
    /// `obj`
    fn after_setup(&self, _p: &mut crate::printer::Printer, _obj: &Object) -> Result<()> {
        Ok(())
    }
    /// the chip as an mcu.MCU (its config commands, connect_checks.rs)
    fn as_mcu(&self) -> Option<&crate::modules::core::Mcu> {
        None
    }
    /// the chip as multi_pin's PrinterMultiPin (its object registry)
    fn as_multi_pin(&self) -> Option<&crate::modules::optional::MultiPinChip> {
        None
    }
}

/// The pin_params dict.
#[derive(Clone)]
pub struct PinParams {
    pub chip: Rc<dyn PinChip>,
    pub chip_name: String,
    pub pin: String,
    pub invert: i64,
    pub pullup: i64,
    pub share_type: Option<String>,
}

impl std::fmt::Debug for PinParams {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "PinParams({}:{} invert={} pullup={})", self.chip_name, self.pin, self.invert, self.pullup)
    }
}

impl PinParams {
    fn json(&self) -> Json {
        json!({"chip_name": self.chip_name, "pin": self.pin, "invert": self.invert,
               "pullup": self.pullup, "share_type": self.share_type})
    }
}

/// A module that calls an MCU method on a pin's chip (`pin_params['chip']`)
/// gets an AttributeError when the chip is multi_pin's PrinterMultiPin
/// (stage 15: it has only the output pin methods)
pub fn multi_pin_attr(pp: &PinParams, attr: &str) -> Result<()> {
    if pp.chip_name == "multi_pin" {
        return Err(Error::internal("AttributeError", format!("'PrinterMultiPin' object has no attribute '{attr}'")));
    }
    Ok(())
}

/// pins.PinResolver
#[derive(Default)]
pub struct PinResolver {
    pub validate_aliases: bool,
    pub reserved: HashMap<String, String>,
    pub aliases: Vec<(String, String)>,
    pub active_pins: HashMap<String, String>,
}

impl PinResolver {
    pub fn new(validate_aliases: bool) -> PinResolver {
        PinResolver { validate_aliases, ..Default::default() }
    }

    fn alias(&self, name: &str) -> Option<&String> {
        self.aliases.iter().find(|(a, _)| a == name).map(|(_, p)| p)
    }

    /// PinResolver.reserve_pin
    pub fn reserve_pin(&mut self, shared: &Shared, pin: &str, reserve_name: &str) -> Result<()> {
        let i = shared.rec("pin_reserve_pin", vec![("pin", json!(pin)), ("reserve_name", json!(reserve_name))]);
        if let Some(r) = self.reserved.get(pin)
            && r != reserve_name
        {
            let e = format!("Pin {pin} reserved for {r} - can't reserve for {reserve_name}");
            shared.trace.borrow_mut().set(i, "err", json!(e));
            return Err(Error::pins(e));
        }
        self.reserved.insert(pin.to_string(), reserve_name.to_string());
        Ok(())
    }

    /// PinResolver.alias_pin
    pub fn alias_pin(&mut self, shared: &Shared, alias: &str, pin: &str) -> Result<()> {
        let i = shared.rec("pin_alias_pin", vec![("alias", json!(alias)), ("pin", json!(pin))]);
        let fail = |e: String| {
            shared.trace.borrow_mut().set(i, "err", json!(e));
            Err(Error::pins(e))
        };
        if let Some(p) = self.alias(alias)
            && p != pin
        {
            return fail(format!("Alias {alias} mapped to {p} - can't alias to {pin}"));
        }
        if pin.contains(['^', '~', '!', ':']) || pin.chars().any(crate::py::isspace) {
            return fail(format!("Invalid pin alias '{pin}'\n"));
        }
        let pin = self.alias(pin).cloned().unwrap_or_else(|| pin.to_string());
        match self.aliases.iter_mut().find(|(a, _)| a == alias) {
            Some(e) => e.1 = pin.clone(),
            None => self.aliases.push((alias.to_string(), pin.clone())),
        }
        for e in self.aliases.iter_mut() {
            if e.1 == alias {
                e.1 = pin.clone();
            }
        }
        Ok(())
    }

    /// PinResolver.update_command: rewrite `pin=NAME` (after a space or
    /// `_`) to the real pin
    pub fn update_command(&mut self, cmd: &str) -> Result<String> {
        let mut out = String::new();
        let mut rest = cmd;
        loop {
            // re_pin = '(?P<prefix>[ _]pin=)(?P<name>[^ ]*)'
            let pos = [" pin=", "_pin="].iter().filter_map(|p| rest.find(p)).min();
            let Some(pos) = pos else {
                out.push_str(rest);
                return Ok(out);
            };
            out.push_str(&rest[..pos + 5]);
            let after = &rest[pos + 5..];
            let end = after.find(' ').unwrap_or(after.len());
            let name = &after[..end];
            let pin_id = self.alias(name).cloned().unwrap_or_else(|| name.to_string());
            let active = self.active_pins.entry(pin_id.clone()).or_insert_with(|| name.to_string()).clone();
            if name != active && self.validate_aliases {
                return Err(Error::pins(format!("pin {name} is an alias for {active}")));
            }
            if let Some(r) = self.reserved.get(&pin_id) {
                return Err(Error::pins(format!("pin {name} is reserved for {r}")));
            }
            out.push_str(&pin_id);
            rest = &after[end..];
        }
    }
}

/// pins.PrinterPins (the "pins" printer object)
#[derive(Default)]
pub struct PrinterPins {
    pub chips: Vec<(String, Rc<dyn PinChip>)>,
    pub active_pins: HashMap<String, PinParams>,
    pub pin_resolvers: HashMap<String, PinResolver>,
    pub allow_multi_use_pins: HashMap<String, bool>,
    /// batch hw: a host's TMC virtual endstop runtime, called where
    /// TMCVirtualPinHelper.setup_pin registers its homing:homing_move_begin
    /// and _end handlers (driver section, diag_pin_field, the diag pin's
    /// endstop)
    pub virtual_endstop_hook: Option<fn(&mut crate::printer::Printer, &str, Option<&'static str>, &Object) -> Result<()>>,
}

fn strip(s: &str) -> &str {
    crate::py::strip(s)
}

impl PrinterPins {
    pub fn chip(&self, name: &str) -> Option<Rc<dyn PinChip>> {
        self.chips.iter().find(|(n, _)| n == name).map(|(_, c)| c.clone())
    }

    /// PrinterPins.parse_pin
    pub fn parse_pin(&self, pin_desc: &str, can_invert: bool, can_pullup: bool) -> Result<PinParams> {
        let mut desc = strip(pin_desc);
        let (mut pullup, mut invert) = (0, 0);
        if can_pullup && (desc.starts_with('^') || desc.starts_with('~')) {
            pullup = if desc.starts_with('~') { -1 } else { 1 };
            desc = strip(&desc[1..]);
        }
        if can_invert && desc.starts_with('!') {
            invert = 1;
            desc = strip(&desc[1..]);
        }
        let (chip_name, pin) = match desc.split_once(':') {
            None => ("mcu".to_string(), desc.to_string()),
            Some((c, p)) => (strip(c).to_string(), strip(p).to_string()),
        };
        let Some(chip) = self.chip(&chip_name) else {
            return Err(Error::pins(format!("Unknown pin chip name '{chip_name}'")));
        };
        if pin.contains(['^', '~', '!', ':']) || pin.chars().any(crate::py::isspace) {
            let mut format = String::new();
            if can_pullup {
                format.push_str("[^~] ");
            }
            if can_invert {
                format.push_str("[!] ");
            }
            return Err(Error::pins(format!(
                "Invalid pin description '{pin_desc}'\nFormat is: {format}[chip_name:] pin_name"
            )));
        }
        Ok(PinParams { chip, chip_name, pin, invert, pullup, share_type: None })
    }

    /// PrinterPins.lookup_pin
    pub fn lookup_pin(&mut self, shared: &Shared, pin_desc: &str, can_invert: bool, can_pullup: bool, share_type: Option<&str>) -> Result<PinParams> {
        let i = shared.rec(
            "pin_lookup_pin",
            vec![
                ("pin_desc", json!(pin_desc)),
                ("can_invert", json!(can_invert)),
                ("can_pullup", json!(can_pullup)),
                ("share_type", json!(share_type)),
            ],
        );
        let r = self.lookup_pin_inner(pin_desc, can_invert, can_pullup, share_type);
        let mut t = shared.trace.borrow_mut();
        match &r {
            Ok(p) => t.set(i, "val", p.json()),
            Err(e) => t.set(i, "err", json!(e.msg)),
        }
        r
    }

    fn lookup_pin_inner(&mut self, pin_desc: &str, can_invert: bool, can_pullup: bool, share_type: Option<&str>) -> Result<PinParams> {
        let mut pin_params = self.parse_pin(pin_desc, can_invert, can_pullup)?;
        let pin = pin_params.pin.clone();
        let share_name = format!("{}:{}", pin_params.chip_name, pin);
        if let Some(share) = self.active_pins.get(&share_name) {
            if self.allow_multi_use_pins.contains_key(&share_name) {
            } else if share_type.is_none() || share_type != share.share_type.as_deref() {
                return Err(Error::pins(format!("pin {pin} used multiple times in config")));
            } else if pin_params.invert != share.invert || pin_params.pullup != share.pullup {
                return Err(Error::pins(format!("Shared pin {pin} must have same polarity")));
            }
            return Ok(share.clone());
        }
        pin_params.share_type = share_type.map(str::to_string);
        self.active_pins.insert(share_name, pin_params.clone());
        Ok(pin_params)
    }

    /// PrinterPins.setup_pin. The chip's setup_pin runs after the pins
    /// object is released (it may need the printer).
    pub fn setup_pin_params(&mut self, shared: &Shared, pin_type: &str, pin_desc: &str) -> Result<PinParams> {
        let i = shared.rec("pin_setup_pin", vec![("pin_type", json!(pin_type)), ("pin_desc", json!(pin_desc))]);
        let can_invert = ["endstop", "digital_out", "pwm"].contains(&pin_type);
        let can_pullup = pin_type == "endstop";
        let r = self.lookup_pin_inner(pin_desc, can_invert, can_pullup, None);
        if let Err(e) = &r {
            shared.trace.borrow_mut().set(i, "err", json!(e.msg));
        }
        r
    }

    /// PrinterPins.reset_pin_sharing
    pub fn reset_pin_sharing(&mut self, shared: &Shared, chip_name: &str, pin: &str) {
        shared.rec("pin_reset_pin_sharing", vec![("chip_name", json!(chip_name)), ("pin", json!(pin))]);
        self.active_pins.remove(&format!("{chip_name}:{pin}"));
    }

    /// PrinterPins.get_pin_resolver
    pub fn get_pin_resolver(&mut self, chip_name: &str) -> Result<&mut PinResolver> {
        self.pin_resolvers.get_mut(chip_name).ok_or_else(|| Error::pins(format!("Unknown chip name '{chip_name}'")))
    }

    /// PrinterPins.register_chip
    pub fn register_chip(&mut self, shared: &Shared, chip_name: &str, chip: Rc<dyn PinChip>) -> Result<()> {
        let i = shared.rec("pin_register_chip", vec![("chip_name", json!(chip_name))]);
        let chip_name = strip(chip_name).to_string();
        if self.chip(&chip_name).is_some() {
            let e = format!("Duplicate chip name '{chip_name}'");
            shared.trace.borrow_mut().set(i, "err", json!(e));
            return Err(Error::pins(e));
        }
        self.chips.push((chip_name.clone(), chip));
        self.pin_resolvers.insert(chip_name, PinResolver::new(true));
        Ok(())
    }

    /// PrinterPins.allow_multi_use_pin
    pub fn allow_multi_use_pin(&mut self, shared: &Shared, pin_desc: &str) -> Result<()> {
        let i = shared.rec("pin_allow_multi_use_pin", vec![("pin_desc", json!(pin_desc))]);
        let p = match self.parse_pin(pin_desc, false, false) {
            Ok(p) => p,
            Err(e) => {
                shared.trace.borrow_mut().set(i, "err", json!(e.msg));
                return Err(e);
            }
        };
        self.allow_multi_use_pins.insert(format!("{}:{}", p.chip_name, p.pin), true);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Chip;
    impl PinChip for Chip {
        fn setup_pin(&self, _t: &str, _p: &PinParams) -> Result<Object> {
            Ok(Rc::new(()))
        }
    }

    #[test]
    fn parse_and_share() {
        let sh = Shared::default();
        let mut p = PrinterPins::default();
        p.register_chip(&sh, "mcu", Rc::new(Chip)).unwrap();
        p.register_chip(&sh, "ifs", Rc::new(Chip)).unwrap();
        assert_eq!(p.register_chip(&sh, " ifs", Rc::new(Chip)).unwrap_err().msg, "Duplicate chip name 'ifs'");
        let pp = p.parse_pin(" ^! ifs : PB9", true, true).unwrap();
        assert_eq!((pp.chip_name.as_str(), pp.pin.as_str(), pp.invert, pp.pullup), ("ifs", "PB9", 1, 1));
        assert_eq!(p.parse_pin("~PA1", false, true).unwrap().pullup, -1);
        assert_eq!(p.parse_pin("x:PA1", false, false).unwrap_err().msg, "Unknown pin chip name 'x'");
        assert_eq!(
            p.parse_pin("!PA1", false, true).unwrap_err().msg,
            "Invalid pin description '!PA1'\nFormat is: [^~] [chip_name:] pin_name"
        );
        p.lookup_pin(&sh, "PA1", false, false, None).unwrap();
        assert_eq!(p.lookup_pin(&sh, "PA1", false, false, None).unwrap_err().msg, "pin PA1 used multiple times in config");
        p.lookup_pin(&sh, "PA2", true, false, Some("x")).unwrap();
        assert_eq!(p.lookup_pin(&sh, "!PA2", true, false, Some("x")).unwrap_err().msg, "Shared pin PA2 must have same polarity");
        p.allow_multi_use_pin(&sh, "PA1").unwrap();
        p.lookup_pin(&sh, "PA1", false, false, None).unwrap();
    }

    #[test]
    fn resolver() {
        let sh = Shared::default();
        let mut r = PinResolver::new(true);
        r.alias_pin(&sh, "LED", "PA5").unwrap();
        r.reserve_pin(&sh, "PA9", "serial").unwrap();
        assert_eq!(r.reserve_pin(&sh, "PA9", "x").unwrap_err().msg, "Pin PA9 reserved for serial - can't reserve for x");
        assert_eq!(r.update_command("config_digital_out oid=1 pin=LED value=0").unwrap(), "config_digital_out oid=1 pin=PA5 value=0");
        assert_eq!(r.update_command("x pin=PA5").unwrap_err().msg, "pin PA5 is an alias for LED");
        assert_eq!(r.update_command("y sda_pin=PA9").unwrap_err().msg, "pin PA9 is reserved for serial");
    }
}
