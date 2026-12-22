//! Batch hw: tmc.py's TMCVirtualPinHelper at runtime, sensorless homing
//! on a TMC driver's virtual endstop (tmc2209, tmc2130, tmc5160, tmc2240).
//! The pin chip and its errors are kiln-config's (motion_tmc.rs); the
//! endstop is the diag pin's MCU endstop. Where setup_pin registers its
//! homing:homing_move_begin/_end handlers (kiln-config's after_setup),
//! `virtual_endstop_hook` registers them here: a homing move with that
//! endstop switches the driver to StallGuard (spreadCycle or the
//! SG4 threshold, the diag output, TCOOLTHRS, THIGH) and the move's end
//! writes the fields back.

use kiln_config::modules::core::McuPin;
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;
use kiln_motion::CommandError;

use crate::endstop::Endstop;
use crate::load;
use crate::printer::Host;

/// TMCVirtualPinHelper's runtime state
pub struct VirtualPin {
    /// the diag pin's endstop (self.mcu_endstop): its MCU and pin
    pub mcu: usize,
    pub pin: String,
    pub diag_pin_field: Option<&'static str>,
    /// self._prev_state (an OrderedDict: field -> value)
    prev_state: Vec<(&'static str, i64)>,
    /// self._dirty_regs (an OrderedDict: register -> value)
    dirty_regs: Vec<(&'static str, u32)>,
}

/// PrinterPins.virtual_endstop_hook: TMCVirtualPinHelper.setup_pin's
/// register_event_handler calls (the driver section, the diag field, the
/// diag pin's endstop object)
#[optimize(size)]
pub fn virtual_endstop_hook(p: &mut Printer, section: &str, diag_pin_field: Option<&'static str>, obj: &Object) -> Result<()> {
    let Some(pin) = obj.downcast_ref::<McuPin>() else {
        return Err(load::not_ported("a TMC virtual endstop whose diag pin is not an MCU pin"));
    };
    let mcu = load::mcu_index(p, &pin.mcu)?;
    let b = load::build(p);
    let i = b.borrow().x.pkg_t.tmc.drivers.iter().position(|t| t.section == section);
    let Some(i) = i else {
        return Err(load::not_ported(format!("the virtual endstop of [{section}]")));
    };
    b.borrow_mut().x.pkg_t.tmc.drivers[i].vpin =
        Some(VirtualPin { mcu, pin: pin.pin.clone(), diag_pin_field, prev_state: Vec::new(), dirty_regs: Vec::new() });
    load::on_with(p, "homing:homing_move_begin", move |h, _| h.tmc_vpin_move_begin(i).map_err(load::cmd_err));
    load::on_with(p, "homing:homing_move_end", move |h, _| h.tmc_vpin_move_end(i).map_err(load::cmd_err));
    Ok(())
}

impl Host {
    #[optimize(size)]
    fn vpin(&mut self, i: usize) -> &mut VirtualPin {
        self.pkg_t.tmc.drivers[i].vpin.as_mut().expect("tmc virtual pin")
    }

    // `self.mcu_endstop not in hmove.get_mcu_endstops()`
    #[optimize(size)]
    fn vpin_in_hmove(&self, i: usize) -> bool {
        let vp = self.pkg_t.tmc.drivers[i].vpin.as_ref().expect("tmc virtual pin");
        self.opt.hmove_endstops.iter().any(|&e| matches!(&self.pkg_m1.endstops[e], Endstop::Mcu(es) if es.mcu == vp.mcu && es.pin == vp.pin))
    }

    // TMCVirtualPinHelper._set_field
    #[optimize(size)]
    fn vpin_set_field(&mut self, i: usize, field_name: &'static str, value: i64) {
        let t = &mut self.pkg_t.tmc.drivers[i];
        let prev = t.fields.get_field(field_name, None, None);
        let reg_name = t.fields.lookup_register(field_name).expect("tmc field");
        let val = t.fields.set_field(field_name, value as u32, None, None);
        let vp = t.vpin.as_mut().expect("tmc virtual pin");
        match vp.prev_state.iter_mut().find(|(f, _)| *f == field_name) {
            Some(e) => e.1 = prev,
            None => vp.prev_state.push((field_name, prev)),
        }
        match vp.dirty_regs.iter_mut().find(|(r, _)| *r == reg_name) {
            Some(e) => e.1 = val,
            None => vp.dirty_regs.push((reg_name, val)),
        }
    }

    // TMCVirtualPinHelper._send_fields
    #[optimize(size)]
    fn vpin_send_fields(&mut self, i: usize) -> std::result::Result<(), CommandError> {
        for (reg, val) in self.vpin(i).dirty_regs.clone() {
            self.tmc_set_register(i, reg, val, None)?;
        }
        self.vpin(i).dirty_regs.clear();
        Ok(())
    }

    // TMCVirtualPinHelper.handle_homing_move_begin
    #[optimize(size)]
    pub fn tmc_vpin_move_begin(&mut self, i: usize) -> std::result::Result<(), CommandError> {
        if !self.vpin_in_hmove(i) {
            return Ok(());
        }
        let diag = self.vpin(i).diag_pin_field;
        let f = &self.pkg_t.tmc.drivers[i].fields;
        let mut sg4_thrs = 0;
        if f.lookup_register("sg4_thrs").is_some() {
            sg4_thrs = f.get_field("sg4_thrs", None, None);
        }
        // Enable/disable stealthchop
        if f.lookup_register("en_pwm_mode").is_none() {
            // On "stallguard4" drivers, "stealthchop" must be enabled
            self.vpin_set_field(i, "tpwmthrs", 0);
            self.vpin_set_field(i, "en_spreadcycle", 0);
        } else if sg4_thrs != 0 {
            // TMC2240 using SG4, "stealthchop" must be enabled
            self.vpin_set_field(i, "en_pwm_mode", 1);
            self.vpin_set_field(i, "tpwmthrs", 0);
            self.vpin_set_field(i, diag.expect("diag_pin_field"), 1);
        } else {
            // On earlier drivers, "stealthchop" must be disabled
            self.vpin_set_field(i, "en_pwm_mode", 0);
            self.vpin_set_field(i, diag.expect("diag_pin_field"), 1);
        }
        // Enable tcoolthrs (if not already)
        if self.pkg_t.tmc.drivers[i].fields.get_field("tcoolthrs", None, None) == 0 {
            self.vpin_set_field(i, "tcoolthrs", 0xfffff);
        }
        // Disable thigh
        if self.pkg_t.tmc.drivers[i].fields.lookup_register("thigh").is_some() {
            self.vpin_set_field(i, "thigh", 0);
        }
        self.vpin_send_fields(i)
    }

    // TMCVirtualPinHelper.handle_homing_move_end
    #[optimize(size)]
    pub fn tmc_vpin_move_end(&mut self, i: usize) -> std::result::Result<(), CommandError> {
        if !self.vpin_in_hmove(i) {
            return Ok(());
        }
        // Restore previous state
        for (field, val) in self.vpin(i).prev_state.clone() {
            self.vpin_set_field(i, field, val);
        }
        self.vpin_send_fields(i)?;
        self.vpin(i).prev_state.clear();
        Ok(())
    }
}
