//! extras/tmc.py's helpers for the ported driver (tmc2209.rs) and
//! tmc2130.py's TMCCurrentHelper:
//! - FieldHelper: the registers (an ordered dict), get_field/set_field,
//!   pretty_format (DUMP_TMC's text), get_reg_fields
//! - TMCCurrentHelper: vsense, irun and ihold from the currents
//! - TMCMicrostepHelper / TMCtstepHelper / TMCStealthchopHelper /
//!   TMCVcoolthrsHelper values (at load in tmc2209.rs; VELOCITY here)
//! - TMCErrorCheck: start_checks/stop_checks, the status part
//! - TMCCommandHelper: SET_TMC_FIELD, SET_TMC_CURRENT, INIT_TMC, DUMP_TMC,
//!   mcu_identify/connect, the stepper enable callback, the phase offset,
//!   get_status
//!
//! Registers are u32 (every mask is 32 bits and set_field only ever ORs
//! masked bits into 0). A Python int handed to set_field only matters
//! modulo 2**32 there ((v << ffs(mask)) & mask), so values travel as their
//! low 32 bits.
//!
//! The enable callback (`_handle_stepper_enable`'s enable_disable_cb) is a
//! reactor callback (world.rs registers it): it takes the driver's enable
//! mutex, runs `_do_enable` / `_do_disable`, and `_do_enable` takes the
//! G-code mutex and waits for the toolhead (`tmc_enable_disable_cb`).
//! The periodic check timer (`_do_periodic_check`, 1 s of wall clock
//! after start_checks, then every second) is not modelled, as the other
//! wall-clock timers: in batch mode it reads DRV_STATUS and GSTAT as 0,
//! logs and sends nothing; only whether it is set (`check_timer`) shows,
//! in the status.
//!
//! Batch hw: TMCStallguardDump (tmc_sg.rs) and the virtual endstop's
//! homing handlers (tmc_vpin.rs; the pin chip is kiln-config's). Not
//! ported: the TMC2660. Batch hw: the
//! TMC2208 (hw_tmc2208.rs) and the SPI drivers TMC2130, TMC5160 and
//! TMC2240 (hw_tmc_spi.rs: their transport, tables and current helpers
//! here).

use std::fmt::Write;

use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::CommandError;
use kiln_serial::log;

use super::tmc_uart::{McuTmcUart, Uart};
use crate::gcode::{cerr, internal, is_internal, CResult};
use crate::printer::Host;
use crate::pyval::PyVal;

/// A driver's field table: (register, [(field, mask)]) in dict order
pub type Fields = &'static [(&'static str, &'static [(&'static str, u32)])];

/// TMCCommandHelper's read_translate(reg_name, val): the register name
/// DUMP_TMC formats a read value with (batch hw: tmc2208's IOIN)
pub type ReadTranslate = fn(&FieldHelper, &'static str, u32) -> &'static str;

/// A Python exception raised by the helpers' maths (int() of NaN or inf)
#[derive(Debug, PartialEq)]
pub struct PyExc {
    pub kind: &'static str,
    pub msg: &'static str,
}

impl PyExc {
    /// raised while the config loads: klippy's "Unhandled exception
    /// during connect"
    #[optimize(size)]
    pub fn config(self) -> kiln_config::Error {
        kiln_config::Error::internal(self.kind, self.msg)
    }
    /// raised by a command: "Internal error on command"
    #[optimize(size)]
    pub fn command(self) -> CommandError {
        internal(format!("{}: {}", self.kind, self.msg))
    }
}

/// Python int(x) of a float: truncation; NaN and inf raise. Finite values
/// beyond i64 saturate (every caller clamps the result to a field range).
#[optimize(size)]
pub fn py_int(x: f64) -> Result<i64, PyExc> {
    if x.is_nan() {
        return Err(PyExc { kind: "ValueError", msg: "cannot convert float NaN to integer" });
    }
    if x.is_infinite() {
        return Err(PyExc { kind: "OverflowError", msg: "cannot convert float infinity to integer" });
    }
    Ok(x as i64)
}

/// The low 32 bits (two's complement) of a Python int written in base 10
/// (an argument int() accepted): all set_field uses of it
#[optimize(size)]
pub fn py_int_low32(raw: &str) -> u32 {
    let t = kiln_motion::py::strip(raw);
    let (neg, digits) = match t.as_bytes().first() {
        Some(b'-') => (true, &t[1..]),
        Some(b'+') => (false, &t[1..]),
        _ => (false, t),
    };
    let mut v: u32 = 0;
    for c in digits.bytes().filter(u8::is_ascii_digit) {
        v = v.wrapping_mul(10).wrapping_add((c - b'0') as u32);
    }
    if neg { v.wrapping_neg() } else { v }
}

// tmc.ffs: the position of the first bit set in a mask
#[optimize(size)]
fn ffs(mask: u32) -> u32 {
    mask.trailing_zeros()
}

/// tmc.FieldHelper
pub struct FieldHelper {
    pub all_fields: Fields,
    pub signed_fields: &'static [&'static str],
    pub field_formatters: fn(&str, i64) -> Option<String>,
    /// the registers set so far (collections.OrderedDict)
    pub registers: Vec<(&'static str, u32)>,
}

impl FieldHelper {
    // tmc.FieldHelper.__init__
    #[optimize(size)]
    pub fn new(all_fields: Fields, signed_fields: &'static [&'static str], field_formatters: fn(&str, i64) -> Option<String>) -> FieldHelper {
        FieldHelper { all_fields, signed_fields, field_formatters, registers: Vec::new() }
    }

    #[optimize(size)]
    fn reg_fields(&self, reg_name: &str) -> &'static [(&'static str, u32)] {
        self.all_fields.iter().find(|(r, _)| *r == reg_name).map(|(_, f)| *f).unwrap_or(&[])
    }

    // self.all_fields[reg_name][field_name] (a register and field of the
    // table: the callers name them)
    #[optimize(size)]
    fn mask(&self, reg_name: &str, field_name: &str) -> u32 {
        let f = self.reg_fields(reg_name).iter().find(|(f, _)| *f == field_name);
        f.unwrap_or_else(|| panic!("tmc: no field {field_name} in {reg_name}")).1
    }

    /// The value of a register set so far (registers.get(reg_name))
    #[optimize(size)]
    pub fn reg(&self, reg_name: &str) -> Option<u32> {
        self.registers.iter().find(|(r, _)| *r == reg_name).map(|(_, v)| *v)
    }

    // tmc.FieldHelper.lookup_register: field_to_register, built by a dict
    // comprehension over the registers in order, keeps a field's last
    // register
    #[optimize(size)]
    pub fn lookup_register(&self, field_name: &str) -> Option<&'static str> {
        self.all_fields.iter().rev().find(|(_, fs)| fs.iter().any(|(f, _)| *f == field_name)).map(|(r, _)| *r)
    }

    // tmc.FieldHelper.get_field
    #[optimize(size)]
    pub fn get_field(&self, field_name: &str, reg_value: Option<u32>, reg_name: Option<&str>) -> i64 {
        let reg_name = match reg_name {
            Some(r) => r,
            None => self.lookup_register(field_name).unwrap_or_else(|| panic!("tmc: no field {field_name}")),
        };
        let reg_value = reg_value.unwrap_or_else(|| self.reg(reg_name).unwrap_or(0));
        let mask = self.mask(reg_name, field_name);
        let mut field_value = ((reg_value & mask) >> ffs(mask)) as i64;
        if self.signed_fields.contains(&field_name) && (((reg_value & mask) as u64) << 1) > mask as u64 {
            // field_value -= (1 << field_value.bit_length())
            field_value -= 1i64 << (64 - field_value.leading_zeros());
        }
        field_value
    }

    // tmc.FieldHelper.set_field: `field_value` as its low 32 bits
    #[optimize(size)]
    pub fn set_field(&mut self, field_name: &str, field_value: u32, reg_value: Option<u32>, reg_name: Option<&'static str>) -> u32 {
        let reg_name = match reg_name {
            Some(r) => r,
            None => self.lookup_register(field_name).unwrap_or_else(|| panic!("tmc: no field {field_name}")),
        };
        let reg_value = reg_value.unwrap_or_else(|| self.reg(reg_name).unwrap_or(0));
        let mask = self.mask(reg_name, field_name);
        let new_value = (reg_value & !mask) | ((((field_value as u64) << ffs(mask)) & mask as u64) as u32);
        match self.registers.iter_mut().find(|(r, _)| *r == reg_name) {
            Some(e) => e.1 = new_value,
            None => self.registers.push((reg_name, new_value)),
        }
        new_value
    }

    // tmc.FieldHelper.pretty_format
    #[optimize(size)]
    pub fn pretty_format(&self, reg_name: &str, reg_value: u32) -> String {
        // sorted([(mask, name) ...])
        let mut reg_fields: Vec<(u32, &str)> = self.reg_fields(reg_name).iter().map(|(n, m)| (*m, *n)).collect();
        kiln_py::sort(&mut reg_fields);
        let mut fields = String::new();
        for (_, field_name) in reg_fields {
            let field_value = self.get_field(field_name, Some(reg_value), Some(reg_name));
            let sval = (self.field_formatters)(field_name, field_value).unwrap_or_else(|| field_value.to_string());
            if !sval.is_empty() && sval != "0" {
                let _ = write!(fields, " {field_name}={sval}");
            }
        }
        // "%-11s %08x%s" % (reg_name + ":", reg_value, "".join(fields))
        format!("{:<11} {:08x}{}", format!("{reg_name}:"), reg_value, fields)
    }

    // tmc.FieldHelper.get_reg_fields
    #[optimize(size)]
    pub fn get_reg_fields(&self, reg_name: &str, reg_value: u32) -> Vec<(&'static str, i64)> {
        self.reg_fields(reg_name).iter().map(|(f, _)| (*f, self.get_field(f, Some(reg_value), Some(reg_name)))).collect()
    }
}

/// tmc2130.MAX_CURRENT
pub const MAX_CURRENT: f64 = 2.000;

/// tmc2130.TMCCurrentHelper (run_current, hold_current and
/// sense_resistor are the shape's reads); batch hw: also
/// tmc5160.TMC5160CurrentHelper and tmc2240.TMC2240CurrentHelper
pub struct CurrentHelper {
    pub sense_resistor: f64,
    pub req_hold_current: f64,
    pub kind: CurrentKind,
}

/// Which driver's current helper
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CurrentKind {
    /// tmc2130.TMCCurrentHelper (vsense, irun, ihold)
    Vsense,
    /// tmc5160.TMC5160CurrentHelper (globalscaler, irun, ihold)
    Tmc5160,
    /// tmc2240.TMC2240CurrentHelper (its Rref; current_range,
    /// globalscaler, irun, ihold)
    Tmc2240 { rref: f64 },
}

/// tmc5160.VREF and MAX_CURRENT
const TMC5160_VREF: f64 = 0.325;
const TMC5160_MAX_CURRENT: f64 = 10.000;

impl CurrentHelper {
    // tmc2130.TMCCurrentHelper._calc_current_bits
    #[optimize(size)]
    fn calc_current_bits(&self, current: f64, vsense: bool) -> Result<u32, PyExc> {
        let sense_resistor = self.sense_resistor + 0.020;
        let mut vref = 0.32;
        if vsense {
            vref = 0.18;
        }
        let cs = py_int(32. * sense_resistor * current * 2f64.sqrt() / vref + 0.5)?.saturating_sub(1);
        Ok(cs.clamp(0, 31) as u32)
    }

    // tmc2130.TMCCurrentHelper._calc_current_from_bits
    #[optimize(size)]
    fn calc_current_from_bits(&self, cs: i64, vsense: bool) -> f64 {
        let sense_resistor = self.sense_resistor + 0.020;
        let mut vref = 0.32;
        if vsense {
            vref = 0.18;
        }
        (cs + 1) as f64 * vref / (32. * sense_resistor * 2f64.sqrt())
    }

    // tmc2130.TMCCurrentHelper._calc_current: (vsense, irun, ihold)
    #[optimize(size)]
    pub fn calc_current(&self, run_current: f64, hold_current: f64) -> Result<(bool, u32, u32), PyExc> {
        let mut vsense = true;
        let mut irun = self.calc_current_bits(run_current, true)?;
        if irun == 31 {
            let cur = self.calc_current_from_bits(irun as i64, true);
            if cur < run_current {
                let irun2 = self.calc_current_bits(run_current, false)?;
                let cur2 = self.calc_current_from_bits(irun2 as i64, false);
                if (run_current - cur2).abs() < (run_current - cur).abs() {
                    vsense = false;
                    irun = irun2;
                }
            }
        }
        let ihold = self.calc_current_bits(kiln_motion::py::min2(hold_current, run_current), vsense)?;
        Ok((vsense, irun, ihold))
    }

    // tmc2130.TMCCurrentHelper.get_current: (run, hold, req_hold, max)
    // (batch hw: or the 5160's or 2240's)
    #[optimize(size)]
    pub fn get_current(&self, fields: &FieldHelper) -> (f64, f64, f64, f64) {
        match self.kind {
            CurrentKind::Vsense => {}
            CurrentKind::Tmc5160 => {
                // TMC5160CurrentHelper.get_current
                let run_current = self.gs_current_from_field(fields, "irun");
                let hold_current = self.gs_current_from_field(fields, "ihold");
                return (run_current, hold_current, self.req_hold_current, TMC5160_MAX_CURRENT);
            }
            CurrentKind::Tmc2240 { .. } => {
                // TMC2240CurrentHelper.get_current
                let ifs_rms = self.get_ifs_rms(fields, None);
                let run_current = self.gs_current_from_field(fields, "irun");
                let hold_current = self.gs_current_from_field(fields, "ihold");
                return (run_current, hold_current, self.req_hold_current, ifs_rms);
            }
        }
        let irun = fields.get_field("irun", None, None);
        let ihold = fields.get_field("ihold", None, None);
        let vsense = fields.get_field("vsense", None, None) != 0;
        let run_current = self.calc_current_from_bits(irun, vsense);
        let hold_current = self.calc_current_from_bits(ihold, vsense);
        (run_current, hold_current, self.req_hold_current, MAX_CURRENT)
    }

    // tmc2130.TMCCurrentHelper.set_current up to its first register
    // write: that write (CHOPCONF when vsense changes; batch hw: the
    // 5160's and 2240's GLOBALSCALER) with its field already set, then
    // the ihold and irun values, set by the caller after the write (a
    // status read while the write waits sees klippy's fields)
    #[optimize(size)]
    pub fn set_current_begin(&mut self, fields: &mut FieldHelper, run_current: f64, hold_current: f64) -> Result<(Option<(&'static str, u32)>, u32, u32), CommandError> {
        self.req_hold_current = hold_current;
        if self.kind != CurrentKind::Vsense {
            // TMC5160CurrentHelper.set_current / TMC2240CurrentHelper's
            let (gscaler, irun, ihold) = self.gs_calc_current(fields, run_current, hold_current).map_err(PyExc::command)?;
            let val = fields.set_field("globalscaler", gscaler, None, None);
            return Ok((Some(("GLOBALSCALER", val)), ihold, irun));
        }
        let (vsense, irun, ihold) = self.calc_current(run_current, hold_current).map_err(PyExc::command)?;
        let mut first = None;
        if vsense as i64 != fields.get_field("vsense", None, None) {
            let val = fields.set_field("vsense", vsense as u32, None, None);
            first = Some(("CHOPCONF", val));
        }
        Ok((first, ihold, irun))
    }

    // tmc2240.TMC2240CurrentHelper._get_ifs_rms (current_range None: the
    // field's)
    #[optimize(size)]
    pub fn get_ifs_rms(&self, fields: &FieldHelper, current_range: Option<usize>) -> f64 {
        let CurrentKind::Tmc2240 { rref } = self.kind else { unreachable!("ifs_rms of a TMC2240") };
        let current_range = current_range.unwrap_or_else(|| fields.get_field("current_range", None, None) as usize);
        const KIFS: [f64; 4] = [11750., 24000., 36000., 36000.];
        (KIFS[current_range] / rref) / 2f64.sqrt()
    }

    // tmc2240.TMC2240CurrentHelper._calc_current_range
    #[optimize(size)]
    pub fn calc_current_range(&self, fields: &FieldHelper, current: f64) -> usize {
        let mut current_range = 0;
        for cr in 0..4 {
            current_range = cr;
            if current <= self.get_ifs_rms(fields, Some(cr)) {
                break;
            }
        }
        current_range
    }

    // TMC5160CurrentHelper._calc_globalscaler / TMC2240CurrentHelper's
    #[optimize(size)]
    fn calc_globalscaler(&self, fields: &FieldHelper, current: f64) -> Result<u32, PyExc> {
        let g = match self.kind {
            CurrentKind::Tmc2240 { .. } => {
                let ifs_rms = self.get_ifs_rms(fields, None);
                py_int(((current * 256.) / ifs_rms) + 0.5)?
            }
            _ => py_int((current * 256. * 2f64.sqrt() * self.sense_resistor / TMC5160_VREF) + 0.5)?,
        };
        let g = g.max(32);
        Ok(if g >= 256 { 0 } else { g as u32 })
    }

    // TMC5160CurrentHelper._calc_current_bits / TMC2240CurrentHelper's
    #[optimize(size)]
    fn gs_current_bits(&self, fields: &FieldHelper, current: f64, globalscaler: u32) -> Result<u32, PyExc> {
        let gs = if globalscaler == 0 { 256 } else { globalscaler } as f64;
        let cs = match self.kind {
            CurrentKind::Tmc2240 { .. } => {
                let ifs_rms = self.get_ifs_rms(fields, None);
                py_int((current * 256. * 32.) / (gs * ifs_rms) - 1. + 0.5)?
            }
            _ => py_int((current * 256. * 32. * 2f64.sqrt() * self.sense_resistor) / (gs * TMC5160_VREF) - 1. + 0.5)?,
        };
        Ok(cs.clamp(0, 31) as u32)
    }

    // TMC5160CurrentHelper._calc_current / TMC2240CurrentHelper's:
    // (globalscaler, irun, ihold)
    #[optimize(size)]
    pub fn gs_calc_current(&self, fields: &FieldHelper, run_current: f64, hold_current: f64) -> Result<(u32, u32, u32), PyExc> {
        let gscaler = self.calc_globalscaler(fields, run_current)?;
        let irun = self.gs_current_bits(fields, run_current, gscaler)?;
        let ihold = self.gs_current_bits(fields, kiln_motion::py::min2(hold_current, run_current), gscaler)?;
        Ok((gscaler, irun, ihold))
    }

    // TMC5160CurrentHelper._calc_current_from_field / TMC2240's
    #[optimize(size)]
    fn gs_current_from_field(&self, fields: &FieldHelper, field_name: &str) -> f64 {
        let mut globalscaler = fields.get_field("globalscaler", None, None);
        if globalscaler == 0 {
            globalscaler = 256;
        }
        let bits = fields.get_field(field_name, None, None);
        match self.kind {
            CurrentKind::Tmc2240 { .. } => {
                let ifs_rms = self.get_ifs_rms(fields, None);
                (globalscaler * (bits + 1)) as f64 * ifs_rms / (256. * 32.)
            }
            _ => (globalscaler * (bits + 1)) as f64 * TMC5160_VREF / (256. * 32. * 2f64.sqrt() * self.sense_resistor),
        }
    }
}

// tmc.TMCtstepHelper: the TSTEP value for a velocity (step_dist the
// stepper's, mres the field's value)
#[optimize(size)]
pub fn tstep_helper(step_dist: f64, mres: i64, tmc_freq: f64, velocity: f64) -> Result<u32, PyExc> {
    if velocity <= 0. {
        return Ok(0xfffff);
    }
    let step_dist_256 = step_dist / (1i64 << mres) as f64;
    let threshold = py_int(tmc_freq * step_dist_256 / velocity + 0.5)?;
    Ok(threshold.clamp(0, 0xfffff) as u32)
}

/// TMCErrorCheck's reg_info list: [last_value, reg_name, mask, err_mask,
/// cs_actual_mask]
pub struct RegInfo {
    last_value: u32,
    reg_name: &'static str,
    mask: u32,
    err_mask: u32,
    cs_actual_mask: u32,
}

/// tmc.TMCErrorCheck
pub struct ErrorCheck {
    stepper_name: String,
    /// check_timer is set (registered at start_checks)
    pub check_timer: bool,
    /// live mode: the reactor timer (_do_periodic_check)
    pub timer: Option<kiln_reactor::Timer<Host>>,
    last_drv_status: Option<u32>,
    last_drv_fields: Vec<(&'static str, i64)>,
    gstat_reg_info: Option<RegInfo>,
    clear_gstat: bool,
    irun_field: &'static str,
    drv_status_reg_info: RegInfo,
    /// batch hw: the adc_temp register (TMC2240), its last value (read by
    /// the periodic check) and temp_from_adc
    pub adc_temp_reg: Option<&'static str>,
    pub adc_temp: Option<u32>,
    pub temp_from_adc: Option<fn(i64) -> f64>,
}

impl ErrorCheck {
    // tmc.TMCErrorCheck.__init__ (a tmc2209: no tmc2130/tmc2660 quirks,
    // no adc_temp register)
    #[optimize(size)]
    pub fn new(section: &str, fields: &FieldHelper) -> ErrorCheck {
        let stepper_name = section.split_whitespace().skip(1).collect::<Vec<_>>().join(" ");
        // Setup for GSTAT query
        let gstat_reg_info = fields.lookup_register("drv_err").map(|reg_name| RegInfo {
            last_value: 0,
            reg_name,
            mask: 0xffffffff,
            err_mask: 0xffffffff,
            cs_actual_mask: 0,
        });
        // Setup for DRV_STATUS query
        let reg_name = "DRV_STATUS";
        let (mut mask, mut err_mask) = (0, 0);
        let mut clear_gstat = true;
        let mut cs_actual_mask = 0;
        if section.split_whitespace().next() == Some("tmc2130") {
            // TMC2130 driver quirks
            clear_gstat = false;
            cs_actual_mask = fields.mask(reg_name, "cs_actual");
        }
        let err_fields = ["ot", "s2ga", "s2gb", "s2vsa", "s2vsb"];
        let warn_fields = ["otpw", "t120", "t143", "t150", "t157"];
        for f in err_fields.iter().chain(warn_fields.iter()) {
            if let Some((_, m)) = fields.reg_fields(reg_name).iter().find(|(n, _)| n == f) {
                mask |= m;
                if err_fields.contains(f) {
                    err_mask |= m;
                }
            }
        }
        ErrorCheck {
            stepper_name,
            check_timer: false,
            timer: None,
            last_drv_status: None,
            last_drv_fields: Vec::new(),
            gstat_reg_info,
            clear_gstat,
            irun_field: "irun",
            drv_status_reg_info: RegInfo { last_value: 0, reg_name, mask, err_mask, cs_actual_mask },
            // Setup for temperature query
            adc_temp_reg: fields.lookup_register("adc_temp"),
            adc_temp: None,
            temp_from_adc: None,
        }
    }

    // tmc.TMCErrorCheck.get_status: (drv_status, temperature)
    #[optimize(size)]
    fn get_status(&mut self, fields: &FieldHelper) -> (PyVal, PyVal) {
        if !self.check_timer {
            return (PyVal::None, PyVal::None);
        }
        let mut temp = PyVal::None;
        if let (Some(adc_temp), Some(f)) = (self.adc_temp, self.temp_from_adc) {
            let adc = fields.get_field("adc_temp", Some(adc_temp), None);
            temp = PyVal::Float(kiln_motion::py::round_ndigits(f(adc), 2));
        }
        let (last_value, reg_name) = (self.drv_status_reg_info.last_value, self.drv_status_reg_info.reg_name);
        if Some(last_value) != self.last_drv_status {
            self.last_drv_status = Some(last_value);
            let f = fields.get_reg_fields(reg_name, last_value);
            self.last_drv_fields = f.into_iter().filter(|(_, v)| *v != 0).collect();
        }
        let d = self.last_drv_fields.iter().map(|(n, v)| (PyVal::str(n), PyVal::Int(*v as i128))).collect();
        (PyVal::Dict(d), temp)
    }
}

/// One TMC driver: tmc2209.TMC2209 with its TMCCommandHelper
pub struct Tmc {
    /// the config section ("tmc2209 stepper_x"): the status object's name
    pub section: String,
    /// config.get_name().split()[-1]: the STEPPER= mux value
    pub name: String,
    pub stepper_name: String,
    pub fields: FieldHelper,
    pub mcu_tmc: McuTmcUart,
    pub current_helper: CurrentHelper,
    pub echeck_helper: ErrorCheck,
    pub read_registers: &'static [&'static str],
    /// force_move.lookup_stepper at klippy:mcu_identify
    pub stepper: Option<usize>,
    pub mcu_phase_offset: Option<i64>,
    /// the virtual enable's toff (no dedicated enable line)
    pub toff: Option<u32>,
    /// TMCCommandHelper.enable_mutex (made at its first use)
    pub enable_mutex: Option<kiln_reactor::Mutex>,
    /// setup_register_dump's read_translate (None for a tmc2209)
    pub read_translate: Option<ReadTranslate>,
    /// batch hw: tmc2130.MCU_TMC_SPI's chain (index in Tmcs::spi_chains)
    /// and chain position; `mcu_tmc` then only gives the name, the
    /// registers and the frequency
    pub spi: Option<(usize, i64)>,
    /// batch hw: TMCStallguardDump (tmc_sg.rs; None: no DRV_STATUS)
    pub sg: Option<super::tmc_sg::SgDump>,
    /// batch hw: TMCVirtualPinHelper once its virtual endstop is set up
    /// (tmc_vpin.rs)
    pub vpin: Option<super::tmc_vpin::VirtualPin>,
}

impl Tmc {
    #[allow(clippy::too_many_arguments)]
    #[optimize(size)]
    pub fn new(
        section: String,
        name: String,
        stepper_name: String,
        fields: FieldHelper,
        mcu_tmc: McuTmcUart,
        current_helper: CurrentHelper,
        echeck_helper: ErrorCheck,
        read_registers: &'static [&'static str],
    ) -> Tmc {
        Tmc {
            section,
            name,
            stepper_name,
            fields,
            mcu_tmc,
            current_helper,
            echeck_helper,
            read_registers,
            stepper: None,
            mcu_phase_offset: None,
            toff: None,
            enable_mutex: None,
            read_translate: None,
            spi: None,
            sg: None,
            vpin: None,
        }
    }

    // tmc.TMCCommandHelper._get_phases
    #[optimize(size)]
    pub fn get_phases(&self) -> i64 {
        (256i64.checked_shr(self.fields.get_field("mres", None, None) as u32).unwrap_or(0)) * 4
    }

}

/// The TMC drivers and their uarts (Host::tmc)
#[derive(Default)]
pub struct Tmcs {
    pub drivers: Vec<Tmc>,
    pub uarts: Vec<std::rc::Rc<Uart>>,
    /// lookup_tmc_uart_mutex: one reactor mutex per MCU (MCU index)
    pub uart_mutexes: Vec<(usize, kiln_reactor::Mutex)>,
    /// batch hw: the MCU_TMC_SPI_chain objects (hw_tmc_spi.rs)
    pub spi_chains: Vec<super::hw_tmc_spi::SpiChain>,
}

/// A case the batch model can't follow (a Python exception escaping a
/// reactor callback): kiln-host stops as for its other limits
#[optimize(size)]
fn not_ported_exit(msg: &str) -> ! {
    let m = format!("kiln-host: {msg} is not ported");
    log::error(&m);
    eprintln!("{m}");
    std::process::exit(3);
}

impl Host {
    /// tmc.TMCCommandHelper._handle_stepper_enable's enable_disable_cb
    /// (a reactor callback)
    #[optimize(size)]
    pub fn tmc_enable_disable_cb(&mut self, stepper: usize, is_enable: bool) {
        let Some(i) = self.pkg_t.tmc.drivers.iter().position(|t| t.stepper == Some(stepper)) else { return };
        let r = self.reactor.clone();
        let m = self.pkg_t.tmc.drivers[i].enable_mutex.get_or_insert_with(|| r.mutex(false)).clone();
        // with self.enable_mutex
        if let Err(e) = m.lock(self) {
            not_ported_exit(&format!("a pause in tmc's enable callback while pauses are disabled ({e})"));
        }
        let res = if is_enable { self.tmc_do_enable(i) } else { self.tmc_do_disable(i) };
        m.unlock();
        match res {
            Ok(()) => {}
            Err(e) if is_internal(&e) => {
                not_ported_exit(&format!("an exception in tmc's enable callback ({})", e.0.trim_start_matches(crate::gcode::INTERNAL)))
            }
            // except self.printer.command_error as e
            Err(e) => self.invoke_shutdown(&e.0),
        }
    }

    // tmc.TMCCommandHelper._do_enable
    #[optimize(size)]
    fn tmc_do_enable(&mut self, i: usize) -> CResult {
        // (the toff, the registers, start_checks)
        if let Some(toff) = self.pkg_t.tmc.drivers[i].toff {
            // Shared enable via comms handling
            self.pkg_t.tmc.drivers[i].fields.set_field("toff", toff, None, None);
        }
        self.tmc_init_registers(i, None)?;
        let did_reset = self.tmc_start_checks(i)?;
        if did_reset {
            self.pkg_t.tmc.drivers[i].mcu_phase_offset = None;
        }
        // Calculate phase offset
        if self.pkg_t.tmc.drivers[i].mcu_phase_offset.is_some() {
            return Ok(());
        }
        // with gcode.get_mutex()
        self.gcode_mutex_lock();
        if self.pkg_t.tmc.drivers[i].mcu_phase_offset.is_none() {
            let (s, name) = {
                let t = &self.pkg_t.tmc.drivers[i];
                (t.stepper.expect("tmc stepper"), t.stepper_name.clone())
            };
            self.tmc_wait_and_sync(s, &name);
        }
        self.gcode_mutex_unlock();
        Ok(())
    }

    // tmc.TMCCommandHelper._handle_mcu_identify
    #[optimize(size)]
    pub fn tmc_handle_mcu_identify(&mut self, i: usize) -> kiln_config::Result<()> {
        // Lookup stepper object (force_move.lookup_stepper)
        let name = self.pkg_t.tmc.drivers[i].stepper_name.clone();
        let mut w = self.w.borrow_mut();
        let s = w.stepper_by_name(&name).ok_or_else(|| kiln_config::Error::config(format!("Unknown stepper {name}")))?;
        self.pkg_t.tmc.drivers[i].stepper = Some(s);
        // the enable line's state callback (registered at connect in
        // klippy; nothing enables a motor before)
        w.steppers[s].has_tmc = true;
        // Note pulse duration and step_both_edge optimizations available
        w.steppers[s].setup_default_pulse_duration(0.000000100, true);
        Ok(())
    }

    // tmc.TMCCommandHelper._handle_connect
    #[optimize(size)]
    pub fn tmc_handle_connect(&mut self, i: usize) {
        let s = self.pkg_t.tmc.drivers[i].stepper.expect("tmc stepper");
        let (step_both_edge, dedicated) = {
            let w = self.w.borrow();
            let line = &w.enable_lines[w.enable_line(s)];
            (w.steppers[s].step_both_edge, line.pin.is_some_and(|p| w.enable_pins[p].is_dedicated))
        };
        let t = &mut self.pkg_t.tmc.drivers[i];
        // Check if using step on both edges optimization
        if step_both_edge {
            t.fields.set_field("dedge", 1, None, None);
        }
        // Check for soft stepper enable/disable
        if !dedicated {
            t.toff = Some(t.fields.get_field("toff", None, None) as u32);
            t.fields.set_field("toff", 0, None, None);
            log::info(&format!("Enabling TMC virtual enable for '{}'", t.stepper_name));
        }
        // Send init
        if let Err(e) = self.tmc_init_registers(i, None) {
            let name = self.pkg_t.tmc.drivers[i].name.clone();
            log::info(&format!("TMC {name} failed to init: {}", e.0));
        }
    }

    // tmc.TMCCommandHelper._handle_sync_mcu_pos (from _do_enable, after
    // the toolhead's wait_moves)
    #[optimize(size)]
    pub fn tmc_handle_sync_mcu_pos(&mut self, stepper: usize) {
        let Some(i) = self.pkg_t.tmc.drivers.iter().position(|t| t.stepper == Some(stepper)) else { return };
        let mut driver_phase = match self.tmc_query_phase(i) {
            Ok(p) => p,
            Err(e) => {
                let t = &mut self.pkg_t.tmc.drivers[i];
                log::info(&format!("Unable to obtain tmc {} phase", t.stepper_name));
                t.mcu_phase_offset = None;
                let enabled = {
                    let w = self.w.borrow();
                    w.enable_lines[w.enable_line(stepper)].is_enabled
                };
                if enabled {
                    // raise (a command error out of the event: the
                    // caller's, as tmc.py's)
                    not_ported_exit(&format!("a tmc phase query error with the motor enabled ({})", e.0));
                }
                return;
            }
        };
        let t = &self.pkg_t.tmc.drivers[i];
        let w = self.w.borrow();
        let st = &w.steppers[stepper];
        if !st.invert_dir {
            driver_phase = 1023 - driver_phase;
        }
        let phases = t.get_phases();
        if phases == 0 {
            not_ported_exit("the tmc phase with mres above 8 (ZeroDivisionError in an enable callback)");
        }
        let phase = match py_int(driver_phase as f64 / 1024. * phases as f64 + 0.5) {
            Ok(p) => p.rem_euclid(phases),
            Err(e) => not_ported_exit(e.msg),
        };
        let moff = (phase - st.get_mcu_position(None)).rem_euclid(phases);
        drop(w);
        let t = &mut self.pkg_t.tmc.drivers[i];
        if let Some(old) = t.mcu_phase_offset
            && old != moff
        {
            log::warning(&format!("Stepper {} phase change (was {old} now {moff})", t.stepper_name));
        }
        t.mcu_phase_offset = Some(moff);
    }

    /// The driver of a STEPPER= mux value
    #[optimize(size)]
    fn tmc_by_mux(&self) -> Result<usize, CommandError> {
        let v = self.mux_value.as_deref().unwrap_or("");
        self.pkg_t.tmc.drivers.iter().position(|t| t.name == v).ok_or_else(|| internal(format!("kiln-host: no tmc driver '{v}'")))
    }

    /// SET_TMC_FIELD, INIT_TMC, SET_TMC_CURRENT, DUMP_TMC
    #[optimize(size)]
    pub fn tmc_command(&mut self, cmd: &str, gcmd: &mut GCodeCommand) -> CResult {
        let i = self.tmc_by_mux()?;
        match cmd {
            "SET_TMC_FIELD" => self.cmd_set_tmc_field(i, gcmd),
            "INIT_TMC" => self.cmd_init_tmc(i),
            "SET_TMC_CURRENT" => self.cmd_set_tmc_current(i, gcmd),
            _ => self.cmd_dump_tmc(i, gcmd),
        }
    }

    // tmc.TMCCommandHelper.cmd_INIT_TMC
    #[optimize(size)]
    fn cmd_init_tmc(&mut self, i: usize) -> CResult {
        log::info(&format!("INIT_TMC {}", self.pkg_t.tmc.drivers[i].name));
        let print_time = self.mh.th.get_last_move_time();
        self.tmc_init_registers(i, Some(print_time))
    }

    // tmc.TMCCommandHelper.cmd_SET_TMC_FIELD
    #[optimize(size)]
    fn cmd_set_tmc_field(&mut self, i: usize, gcmd: &mut GCodeCommand) -> CResult {
        let field_name = gcmd.get("FIELD", None)?.unwrap().to_lowercase();
        let t = &self.pkg_t.tmc.drivers[i];
        let Some(reg_name) = t.fields.lookup_register(&field_name) else {
            return Err(cerr(format!("Unknown field name '{field_name}'")));
        };
        let value = gcmd.get_int("VALUE", Some(None), Check::NONE)?;
        let velocity = gcmd.get_float("VELOCITY", Some(None), Check::minval(0.))?;
        if value.is_none() == velocity.is_none() {
            return Err(cerr("Specify either VALUE or VELOCITY"));
        }
        let value = match velocity {
            Some(velocity) => {
                let Some(tmc_freq) = t.mcu_tmc.get_tmc_frequency() else {
                    return Err(cerr("VELOCITY parameter not supported by this driver"));
                };
                let step_dist = self.w.borrow().steppers[t.stepper.expect("tmc stepper")].step_dist;
                let mres = t.fields.get_field("mres", None, None);
                tstep_helper(step_dist, mres, tmc_freq, velocity).map_err(PyExc::command)?
            }
            None => py_int_low32(gcmd.get_command_parameters().get("VALUE").expect("VALUE")),
        };
        let reg_val = self.pkg_t.tmc.drivers[i].fields.set_field(&field_name, value, None, None);
        let print_time = self.mh.th.get_last_move_time();
        self.tmc_set_register(i, reg_name, reg_val, Some(print_time))
    }

    // tmc.TMCCommandHelper.cmd_SET_TMC_CURRENT
    #[optimize(size)]
    fn cmd_set_tmc_current(&mut self, i: usize, gcmd: &mut GCodeCommand) -> CResult {
        let t = &self.pkg_t.tmc.drivers[i];
        let (mut prev_cur, mut prev_hold_cur, req_hold_cur, max_cur) = t.current_helper.get_current(&t.fields);
        let run_current = gcmd.get_float("CURRENT", Some(None), Check { minval: Some(Num::F(0.)), maxval: Some(Num::F(max_cur)), ..Check::NONE })?;
        let hold_current = gcmd.get_float("HOLDCURRENT", Some(None), Check { above: Some(Num::F(0.)), maxval: Some(Num::F(max_cur)), ..Check::NONE })?;
        if run_current.is_some() || hold_current.is_some() {
            let run_current = run_current.unwrap_or(prev_cur);
            let hold_current = hold_current.unwrap_or(req_hold_cur);
            let print_time = self.mh.th.get_last_move_time();
            let (first, ihold, irun) = {
                let t = &mut self.pkg_t.tmc.drivers[i];
                t.current_helper.set_current_begin(&mut t.fields, run_current, hold_current)?
            };
            if let Some((reg_name, val)) = first {
                self.tmc_set_register(i, reg_name, val, Some(print_time))?;
            }
            let val = {
                let f = &mut self.pkg_t.tmc.drivers[i].fields;
                f.set_field("ihold", ihold, None, None);
                f.set_field("irun", irun, None, None)
            };
            self.tmc_set_register(i, "IHOLD_IRUN", val, Some(print_time))?;
            let t = &self.pkg_t.tmc.drivers[i];
            (prev_cur, prev_hold_cur, _, _) = t.current_helper.get_current(&t.fields);
        }
        // Report values (a 2209 has a hold current)
        let r = kiln_motion::py::fmt_f;
        self.respond_info(&format!("Run Current: {}A Hold Current: {}A", r(prev_cur, 2), r(prev_hold_cur, 2)), true);
        Ok(())
    }

    // tmc.TMCCommandHelper.cmd_DUMP_TMC
    #[optimize(size)]
    fn cmd_dump_tmc(&mut self, i: usize, gcmd: &mut GCodeCommand) -> CResult {
        log::info(&format!("DUMP_TMC {}", self.pkg_t.tmc.drivers[i].name));
        match gcmd.get_command_parameters().get("REGISTER").cloned() {
            Some(reg_name) => {
                let reg_name = reg_name.to_uppercase();
                let t = &self.pkg_t.tmc.drivers[i];
                let val = t.fields.reg(&reg_name);
                let readable = t.read_registers.contains(&reg_name.as_str());
                if let Some(val) = val
                    && !readable
                {
                    // write-only register
                    let m = t.fields.pretty_format(&reg_name, val);
                    self.respond_info(&m, true);
                } else if readable {
                    // readable register
                    let val = self.tmc_get_register(i, &reg_name)?;
                    let t = &self.pkg_t.tmc.drivers[i];
                    let reg_name = match t.read_translate {
                        Some(f) => f(&t.fields, t.read_registers.iter().find(|r| **r == reg_name).unwrap(), val),
                        None => t.read_registers.iter().find(|r| **r == reg_name).unwrap(),
                    };
                    let m = t.fields.pretty_format(reg_name, val);
                    self.respond_info(&m, true);
                } else {
                    return Err(cerr(format!("Unknown register name '{reg_name}'")));
                }
            }
            None => {
                let t = &self.pkg_t.tmc.drivers[i];
                let mut out = vec!["========== Write-only registers ==========".to_string()];
                for (reg_name, val) in &t.fields.registers {
                    if !t.read_registers.contains(reg_name) {
                        out.push(t.fields.pretty_format(reg_name, *val));
                    }
                }
                out.push("========== Queried registers ==========".to_string());
                for m in out {
                    self.respond_info(&m, true);
                }
                let regs = self.pkg_t.tmc.drivers[i].read_registers;
                for &reg_name in regs {
                    let val = self.tmc_get_register(i, reg_name)?;
                    let t = &self.pkg_t.tmc.drivers[i];
                    let reg_name: &'static str = match t.read_translate {
                        Some(f) => f(&t.fields, reg_name, val),
                        None => reg_name,
                    };
                    let m = t.fields.pretty_format(reg_name, val);
                    self.respond_info(&m, true);
                }
            }
        }
        Ok(())
    }

    /// tmc.TMCCommandHelper.get_status of the driver whose config section
    /// is `name` (None: not a TMC driver)
    #[optimize(size)]
    pub fn tmc_status(&mut self, name: &str) -> Option<PyVal> {
        let i = self.pkg_t.tmc.drivers.iter().position(|t| t.section == name)?;
        let cpos = {
            let t = &self.pkg_t.tmc.drivers[i];
            match (t.stepper, t.mcu_phase_offset) {
                (Some(s), Some(moff)) => PyVal::Float(self.w.borrow().steppers[s].mcu_to_commanded_position(moff)),
                _ => PyVal::None,
            }
        };
        let t = &mut self.pkg_t.tmc.drivers[i];
        let current = t.current_helper.get_current(&t.fields);
        let (drv_status, temperature) = t.echeck_helper.get_status(&t.fields);
        Some(PyVal::dict(vec![
            ("mcu_phase_offset", t.mcu_phase_offset.map_or(PyVal::None, |m| PyVal::Int(m as i128))),
            ("phase_offset_position", cpos),
            ("run_current", PyVal::Float(current.0)),
            ("hold_current", PyVal::Float(current.1)),
            ("drv_status", drv_status),
            ("temperature", temperature),
        ]))
    }
}

#[cfg(test)]
mod tests {
    use super::super::tmc2209::{field_formatter, FIELDS, SIGNED_FIELDS};
    use super::*;

    #[optimize(size)]
    fn helper(sense_resistor: f64) -> CurrentHelper {
        CurrentHelper { sense_resistor, req_hold_current: 0., kind: CurrentKind::Vsense }
    }

    #[test]
    #[optimize(size)]
    fn current_bits() {
        // CPython: tmc2130.TMCCurrentHelper with these sense resistors
        let h = helper(0.10);
        assert_eq!(h.calc_current(0.9, 0.9), Ok((true, 26, 26)));
        assert_eq!(h.calc_current(0.8, 0.4), Ok((true, 23, 11)));
        assert_eq!(h.calc_current(0.7, 0.35), Ok((true, 20, 10)));
        assert_eq!(h.calc_current(2.0, 2.0), Ok((false, 31, 31)));
        assert_eq!(h.calc_current(0.0, 2.0), Ok((true, 0, 0)));
        let h = helper(0.110);
        assert_eq!(h.calc_current(0.6, 0.3), Ok((true, 19, 9)));
        let nan = helper(f64::NAN).calc_current(0.5, 0.5).unwrap_err();
        assert_eq!(nan.kind, "ValueError");
        let inf = helper(1e308).calc_current(0.5, 0.5).unwrap_err();
        assert_eq!(inf.kind, "OverflowError");
        // huge but finite: clamped like Python's big int
        assert_eq!(helper(1e300).calc_current(0.5, 0.5), Ok((true, 31, 31)));
        let f = |cs: i64, vs: bool| helper(0.10).calc_current_from_bits(cs, vs);
        assert_eq!(f(26, true).to_bits(), 0.8949320199392239f64.to_bits());
        assert_eq!(f(23, true).to_bits(), 0.7954951288348658f64.to_bits());
        assert_eq!(f(10, true).to_bits(), 0.36460193404931346f64.to_bits());
    }

    #[test]
    #[optimize(size)]
    fn current_bits_of_one_value() {
        // CPython: _calc_current_bits(0.4174, True) with 0.10 ohm: x is
        // 12.592911806603306, int(x + .5) - 1 = 12
        assert_eq!(helper(0.10).calc_current_bits(0.4174, true), Ok(12));
    }

    #[test]
    #[optimize(size)]
    fn tstep() {
        // CPython: TMCtstepHelper with step_dist 40/3200, 12 MHz
        let sd = 40. / 3200.;
        assert_eq!(tstep_helper(sd, 4, 12000000., 50.), Ok(188));
        assert_eq!(tstep_helper(sd, 4, 12000000., 0.), Ok(0xfffff));
        assert_eq!(tstep_helper(sd, 4, 12000000., 1e-9), Ok(0xfffff));
        assert_eq!(tstep_helper(sd, 4, 12000000., 1e-320).unwrap_err().kind, "OverflowError");
        assert_eq!(tstep_helper(sd, 4, 12000000., f64::NAN).unwrap_err().kind, "ValueError");
    }

    #[test]
    #[optimize(size)]
    fn fields_and_pretty_format() {
        let mut f = FieldHelper::new(FIELDS, SIGNED_FIELDS, field_formatter);
        f.set_field("ihold", 26, None, None);
        f.set_field("irun", 26, None, None);
        f.set_field("iholddelay", 8, None, None);
        assert_eq!(f.pretty_format("IHOLD_IRUN", f.reg("IHOLD_IRUN").unwrap()), "IHOLD_IRUN: 00081a1a ihold=26 irun=26 iholddelay=8");
        assert_eq!(f.pretty_format("DRV_STATUS", 0), "DRV_STATUS: 00000000 cs_actual=0(Reset?)");
        assert_eq!(f.pretty_format("FACTORY_CONF", 0), "FACTORY_CONF: 00000000");
        assert_eq!(f.pretty_format("CHOPCONF", 0), "CHOPCONF:   00000000 mres=0(256usteps)");
        assert_eq!(f.pretty_format("IOIN", 0), "IOIN:       00000000 version=0x0");
        // CPython: pretty_format('DRV_STATUS', 0xc01f0f3f) and MSCURACT's
        // signed fields
        assert_eq!(
            f.pretty_format("DRV_STATUS", 0xc01f0f3f),
            "DRV_STATUS: c01f0f3f otpw=1(OvertempWarning!) ot=1(OvertempError!) s2ga=1(ShortToGND_A!) \
             s2gb=1(ShortToGND_B!) s2vsa=1(ShortToSupply_A!) s2vsb=1(ShortToSupply_B!) t120=1 t143=1 \
             t150=1 t157=1 cs_actual=31 stealth=1 stst=1"
        );
        assert_eq!(f.pretty_format("MSCURACT", 0x01f7_0101), "MSCURACT:   01f70101 cur_a=-255 cur_b=-9");
        assert_eq!(f.get_field("cur_a", Some(0x100), Some("MSCURACT")), -256);
        assert_eq!(f.get_field("cur_a", Some(0xff), Some("MSCURACT")), 255);
        // registers keep their insertion order; a negative value's low bits
        f.set_field("toff", py_int_low32("-1"), None, None);
        assert_eq!(f.registers.iter().map(|r| r.0).collect::<Vec<_>>(), ["IHOLD_IRUN", "CHOPCONF"]);
        assert_eq!(f.reg("CHOPCONF"), Some(0xf));
        assert_eq!(py_int_low32("4294967297"), 1);
        assert_eq!(py_int_low32(" -1_0 "), (-10i32) as u32);
        // CPython: 99999999999999999999999999999999999999999 % 2**32
        assert_eq!(py_int_low32("99999999999999999999999999999999999999999"), 4294967295);
    }
}

// ---- M: the register I/O (tmc_uart.py MCU_TMC_uart) and TMCErrorCheck
// on the Host: they pause (UART queries) in live mode; batch mode reads 0
// and sends nothing, as before ----

impl Host {
    /// lookup_tmc_uart_mutex(mcu)
    #[optimize(size)]
    fn tmc_uart_mutex(&mut self, mcu: usize) -> kiln_reactor::Mutex {
        if let Some((_, m)) = self.pkg_t.tmc.uart_mutexes.iter().find(|(k, _)| *k == mcu) {
            return m.clone();
        }
        let m = self.reactor.mutex(false);
        self.pkg_t.tmc.uart_mutexes.push((mcu, m.clone()));
        m
    }

    #[optimize(size)]
    fn tmc_lock(&mut self, m: &kiln_reactor::Mutex) {
        if let Err(e) = m.lock(self) {
            crate::printer::not_ported_pause_pub(&e);
        }
    }

    /// MCU_TMC_uart_bitbang.reg_read(instance_id, addr, reg): the value
    /// (None: no valid reply) and the reply's receive time
    #[optimize(size)]
    fn tmc_reg_read(&mut self, i: usize, reg: u8) -> Result<(Option<u32>, f64), CommandError> {
        let (u, addr) = {
            let t = &self.pkg_t.tmc.drivers[i];
            (self.pkg_t.tmc.uarts[t.mcu_tmc.uart].clone(), t.mcu_tmc.addr)
        };
        if u.analog_mux.is_some() {
            return Err(internal("kiln-host: TMC uart select pins (MCU_analog_mux) are not ported in live mode"));
        }
        let msg = super::tmc_uart::encode_read(0xf5, addr as u8, reg);
        let cmd = self.tmc_send_cmd(&u, &msg, 10)?;
        let oid = u.oid.get().expect("tmcuart oid") as i64;
        let p = super::live_m::query_async(self, u.mcu, cmd, "tmcuart_response", Some(oid), &u.cq, 0).map_err(cerr)?;
        let read = p.get("read").and_then(kiln_proto::message::Value::as_bytes).unwrap_or(&[]).to_vec();
        Ok((super::tmc_uart::decode_read(reg, &read), p.receive_time))
    }

    /// tmcuart_send oid=%c write=%*s read=%c, encoded
    #[optimize(size)]
    fn tmc_send_cmd(&self, u: &Uart, msg: &[u8], read: i64) -> Result<Vec<u8>, CommandError> {
        use kiln_proto::message::Value;
        let m = super::live_m::mcu_of(self, u.mcu);
        let f = m.serial.get_msgparser().lookup_command("tmcuart_send oid=%c write=%*s read=%c").map_err(|e| internal(e.0))?;
        let oid = u.oid.get().expect("tmcuart oid") as i64;
        f.encode(&[Value::Int(oid), Value::Bytes(msg.to_vec()), Value::Int(read)]).map_err(|e| internal(e.0))
    }

    /// MCU_TMC_uart._do_get_register (the mutex held)
    #[optimize(size)]
    fn tmc_do_get_register(&mut self, i: usize, reg_name: &str) -> Result<(u32, f64), CommandError> {
        let reg = self.pkg_t.tmc.drivers[i].mcu_tmc.reg(reg_name)?;
        for _ in 0..5 {
            if let (Some(v), t) = self.tmc_reg_read(i, reg)? {
                return Ok((v, t));
            }
        }
        let name = self.pkg_t.tmc.drivers[i].mcu_tmc.name.clone();
        Err(cerr(format!("Unable to read tmc uart '{name}' register {reg_name}")))
    }

    /// MCU_TMC_uart.get_register_raw: (value, receive time)
    #[optimize(size)]
    pub fn tmc_get_register_raw(&mut self, i: usize, reg_name: &str) -> Result<(u32, f64), CommandError> {
        if self.pkg_t.tmc.drivers[i].spi.is_some() {
            return self.tmc_spi_get_register_raw(i, reg_name);
        }
        if !super::live_m::is_live(self) {
            // debugoutput: 0, receive time 0.
            self.pkg_t.tmc.drivers[i].mcu_tmc.get_register(reg_name)?;
            return Ok((0, 0.));
        }
        let mcu = self.pkg_t.tmc.uarts[self.pkg_t.tmc.drivers[i].mcu_tmc.uart].mcu;
        let m = self.tmc_uart_mutex(mcu);
        self.tmc_lock(&m);
        let r = self.tmc_do_get_register(i, reg_name);
        m.unlock();
        r
    }

    /// MCU_TMC_uart.get_register
    #[optimize(size)]
    pub fn tmc_get_register(&mut self, i: usize, reg_name: &str) -> Result<u32, CommandError> {
        self.tmc_get_register_raw(i, reg_name).map(|r| r.0)
    }

    /// MCU_TMC_uart.set_register: the write checked through IFCNT
    #[optimize(size)]
    pub fn tmc_set_register(&mut self, i: usize, reg_name: &str, val: u32, print_time: Option<f64>) -> CResult {
        if self.pkg_t.tmc.drivers[i].spi.is_some() {
            return self.tmc_spi_set_register(i, reg_name, val, print_time);
        }
        if !super::live_m::is_live(self) {
            // debugoutput: nothing sent
            return self.pkg_t.tmc.drivers[i].mcu_tmc.set_register(reg_name, val, print_time);
        }
        let reg = self.pkg_t.tmc.drivers[i].mcu_tmc.reg(reg_name)?;
        let (u, addr) = {
            let t = &self.pkg_t.tmc.drivers[i];
            (self.pkg_t.tmc.uarts[t.mcu_tmc.uart].clone(), t.mcu_tmc.addr)
        };
        let m = self.tmc_uart_mutex(u.mcu);
        self.tmc_lock(&m);
        let r = (|| {
            for _ in 0..5 {
                let ifcnt = match self.pkg_t.tmc.drivers[i].mcu_tmc.ifcnt.get() {
                    Some(c) => c,
                    None => {
                        let c = self.tmc_do_get_register(i, "IFCNT")?.0;
                        self.pkg_t.tmc.drivers[i].mcu_tmc.ifcnt.set(Some(c));
                        c
                    }
                };
                // MCU_TMC_uart_bitbang.reg_write
                let mut minclock = 0;
                if let Some(pt) = print_time {
                    minclock = super::live_m::mcu_of(self, u.mcu).clocksync.print_time_to_clock(pt);
                }
                if u.analog_mux.is_some() {
                    return Err(internal("kiln-host: TMC uart select pins (MCU_analog_mux) are not ported in live mode"));
                }
                let msg = super::tmc_uart::encode_write(0xf5, addr as u8, reg | 0x80, val);
                let cmd = self.tmc_send_cmd(&u, &msg, 0)?;
                let oid = u.oid.get().expect("tmcuart oid") as i64;
                super::live_m::query_async(self, u.mcu, cmd, "tmcuart_response", Some(oid), &u.cq, minclock as u64).map_err(cerr)?;
                let new = self.tmc_do_get_register(i, "IFCNT")?.0;
                self.pkg_t.tmc.drivers[i].mcu_tmc.ifcnt.set(Some(new));
                if new == (ifcnt + 1) & 0xff {
                    return Ok(());
                }
            }
            let name = self.pkg_t.tmc.drivers[i].mcu_tmc.name.clone();
            Err(cerr(format!("Unable to write tmc uart '{name}' register {reg_name}")))
        })();
        m.unlock();
        r
    }

    // tmc.TMCCommandHelper._init_registers (no init_callback: not for a
    // 2209, nor the batch hw drivers)
    #[optimize(size)]
    fn tmc_init_registers(&mut self, i: usize, print_time: Option<f64>) -> CResult {
        // Send registers
        let regs: Vec<(&'static str, u32)> = self.pkg_t.tmc.drivers[i].fields.registers.iter().map(|(n, v)| (*n, *v)).collect();
        for (reg_name, val) in regs {
            self.tmc_set_register(i, reg_name, val, print_time)?;
        }
        Ok(())
    }

    // tmc.TMCCommandHelper._query_phase
    #[optimize(size)]
    fn tmc_query_phase(&mut self, i: usize) -> Result<i64, CommandError> {
        let mut field_name = "mscnt";
        if self.pkg_t.tmc.drivers[i].fields.lookup_register(field_name).is_none() {
            // TMC2660 uses MSTEP
            field_name = "mstep";
        }
        let reg_name = self.pkg_t.tmc.drivers[i].fields.lookup_register(field_name).expect("phase register");
        let reg = self.tmc_get_register(i, reg_name)?;
        Ok(self.pkg_t.tmc.drivers[i].fields.get_field(field_name, Some(reg), None))
    }

    // tmc.TMCCommandHelper._do_disable
    #[optimize(size)]
    fn tmc_do_disable(&mut self, i: usize) -> CResult {
        if self.pkg_t.tmc.drivers[i].toff.is_some() {
            let t = &mut self.pkg_t.tmc.drivers[i];
            let val = t.fields.set_field("toff", 0, None, None);
            let reg_name = t.fields.lookup_register("toff").expect("toff");
            self.tmc_set_register(i, reg_name, val, None)?;
        }
        self.tmc_stop_checks(i);
        Ok(())
    }

    // tmc.TMCErrorCheck._query_register (gstat: the GSTAT reg_info, else
    // DRV_STATUS)
    #[optimize(size)]
    fn tmc_query_register(&mut self, i: usize, gstat: bool, mut try_clear: bool) -> Result<u32, CommandError> {
        let (reg_name, mask, err_mask, cs_actual_mask, stepper_name, irun_field) = {
            let ec = &self.pkg_t.tmc.drivers[i].echeck_helper;
            let ri = if gstat { ec.gstat_reg_info.as_ref().expect("GSTAT") } else { &ec.drv_status_reg_info };
            (ri.reg_name, ri.mask, ri.err_mask, ri.cs_actual_mask, ec.stepper_name.clone(), ec.irun_field)
        };
        let mut cleared_flags = 0;
        let mut count = 0;
        loop {
            let val = match self.tmc_get_register(i, reg_name) {
                Ok(v) => v,
                Err(e) => {
                    count += 1;
                    if count < 3 && e.0.starts_with("Unable to read tmc uart") && !is_internal(&e) {
                        // Allow more retries on a TMC UART read error
                        let t = self.monotonic() + 0.050;
                        self.pause(t);
                        continue;
                    }
                    return Err(e);
                }
            };
            let (last_value, check_timer, irun, ihold) = {
                let t = &self.pkg_t.tmc.drivers[i];
                let ec = &t.echeck_helper;
                let ri = if gstat { ec.gstat_reg_info.as_ref().unwrap() } else { &ec.drv_status_reg_info };
                (ri.last_value, ec.check_timer, t.fields.get_field(irun_field, None, None), t.fields.get_field("ihold", None, None))
            };
            if val & mask != last_value & mask {
                let fmt = self.pkg_t.tmc.drivers[i].fields.pretty_format(reg_name, val);
                log::info(&format!("TMC '{stepper_name}' reports {fmt}"));
            }
            {
                let ec = &mut self.pkg_t.tmc.drivers[i].echeck_helper;
                let ri = if gstat { ec.gstat_reg_info.as_mut().unwrap() } else { &mut ec.drv_status_reg_info };
                ri.last_value = val;
            }
            if val & err_mask == 0 {
                if cs_actual_mask == 0 || val & cs_actual_mask != 0 {
                    break;
                }
                if !check_timer || irun < 4 {
                    break;
                }
                if irun_field == "irun" && ihold == 0 {
                    break;
                }
                // CS_ACTUAL field of zero - indicates a driver reset
            }
            count += 1;
            if count >= 3 {
                let fmt = self.pkg_t.tmc.drivers[i].fields.pretty_format(reg_name, val);
                return Err(cerr(format!("TMC '{stepper_name}' reports error: {fmt}")));
            }
            if try_clear && val & err_mask != 0 {
                try_clear = false;
                cleared_flags |= val & err_mask;
                self.tmc_set_register(i, reg_name, val & err_mask, None)?;
            }
        }
        Ok(cleared_flags)
    }

    // tmc.TMCErrorCheck.stop_checks
    #[optimize(size)]
    fn tmc_stop_checks(&mut self, i: usize) {
        let ec = &mut self.pkg_t.tmc.drivers[i].echeck_helper;
        if !ec.check_timer {
            return;
        }
        if let Some(t) = ec.timer.take() {
            self.reactor.unregister_timer(&t);
        }
        self.pkg_t.tmc.drivers[i].echeck_helper.check_timer = false;
    }

    // tmc.TMCErrorCheck.start_checks: true if the driver reported a reset
    #[optimize(size)]
    fn tmc_start_checks(&mut self, i: usize) -> Result<bool, CommandError> {
        if self.pkg_t.tmc.drivers[i].echeck_helper.check_timer {
            self.tmc_stop_checks(i);
        }
        let mut cleared_flags = 0;
        self.tmc_query_register(i, false, false)?;
        if self.pkg_t.tmc.drivers[i].echeck_helper.gstat_reg_info.is_some() {
            let clear = self.pkg_t.tmc.drivers[i].echeck_helper.clear_gstat;
            cleared_flags = self.tmc_query_register(i, true, clear)?;
        }
        // reactor.register_timer(self._do_periodic_check, curtime + 1.)
        // (batch mode: the timer is not modelled, only that it is set)
        if super::live_m::is_live(self) {
            let curtime = self.monotonic();
            let name = format!("_do_periodic_check [{}]", self.pkg_t.tmc.drivers[i].stepper_name);
            let t = self.reactor.register_timer(
                &name,
                std::rc::Rc::new(move |h: &mut Host, eventtime| h.tmc_do_periodic_check(i, eventtime)),
                curtime + 1.,
            );
            self.pkg_t.tmc.drivers[i].echeck_helper.timer = Some(t);
        }
        self.pkg_t.tmc.drivers[i].echeck_helper.check_timer = true;
        if cleared_flags != 0 {
            let reset_mask = self.pkg_t.tmc.drivers[i].fields.mask("GSTAT", "reset");
            if cleared_flags & reset_mask != 0 {
                return Ok(true);
            }
        }
        Ok(false)
    }

    // tmc.TMCErrorCheck._do_periodic_check
    #[optimize(size)]
    fn tmc_do_periodic_check(&mut self, i: usize, eventtime: f64) -> f64 {
        let r = self.tmc_query_register(i, false, false).and_then(|_| {
            if self.pkg_t.tmc.drivers[i].echeck_helper.gstat_reg_info.is_some() {
                self.tmc_query_register(i, true, false)?;
            }
            if let Some(reg) = self.pkg_t.tmc.drivers[i].echeck_helper.adc_temp_reg {
                // _query_temperature: a comms error is ignored
                let v = match self.tmc_get_register(i, reg) {
                    Ok(v) => Some(v),
                    Err(e) if is_internal(&e) => return Err(e),
                    Err(_) => None,
                };
                self.pkg_t.tmc.drivers[i].echeck_helper.adc_temp = v;
            }
            Ok(())
        });
        match r {
            Ok(()) => eventtime + 1.,
            Err(e) if is_internal(&e) => not_ported_exit(&format!("an exception in tmc's check timer ({})", e.0.trim_start_matches(crate::gcode::INTERNAL))),
            Err(e) => {
                self.invoke_shutdown(&e.0);
                kiln_reactor::NEVER
            }
        }
    }
}
