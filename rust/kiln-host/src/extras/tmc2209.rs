//! extras/tmc2209.py: the TMC2209's registers and fields (tmc2208.py's
//! plus its own), their DUMP_TMC formatters (tmc2130.py's and
//! tmc2208.py's FieldFormatters) and `TMC2209.__init__`: the register
//! values the helpers set at load, the TMC UART objects, the commands and
//! event handlers (tmc.rs, tmc_uart.rs).
//!
//! The tables are tmc2209.py's dicts in their order (printed from the
//! pinned module): field_to_register takes a field's last register, DUMP_TMC
//! and the status list fields in this order.


use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::motion_tmc::Tmc2209 as Tmc2209Config;
use kiln_config::printer::{Object, Printer};
use kiln_config::{Error, PyVal, Result};

use super::tmc::{self, CurrentHelper, ErrorCheck, FieldHelper, Tmc};
use super::tmc_uart::{self, McuTmcUart};
use crate::load;

/// tmc2209.TMC_FREQUENCY
pub const TMC_FREQUENCY: f64 = 12000000.;

/// tmc2209.Registers (dict order)
pub const REGISTERS: &[(&str, u8)] = &[
    ("GCONF", 0x00),
    ("GSTAT", 0x01),
    ("IFCNT", 0x02),
    ("SLAVECONF", 0x03),
    ("OTP_PROG", 0x04),
    ("OTP_READ", 0x05),
    ("IOIN", 0x06),
    ("FACTORY_CONF", 0x07),
    ("IHOLD_IRUN", 0x10),
    ("TPOWERDOWN", 0x11),
    ("TSTEP", 0x12),
    ("TPWMTHRS", 0x13),
    ("VACTUAL", 0x22),
    ("MSCNT", 0x6a),
    ("MSCURACT", 0x6b),
    ("CHOPCONF", 0x6c),
    ("DRV_STATUS", 0x6f),
    ("PWMCONF", 0x70),
    ("PWM_SCALE", 0x71),
    ("PWM_AUTO", 0x72),
    ("TCOOLTHRS", 0x14),
    ("COOLCONF", 0x42),
    ("SGTHRS", 0x40),
    ("SG_RESULT", 0x41),
];

/// tmc2209.ReadRegisters
pub const READ_REGISTERS: &[&str] = &[
    "GCONF", "GSTAT", "IFCNT", "OTP_READ", "IOIN", "FACTORY_CONF", "TSTEP", "MSCNT", "MSCURACT", "CHOPCONF", "DRV_STATUS", "PWMCONF", "PWM_SCALE", "PWM_AUTO", "SG_RESULT",
];

/// tmc2209.Fields (dict order; each register's fields in order)
pub const FIELDS: &[(&str, &[(&str, u32)])] = &[
    (
        "GCONF",
        &[("i_scale_analog", 0x1), ("internal_rsense", 0x2), ("en_spreadcycle", 0x4), ("shaft", 0x8), ("index_otpw", 0x10), ("index_step", 0x20), ("pdn_disable", 0x40), ("mstep_reg_select", 0x80), ("multistep_filt", 0x100), ("test_mode", 0x200)],
    ),
    (
        "GSTAT",
        &[("reset", 0x1), ("drv_err", 0x2), ("uv_cp", 0x4)],
    ),
    (
        "IFCNT",
        &[("ifcnt", 0xff)],
    ),
    (
        "SLAVECONF",
        &[("senddelay", 0xf00)],
    ),
    (
        "OTP_PROG",
        &[("otpbit", 0x7), ("otpbyte", 0x30), ("otpmagic", 0xff00)],
    ),
    (
        "OTP_READ",
        &[("otp_fclktrim", 0x1f), ("otp_ottrim", 0x20), ("otp_internalrsense", 0x40), ("otp_tbl", 0x80), ("otp_pwm_grad", 0xf00), ("otp_pwm_autograd", 0x1000), ("otp_tpwmthrs", 0xe000), ("otp_pwm_ofs", 0x10000), ("otp_pwm_reg", 0x20000), ("otp_pwm_freq", 0x40000), ("otp_iholddelay", 0x180000), ("otp_ihold", 0x600000), ("otp_en_spreadcycle", 0x800000)],
    ),
    (
        "IOIN@TMC222x",
        &[("pdn_uart", 0x2), ("spread", 0x4), ("dir", 0x8), ("enn", 0x10), ("step", 0x20), ("ms1", 0x40), ("ms2", 0x80), ("sel_a", 0x100), ("version", 0xff000000)],
    ),
    (
        "IOIN@TMC220x",
        &[("enn", 0x1), ("ms1", 0x4), ("ms2", 0x8), ("diag", 0x10), ("pdn_uart", 0x40), ("step", 0x80), ("sel_a", 0x100), ("dir", 0x200), ("version", 0xff000000)],
    ),
    (
        "FACTORY_CONF",
        &[("fclktrim", 0x1f), ("ottrim", 0x300)],
    ),
    (
        "IHOLD_IRUN",
        &[("ihold", 0x1f), ("irun", 0x1f00), ("iholddelay", 0xf0000)],
    ),
    (
        "TPOWERDOWN",
        &[("tpowerdown", 0xff)],
    ),
    (
        "TSTEP",
        &[("tstep", 0xfffff)],
    ),
    (
        "TPWMTHRS",
        &[("tpwmthrs", 0xfffff)],
    ),
    (
        "VACTUAL",
        &[("vactual", 0xffffff)],
    ),
    (
        "MSCNT",
        &[("mscnt", 0x3ff)],
    ),
    (
        "MSCURACT",
        &[("cur_a", 0x1ff), ("cur_b", 0x1ff0000)],
    ),
    (
        "CHOPCONF",
        &[("toff", 0xf), ("hstrt", 0x70), ("hend", 0x780), ("tbl", 0x18000), ("vsense", 0x20000), ("mres", 0xf000000), ("intpol", 0x10000000), ("dedge", 0x20000000), ("diss2g", 0x40000000), ("diss2vs", 0x80000000)],
    ),
    (
        "DRV_STATUS",
        &[("otpw", 0x1), ("ot", 0x2), ("s2ga", 0x4), ("s2gb", 0x8), ("s2vsa", 0x10), ("s2vsb", 0x20), ("ola", 0x40), ("olb", 0x80), ("t120", 0x100), ("t143", 0x200), ("t150", 0x400), ("t157", 0x800), ("cs_actual", 0x1f0000), ("stealth", 0x40000000), ("stst", 0x80000000)],
    ),
    (
        "PWMCONF",
        &[("pwm_ofs", 0xff), ("pwm_grad", 0xff00), ("pwm_freq", 0x30000), ("pwm_autoscale", 0x40000), ("pwm_autograd", 0x80000), ("freewheel", 0x300000), ("pwm_reg", 0xf000000), ("pwm_lim", 0xf0000000)],
    ),
    (
        "PWM_SCALE",
        &[("pwm_scale_sum", 0xff), ("pwm_scale_auto", 0x1ff0000)],
    ),
    (
        "PWM_AUTO",
        &[("pwm_ofs_auto", 0xff), ("pwm_grad_auto", 0xff0000)],
    ),
    (
        "COOLCONF",
        &[("semin", 0xf), ("seup", 0x60), ("semax", 0xf00), ("sedn", 0x6000), ("seimin", 0x8000)],
    ),
    (
        "IOIN",
        &[("enn", 0x1), ("ms1", 0x4), ("ms2", 0x8), ("diag", 0x10), ("pdn_uart", 0x40), ("step", 0x80), ("spread_en", 0x100), ("dir", 0x200), ("version", 0xff000000)],
    ),
    (
        "SGTHRS",
        &[("sgthrs", 0xff)],
    ),
    (
        "SG_RESULT",
        &[("sg_result", 0x3ff)],
    ),
    (
        "TCOOLTHRS",
        &[("tcoolthrs", 0xfffff)],
    ),
];

/// tmc2208.SignedFields
pub const SIGNED_FIELDS: &[&str] = &["cur_a", "cur_b", "pwm_scale_auto"];

/// tmc2209.FieldFormatters (tmc2130.py's, updated by tmc2208.py's; batch
/// hw: tmc2208.py's are the same keys): the
/// text for a field's value, None for `str(v)`
#[optimize(size)]
pub fn field_formatter(name: &str, v: i64) -> Option<String> {
    let flag = |s: &str| if v != 0 { format!("1({s})") } else { String::new() };
    Some(match name {
        "i_scale_analog" => flag("ExtVREF"),
        "shaft" => flag("Reverse"),
        "reset" => flag("Reset"),
        "drv_err" => flag("ErrorShutdown!"),
        "uv_cp" => flag("Undervoltage!"),
        // "%#x" % v
        "version" => format!("{v:#x}"),
        // "%d(%dusteps)" % (v, 0x100 >> v)
        "mres" => format!("{v}({}usteps)", 0x100i64.checked_shr(v as u32).unwrap_or(0)),
        "otpw" => flag("OvertempWarning!"),
        "ot" => flag("OvertempError!"),
        "s2ga" => flag("ShortToGND_A!"),
        "s2gb" => flag("ShortToGND_B!"),
        "ola" => flag("OpenLoad_A!"),
        "olb" => flag("OpenLoad_B!"),
        "cs_actual" => {
            if v != 0 {
                format!("{v}")
            } else {
                "0(Reset?)".into()
            }
        }
        // tmc2208.py: "%d(%s)" % (v, ["TMC222x", "TMC220x"][v]) (a 1-bit field)
        "sel_a" => format!("{v}({})", if v != 0 { "TMC220x" } else { "TMC222x" }),
        "s2vsa" => flag("ShortToSupply_A!"),
        "s2vsb" => flag("ShortToSupply_B!"),
        _ => return None,
    })
}

/// A config value as set_config_field passes it to set_field (a bool or
/// an int in the field's range)
#[optimize(size)]
pub(crate) fn field_value(v: &PyVal) -> u32 {
    match v {
        PyVal::Bool(b) => *b as u32,
        PyVal::Int(i) => *i as u32,
        other => other.truthy() as u32,
    }
}

/// A TMC UART driver's tables and differences (tmc2209.py, batch hw:
/// tmc2208.py)
pub struct UartSpec {
    /// the module name (its kiln-config shape)
    pub module: &'static str,
    pub registers: &'static [(&'static str, u8)],
    pub read_registers: &'static [&'static str],
    pub fields: tmc::Fields,
    pub signed_fields: &'static [&'static str],
    /// TMC2209: senddelay, coolstep (tcoolthrs)
    pub is_2209: bool,
    /// TMCCommandHelper.setup_register_dump's read_translate
    pub read_translate: Option<tmc::ReadTranslate>,
}

/// tmc2209.py's
pub const SPEC: UartSpec = UartSpec {
    module: "tmc2209",
    registers: REGISTERS,
    read_registers: READ_REGISTERS,
    fields: FIELDS,
    signed_fields: SIGNED_FIELDS,
    is_2209: true,
    read_translate: None,
};

// tmc2209.TMC2209.__init__ (load_config_prefix)
#[optimize(size)]
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_uart_driver(p, config, &SPEC)
}

// TMC2209.__init__ or (batch hw) TMC2208.__init__
#[optimize(size)]
pub fn load_uart_driver(p: &mut Printer, config: &ConfigWrapper, spec: &UartSpec) -> Result<Object> {
    // batch hw: TMCVirtualPinHelper's runtime (sensorless homing)
    p.pins()?.borrow_mut().virtual_endstop_hook = Some(super::tmc_vpin::virtual_endstop_hook);
    let o = (p.registry.shape(spec.module).load_config_prefix.unwrap())(p, config)?;
    let c = o.downcast_ref::<Tmc2209Config>().expect("tmc uart shape");
    let section = config.get_name().to_string();
    let name = section.split_whitespace().last().unwrap_or("").to_string();
    // Setup mcu communication
    let mut fields = FieldHelper::new(spec.fields, spec.signed_fields, field_formatter);
    // Setup fields for UART
    fields.set_field("pdn_disable", 1, None, None);
    if spec.is_2209 {
        fields.set_field("senddelay", 2, None, None); // Avoid tx errors on shared uart
    }
    // tmc2130.TMCCurrentHelper
    let current = CurrentHelper { sense_resistor: c.sense_resistor, req_hold_current: c.hold_current, kind: tmc::CurrentKind::Vsense };
    let (vsense, irun, ihold) = current.calc_current(c.run_current, c.hold_current).map_err(tmc::PyExc::config)?;
    fields.set_field("vsense", vsense as u32, None, None);
    fields.set_field("ihold", ihold, None, None);
    fields.set_field("irun", irun, None, None);
    // TMCCommandHelper: TMCErrorCheck, TMCMicrostepHelper
    let echeck = ErrorCheck::new(&section, &fields);
    fields.set_field("mres", c.mres as u32, None, None);
    fields.set_field("intpol", c.interpolate as u32, None, None);
    // Setup basic register values
    fields.set_field("mstep_reg_select", 1, None, None);
    // TMCStealthchopHelper
    let mut tpwmthrs = 0xfffff;
    let en_pwm_mode = c.stealthchop_threshold.is_some();
    if let Some(v) = c.stealthchop_threshold {
        tpwmthrs = config_tstep(&fields, c.stealthchop_step_dist, v)?;
    }
    fields.set_field("tpwmthrs", tpwmthrs, None, None);
    // (no en_pwm_mode field: TMC2208 uses en_spreadcycle)
    fields.set_field("en_spreadcycle", !en_pwm_mode as u32, None, None);
    // TMCVcoolthrsHelper
    if spec.is_2209 {
        let mut tcoolthrs = 0;
        if let Some(v) = c.coolstep_threshold {
            tcoolthrs = config_tstep(&fields, c.coolstep_step_dist, v)?;
        }
        fields.set_field("tcoolthrs", tcoolthrs, None, None);
    }
    // Allow other registers to be set from the config
    for (f, v) in &c.fields {
        fields.set_field(f, field_value(v), None, None);
    }
    let mcu_tmc = McuTmcUart::new(&name, spec.registers, c.instance_id.clone(), c.addr, TMC_FREQUENCY);
    let mut tmc = Tmc::new(section, name.clone(), c.stepper_name.clone(), fields, mcu_tmc, current, echeck, spec.read_registers);
    tmc.read_translate = spec.read_translate;
    // the MCU objects (tmc_uart.py), the runtime state, the handlers
    let b = load::build(p);
    let i = {
        let mut b = b.borrow_mut();
        b.sync_steppers(p)?;
        let i = b.x.pkg_t.tmc.drivers.len();
        let u = tmc_uart::lookup_uart(&mut b, &c.uart)?;
        let mut tmc = tmc;
        tmc.mcu_tmc.uart = u;
        let mut tmc = tmc;
        // TMCCommandHelper.__init__: TMCStallguardDump(config, mcu_tmc)
        tmc.sg = super::tmc_sg::SgDump::new(&tmc);
        b.x.pkg_t.tmc.drivers.push(tmc);
        i
    };
    let value = kiln_config::PyVal::Str(name);
    for cmd in ["SET_TMC_FIELD", "INIT_TMC", "SET_TMC_CURRENT", "DUMP_TMC"] {
        p.gcode.set_mux_handler(cmd, &value, Cmd::Ported(cmd))?;
    }
    // TMCCommandHelper's stepper:sync_mcu_position and
    // stepper:set_dir_inverted handlers: SET_EXTRUDER_ROTATION_DISTANCE
    // calls Host::tmc_handle_sync_mcu_pos when the direction changes
    // (no MCU position query sends the other in batch mode).
    load::on_with(p, "klippy:mcu_identify", move |h, _| h.tmc_handle_mcu_identify(i));
    load::on_with(p, "klippy:connect", move |h, _| {
        h.tmc_handle_connect(i);
        Ok(())
    });
    Ok(o)
}

// tmc.TMCtstepHelper with config=..., as the helpers call it at load
#[optimize(size)]
fn config_tstep(fields: &FieldHelper, step_dist: Option<f64>, velocity: f64) -> Result<u32> {
    config_tstep_at(fields, step_dist, velocity, TMC_FREQUENCY)
}

// the same at a driver's TMC_FREQUENCY (batch hw: the SPI drivers)
#[optimize(size)]
pub(crate) fn config_tstep_at(fields: &FieldHelper, step_dist: Option<f64>, velocity: f64, tmc_freq: f64) -> Result<u32> {
    if velocity <= 0. {
        return Ok(0xfffff);
    }
    let Some(step_dist) = step_dist else {
        return Err(Error::internal("Exception", "kiln-host: tmc step distance missing"));
    };
    let mres = fields.get_field("mres", None, None);
    tmc::tstep_helper(step_dist, mres, tmc_freq, velocity).map_err(tmc::PyExc::config)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[optimize(size)]
    fn field_to_register_is_the_last() {
        let f = FieldHelper::new(FIELDS, SIGNED_FIELDS, field_formatter);
        // in IOIN@TMC222x, IOIN@TMC220x and tmc2209's IOIN: the last wins
        assert_eq!(f.lookup_register("dir"), Some("IOIN"));
        assert_eq!(f.lookup_register("sel_a"), Some("IOIN@TMC220x"));
        assert_eq!(f.lookup_register("spread"), Some("IOIN@TMC222x"));
        assert_eq!(f.lookup_register("tcoolthrs"), Some("TCOOLTHRS"));
        assert_eq!(f.lookup_register("nope"), None);
    }
}
