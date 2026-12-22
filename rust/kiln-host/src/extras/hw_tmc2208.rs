//! Batch hw: extras/tmc2208.py, a TMC2208 (or TMC2225) over the TMC
//! UART. Its tables printed from the pinned module, and its
//! read_translate. The rest is the TMC2209's code (tmc2209.rs
//! `load_uart_driver`, tmc.rs, tmc_uart.rs): tmc2208.py is the same
//! driver without addresses, the diag pin, senddelay and coolstep.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;

use super::tmc::FieldHelper;
use super::tmc2209::{load_uart_driver, UartSpec};

/// tmc2208.Registers (dict order)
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
];

/// tmc2208.ReadRegisters
pub const READ_REGISTERS: &[&str] = &[
    "GCONF", "GSTAT", "IFCNT", "OTP_READ", "IOIN", "FACTORY_CONF", "TSTEP", "MSCNT", "MSCURACT", "CHOPCONF", "DRV_STATUS", "PWMCONF", "PWM_SCALE", "PWM_AUTO",
];

/// tmc2208.Fields (dict order; each register's fields in order)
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
];

/// tmc2208.SignedFields
pub const SIGNED_FIELDS: &[&str] = &["cur_a", "cur_b", "pwm_scale_auto"];

// TMC2208.read_translate: IOIN by the chip's sel_a bit
#[optimize(size)]
fn read_translate(fields: &FieldHelper, reg_name: &'static str, val: u32) -> &'static str {
    if reg_name == "IOIN" {
        let drv_type = fields.get_field("sel_a", Some(val), None);
        return if drv_type != 0 { "IOIN@TMC220x" } else { "IOIN@TMC222x" };
    }
    reg_name
}

/// tmc2208.py's
pub const SPEC: UartSpec = UartSpec {
    module: "tmc2208",
    registers: REGISTERS,
    read_registers: READ_REGISTERS,
    fields: FIELDS,
    signed_fields: SIGNED_FIELDS,
    is_2209: false,
    read_translate: Some(read_translate),
};

// tmc2208.load_config_prefix (TMC2208.__init__)
#[optimize(size)]
pub fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_uart_driver(p, config, &SPEC)
}

#[cfg(test)]
mod tests {
    use super::*;
    use super::super::tmc2209::field_formatter;

    // DUMP_TMC's IOIN line as tmc2208.py prints it (CPython at the pin)
    #[test]
    #[optimize(size)]
    fn ioin_translate() {
        let f = FieldHelper::new(FIELDS, SIGNED_FIELDS, field_formatter);
        assert_eq!(read_translate(&f, "IOIN", 0x2000_0101), "IOIN@TMC220x");
        assert_eq!(read_translate(&f, "IOIN", 0x2000_0001), "IOIN@TMC222x");
        assert_eq!(read_translate(&f, "GCONF", 0x100), "GCONF");
    }
}
