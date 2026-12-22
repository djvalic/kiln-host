//! Batch hw: the SPI TMC drivers, extras/tmc2130.py, tmc5160.py and
//! tmc2240.py (a TMC2240 may be on a TMC UART instead): their tables
//! (printed from the pinned modules), DUMP_TMC formatters, the load
//! (the fields in klippy's set_field order) and tmc2130.py's
//! MCU_TMC_SPI / MCU_TMC_SPI_chain register I/O. The rest is the
//! TMC2209's code (tmc.rs: TMCCommandHelper, TMCErrorCheck, the current
//! helpers).
//!
//! MCU_TMC_SPI_chain in batch mode (debugoutput): a read sends the
//! address with spi_send and answers 0; a write is one spi_send at the
//! print time's clock. Live: a read is spi_send then spi_transfer, a
//! write spi_transfer_with_preface (the write, then a dummy read whose
//! answer is the written value), retried up to 5 times.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::hw_tmc_spi::{Kind, TmcSpiChain, TmcSpiDriver, Transport};
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;
use kiln_motion::CommandError;

use super::bus::McuSpi;
use super::tmc::{self, CurrentHelper, CurrentKind, ErrorCheck, FieldHelper, Tmc};
use super::tmc2209::{config_tstep_at, field_formatter, field_value};
use super::tmc_uart::{self, McuTmcUart};
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::printer::Host;

/// extras/tmc2130.py's tables (TMC_FREQUENCY 13.2 MHz)
pub mod tmc2130 {
    /// tmc2130.Registers (dict order)
    pub const REGISTERS: &[(&str, u8)] = &[
        ("GCONF", 0x00),
        ("GSTAT", 0x01),
        ("IOIN", 0x04),
        ("IHOLD_IRUN", 0x10),
        ("TPOWERDOWN", 0x11),
        ("TSTEP", 0x12),
        ("TPWMTHRS", 0x13),
        ("TCOOLTHRS", 0x14),
        ("THIGH", 0x15),
        ("XDIRECT", 0x2d),
        ("MSLUT0", 0x60),
        ("MSLUT1", 0x61),
        ("MSLUT2", 0x62),
        ("MSLUT3", 0x63),
        ("MSLUT4", 0x64),
        ("MSLUT5", 0x65),
        ("MSLUT6", 0x66),
        ("MSLUT7", 0x67),
        ("MSLUTSEL", 0x68),
        ("MSLUTSTART", 0x69),
        ("MSCNT", 0x6a),
        ("MSCURACT", 0x6b),
        ("CHOPCONF", 0x6c),
        ("COOLCONF", 0x6d),
        ("DCCTRL", 0x6e),
        ("DRV_STATUS", 0x6f),
        ("PWMCONF", 0x70),
        ("PWM_SCALE", 0x71),
        ("ENCM_CTRL", 0x72),
        ("LOST_STEPS", 0x73),
    ];

    /// tmc2130.ReadRegisters
    pub const READ_REGISTERS: &[&str] = &[
        "GCONF", "GSTAT", "IOIN", "TSTEP", "XDIRECT", "MSCNT", "MSCURACT", "CHOPCONF", "DRV_STATUS", "PWM_SCALE", "LOST_STEPS",
    ];

    /// tmc2130.Fields (dict order; each register's fields in order)
    pub const FIELDS: &[(&str, &[(&str, u32)])] = &[
        (
            "GCONF",
            &[("i_scale_analog", 0x1), ("internal_rsense", 0x2), ("en_pwm_mode", 0x4), ("enc_commutation", 0x8), ("shaft", 0x10), ("diag0_error", 0x20), ("diag0_otpw", 0x40), ("diag0_stall", 0x80), ("diag1_stall", 0x100), ("diag1_index", 0x200), ("diag1_onstate", 0x400), ("diag1_steps_skipped", 0x800), ("diag0_int_pushpull", 0x1000), ("diag1_pushpull", 0x2000), ("small_hysteresis", 0x4000), ("stop_enable", 0x8000), ("direct_mode", 0x10000), ("test_mode", 0x20000)],
        ),
        (
            "GSTAT",
            &[("reset", 0x1), ("drv_err", 0x2), ("uv_cp", 0x4)],
        ),
        (
            "IOIN",
            &[("step", 0x1), ("dir", 0x2), ("dcen_cfg4", 0x4), ("dcin_cfg5", 0x8), ("drv_enn_cfg6", 0x10), ("dco", 0x20), ("version", 0xff000000)],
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
            "TCOOLTHRS",
            &[("tcoolthrs", 0xfffff)],
        ),
        (
            "THIGH",
            &[("thigh", 0xfffff)],
        ),
        (
            "MSLUT0",
            &[("mslut0", 0xffffffff)],
        ),
        (
            "MSLUT1",
            &[("mslut1", 0xffffffff)],
        ),
        (
            "MSLUT2",
            &[("mslut2", 0xffffffff)],
        ),
        (
            "MSLUT3",
            &[("mslut3", 0xffffffff)],
        ),
        (
            "MSLUT4",
            &[("mslut4", 0xffffffff)],
        ),
        (
            "MSLUT5",
            &[("mslut5", 0xffffffff)],
        ),
        (
            "MSLUT6",
            &[("mslut6", 0xffffffff)],
        ),
        (
            "MSLUT7",
            &[("mslut7", 0xffffffff)],
        ),
        (
            "MSLUTSEL",
            &[("x3", 0xff000000), ("x2", 0xff0000), ("x1", 0xff00), ("w3", 0xc0), ("w2", 0x30), ("w1", 0xc), ("w0", 0x3)],
        ),
        (
            "MSLUTSTART",
            &[("start_sin", 0xff), ("start_sin90", 0xff0000)],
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
            &[("toff", 0xf), ("hstrt", 0x70), ("hend", 0x780), ("fd3", 0x800), ("disfdcc", 0x1000), ("rndtf", 0x2000), ("chm", 0x4000), ("tbl", 0x18000), ("vsense", 0x20000), ("vhighfs", 0x40000), ("vhighchm", 0x80000), ("sync", 0xf00000), ("mres", 0xf000000), ("intpol", 0x10000000), ("dedge", 0x20000000), ("diss2g", 0x40000000)],
        ),
        (
            "COOLCONF",
            &[("semin", 0xf), ("seup", 0x60), ("semax", 0xf00), ("sedn", 0x6000), ("seimin", 0x8000), ("sgt", 0x7f0000), ("sfilt", 0x1000000)],
        ),
        (
            "DRV_STATUS",
            &[("sg_result", 0x3ff), ("fsactive", 0x8000), ("cs_actual", 0x1f0000), ("stallguard", 0x1000000), ("ot", 0x2000000), ("otpw", 0x4000000), ("s2ga", 0x8000000), ("s2gb", 0x10000000), ("ola", 0x20000000), ("olb", 0x40000000), ("stst", 0x80000000)],
        ),
        (
            "PWMCONF",
            &[("pwm_ampl", 0xff), ("pwm_grad", 0xff00), ("pwm_freq", 0x30000), ("pwm_autoscale", 0x40000), ("pwm_symmetric", 0x80000), ("freewheel", 0x300000)],
        ),
        (
            "PWM_SCALE",
            &[("pwm_scale", 0xff)],
        ),
        (
            "LOST_STEPS",
            &[("lost_steps", 0xfffff)],
        ),
    ];

    /// tmc2130.SignedFields
    pub const SIGNED_FIELDS: &[&str] = &["cur_a", "cur_b", "sgt"];
}

/// extras/tmc5160.py's (TMC_FREQUENCY 12 MHz)
pub mod tmc5160 {
    /// tmc5160.Registers (dict order)
    pub const REGISTERS: &[(&str, u8)] = &[
        ("GCONF", 0x00),
        ("GSTAT", 0x01),
        ("IFCNT", 0x02),
        ("SLAVECONF", 0x03),
        ("IOIN", 0x04),
        ("X_COMPARE", 0x05),
        ("OTP_READ", 0x07),
        ("FACTORY_CONF", 0x08),
        ("SHORT_CONF", 0x09),
        ("DRV_CONF", 0x0a),
        ("GLOBALSCALER", 0x0b),
        ("OFFSET_READ", 0x0c),
        ("IHOLD_IRUN", 0x10),
        ("TPOWERDOWN", 0x11),
        ("TSTEP", 0x12),
        ("TPWMTHRS", 0x13),
        ("TCOOLTHRS", 0x14),
        ("THIGH", 0x15),
        ("RAMPMODE", 0x20),
        ("XACTUAL", 0x21),
        ("VACTUAL", 0x22),
        ("VSTART", 0x23),
        ("A1", 0x24),
        ("V1", 0x25),
        ("AMAX", 0x26),
        ("VMAX", 0x27),
        ("DMAX", 0x28),
        ("D1", 0x2a),
        ("VSTOP", 0x2b),
        ("TZEROWAIT", 0x2c),
        ("XTARGET", 0x2d),
        ("VDCMIN", 0x33),
        ("SW_MODE", 0x34),
        ("RAMP_STAT", 0x35),
        ("XLATCH", 0x36),
        ("ENCMODE", 0x38),
        ("X_ENC", 0x39),
        ("ENC_CONST", 0x3a),
        ("ENC_STATUS", 0x3b),
        ("ENC_LATCH", 0x3c),
        ("ENC_DEVIATION", 0x3d),
        ("MSLUT0", 0x60),
        ("MSLUT1", 0x61),
        ("MSLUT2", 0x62),
        ("MSLUT3", 0x63),
        ("MSLUT4", 0x64),
        ("MSLUT5", 0x65),
        ("MSLUT6", 0x66),
        ("MSLUT7", 0x67),
        ("MSLUTSEL", 0x68),
        ("MSLUTSTART", 0x69),
        ("MSCNT", 0x6a),
        ("MSCURACT", 0x6b),
        ("CHOPCONF", 0x6c),
        ("COOLCONF", 0x6d),
        ("DCCTRL", 0x6e),
        ("DRV_STATUS", 0x6f),
        ("PWMCONF", 0x70),
        ("PWM_SCALE", 0x71),
        ("PWM_AUTO", 0x72),
        ("LOST_STEPS", 0x73),
    ];

    /// tmc5160.ReadRegisters
    pub const READ_REGISTERS: &[&str] = &[
        "GCONF", "CHOPCONF", "GSTAT", "DRV_STATUS", "FACTORY_CONF", "IOIN", "LOST_STEPS", "MSCNT", "MSCURACT", "OTP_READ", "PWM_SCALE", "PWM_AUTO", "TSTEP",
    ];

    /// tmc5160.Fields (dict order; each register's fields in order)
    pub const FIELDS: &[(&str, &[(&str, u32)])] = &[
        (
            "COOLCONF",
            &[("semin", 0xf), ("seup", 0x60), ("semax", 0xf00), ("sedn", 0x6000), ("seimin", 0x8000), ("sgt", 0x7f0000), ("sfilt", 0x1000000)],
        ),
        (
            "CHOPCONF",
            &[("toff", 0xf), ("hstrt", 0x70), ("hend", 0x780), ("fd3", 0x800), ("disfdcc", 0x1000), ("chm", 0x4000), ("tbl", 0x18000), ("vhighfs", 0x40000), ("vhighchm", 0x80000), ("tpfd", 0xf00000), ("mres", 0xf000000), ("intpol", 0x10000000), ("dedge", 0x20000000), ("diss2g", 0x40000000), ("diss2vs", 0x80000000)],
        ),
        (
            "DRV_CONF",
            &[("bbmtime", 0x1f), ("bbmclks", 0xf00), ("otselect", 0x30000), ("drvstrength", 0xc0000), ("filt_isense", 0x300000)],
        ),
        (
            "DRV_STATUS",
            &[("sg_result", 0x3ff), ("s2vsa", 0x1000), ("s2vsb", 0x2000), ("stealth", 0x4000), ("fsactive", 0x8000), ("cs_actual", 0x1f0000), ("stallguard", 0x1000000), ("ot", 0x2000000), ("otpw", 0x4000000), ("s2ga", 0x8000000), ("s2gb", 0x10000000), ("ola", 0x20000000), ("olb", 0x40000000), ("stst", 0x80000000)],
        ),
        (
            "FACTORY_CONF",
            &[("factory_conf", 0x1f)],
        ),
        (
            "GCONF",
            &[("recalibrate", 0x1), ("faststandstill", 0x2), ("en_pwm_mode", 0x4), ("multistep_filt", 0x8), ("shaft", 0x10), ("diag0_error", 0x20), ("diag0_otpw", 0x40), ("diag0_stall", 0x80), ("diag1_stall", 0x100), ("diag1_index", 0x200), ("diag1_onstate", 0x400), ("diag1_steps_skipped", 0x800), ("diag0_int_pushpull", 0x1000), ("diag1_poscomp_pushpull", 0x2000), ("small_hysteresis", 0x4000), ("stop_enable", 0x8000), ("direct_mode", 0x10000), ("test_mode", 0x20000)],
        ),
        (
            "GSTAT",
            &[("reset", 0x1), ("drv_err", 0x2), ("uv_cp", 0x4)],
        ),
        (
            "GLOBALSCALER",
            &[("globalscaler", 0xff)],
        ),
        (
            "IHOLD_IRUN",
            &[("ihold", 0x1f), ("irun", 0x1f00), ("iholddelay", 0xf0000)],
        ),
        (
            "IOIN",
            &[("refl_step", 0x1), ("refr_dir", 0x2), ("encb_dcen_cfg4", 0x4), ("enca_dcin_cfg5", 0x8), ("drv_enn", 0x10), ("enc_n_dco_cfg6", 0x20), ("sd_mode", 0x40), ("swcomp_in", 0x80), ("version", 0xff000000)],
        ),
        (
            "LOST_STEPS",
            &[("lost_steps", 0xfffff)],
        ),
        (
            "MSLUT0",
            &[("mslut0", 0xffffffff)],
        ),
        (
            "MSLUT1",
            &[("mslut1", 0xffffffff)],
        ),
        (
            "MSLUT2",
            &[("mslut2", 0xffffffff)],
        ),
        (
            "MSLUT3",
            &[("mslut3", 0xffffffff)],
        ),
        (
            "MSLUT4",
            &[("mslut4", 0xffffffff)],
        ),
        (
            "MSLUT5",
            &[("mslut5", 0xffffffff)],
        ),
        (
            "MSLUT6",
            &[("mslut6", 0xffffffff)],
        ),
        (
            "MSLUT7",
            &[("mslut7", 0xffffffff)],
        ),
        (
            "MSLUTSEL",
            &[("x3", 0xff000000), ("x2", 0xff0000), ("x1", 0xff00), ("w3", 0xc0), ("w2", 0x30), ("w1", 0xc), ("w0", 0x3)],
        ),
        (
            "MSLUTSTART",
            &[("start_sin", 0xff), ("start_sin90", 0xff0000)],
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
            "OTP_READ",
            &[("otp_fclktrim", 0x1f), ("otp_s2_level", 0x20), ("otp_bbm", 0x40), ("otp_tbl", 0x80)],
        ),
        (
            "PWM_AUTO",
            &[("pwm_ofs_auto", 0xff), ("pwm_grad_auto", 0xff0000)],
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
            "TPOWERDOWN",
            &[("tpowerdown", 0xff)],
        ),
        (
            "TPWMTHRS",
            &[("tpwmthrs", 0xfffff)],
        ),
        (
            "TCOOLTHRS",
            &[("tcoolthrs", 0xfffff)],
        ),
        (
            "TSTEP",
            &[("tstep", 0xfffff)],
        ),
        (
            "THIGH",
            &[("thigh", 0xfffff)],
        ),
    ];

    /// tmc5160.SignedFields
    pub const SIGNED_FIELDS: &[&str] = &["cur_a", "cur_b", "sgt", "xactual", "vactual", "pwm_scale_auto"];
}

/// extras/tmc2240.py's (TMC_FREQUENCY 12.5 MHz)
pub mod tmc2240 {
    /// tmc2240.Registers (dict order)
    pub const REGISTERS: &[(&str, u8)] = &[
        ("GCONF", 0x00),
        ("GSTAT", 0x01),
        ("IFCNT", 0x02),
        ("NODECONF", 0x03),
        ("IOIN", 0x04),
        ("DRV_CONF", 0x0a),
        ("GLOBALSCALER", 0x0b),
        ("IHOLD_IRUN", 0x10),
        ("TPOWERDOWN", 0x11),
        ("TSTEP", 0x12),
        ("TPWMTHRS", 0x13),
        ("TCOOLTHRS", 0x14),
        ("THIGH", 0x15),
        ("DIRECT_MODE", 0x2d),
        ("ENCMODE", 0x38),
        ("X_ENC", 0x39),
        ("ENC_CONST", 0x3a),
        ("ENC_STATUS", 0x3b),
        ("ENC_LATCH", 0x3c),
        ("ADC_VSUPPLY_AIN", 0x50),
        ("ADC_TEMP", 0x51),
        ("OTW_OV_VTH", 0x52),
        ("MSLUT0", 0x60),
        ("MSLUT1", 0x61),
        ("MSLUT2", 0x62),
        ("MSLUT3", 0x63),
        ("MSLUT4", 0x64),
        ("MSLUT5", 0x65),
        ("MSLUT6", 0x66),
        ("MSLUT7", 0x67),
        ("MSLUTSEL", 0x68),
        ("MSLUTSTART", 0x69),
        ("MSCNT", 0x6a),
        ("MSCURACT", 0x6b),
        ("CHOPCONF", 0x6c),
        ("COOLCONF", 0x6d),
        ("DRV_STATUS", 0x6f),
        ("PWMCONF", 0x70),
        ("PWM_SCALE", 0x71),
        ("PWM_AUTO", 0x72),
        ("SG4_THRS", 0x74),
        ("SG4_RESULT", 0x75),
        ("SG4_IND", 0x76),
    ];

    /// tmc2240.ReadRegisters
    pub const READ_REGISTERS: &[&str] = &[
        "GCONF", "GSTAT", "IOIN", "DRV_CONF", "GLOBALSCALER", "IHOLD_IRUN", "TPOWERDOWN", "TSTEP", "TPWMTHRS", "TCOOLTHRS", "THIGH", "ADC_VSUPPLY_AIN", "ADC_TEMP", "OTW_OV_VTH", "MSCNT", "MSCURACT", "CHOPCONF", "COOLCONF", "DRV_STATUS", "PWMCONF", "PWM_SCALE", "PWM_AUTO", "SG4_THRS", "SG4_RESULT", "SG4_IND",
    ];

    /// tmc2240.Fields (dict order; each register's fields in order)
    pub const FIELDS: &[(&str, &[(&str, u32)])] = &[
        (
            "COOLCONF",
            &[("semin", 0xf), ("seup", 0x60), ("semax", 0xf00), ("sedn", 0x6000), ("seimin", 0x8000), ("sgt", 0x7f0000), ("sfilt", 0x1000000)],
        ),
        (
            "CHOPCONF",
            &[("toff", 0xf), ("hstrt", 0x70), ("hend", 0x780), ("fd3", 0x800), ("disfdcc", 0x1000), ("chm", 0x4000), ("tbl", 0x18000), ("vhighfs", 0x40000), ("vhighchm", 0x80000), ("tpfd", 0xf00000), ("mres", 0xf000000), ("intpol", 0x10000000), ("dedge", 0x20000000), ("diss2g", 0x40000000), ("diss2vs", 0x80000000)],
        ),
        (
            "DRV_STATUS",
            &[("sg_result", 0x3ff), ("s2vsa", 0x1000), ("s2vsb", 0x2000), ("stealth", 0x4000), ("fsactive", 0x8000), ("cs_actual", 0x1f0000), ("stallguard", 0x1000000), ("ot", 0x2000000), ("otpw", 0x4000000), ("s2ga", 0x8000000), ("s2gb", 0x10000000), ("ola", 0x20000000), ("olb", 0x40000000), ("stst", 0x80000000)],
        ),
        (
            "GCONF",
            &[("faststandstill", 0x2), ("en_pwm_mode", 0x4), ("multistep_filt", 0x8), ("shaft", 0x10), ("diag0_error", 0x20), ("diag0_otpw", 0x40), ("diag0_stall", 0x80), ("diag1_stall", 0x100), ("diag1_index", 0x200), ("diag1_onstate", 0x400), ("diag0_pushpull", 0x1000), ("diag1_pushpull", 0x2000), ("small_hysteresis", 0x4000), ("stop_enable", 0x8000), ("direct_mode", 0x10000)],
        ),
        (
            "GSTAT",
            &[("reset", 0x1), ("drv_err", 0x2), ("uv_cp", 0x4), ("register_reset", 0x8), ("vm_uvlo", 0x10)],
        ),
        (
            "GLOBALSCALER",
            &[("globalscaler", 0xff)],
        ),
        (
            "IHOLD_IRUN",
            &[("ihold", 0x1f), ("irun", 0x1f00), ("iholddelay", 0xf0000), ("irundelay", 0xf000000)],
        ),
        (
            "IOIN",
            &[("step", 0x1), ("dir", 0x2), ("encb", 0x4), ("enca", 0x8), ("drv_enn", 0x10), ("encn", 0x20), ("uart_en", 0x40), ("comp_a", 0x100), ("comp_b", 0x200), ("comp_a1_a2", 0x400), ("comp_b1_b2", 0x800), ("output", 0x1000), ("ext_res_det", 0x2000), ("ext_clk", 0x4000), ("adc_err", 0x8000), ("silicon_rv", 0x70000), ("version", 0xff000000)],
        ),
        (
            "MSLUT0",
            &[("mslut0", 0xffffffff)],
        ),
        (
            "MSLUT1",
            &[("mslut1", 0xffffffff)],
        ),
        (
            "MSLUT2",
            &[("mslut2", 0xffffffff)],
        ),
        (
            "MSLUT3",
            &[("mslut3", 0xffffffff)],
        ),
        (
            "MSLUT4",
            &[("mslut4", 0xffffffff)],
        ),
        (
            "MSLUT5",
            &[("mslut5", 0xffffffff)],
        ),
        (
            "MSLUT6",
            &[("mslut6", 0xffffffff)],
        ),
        (
            "MSLUT7",
            &[("mslut7", 0xffffffff)],
        ),
        (
            "MSLUTSEL",
            &[("x3", 0xff000000), ("x2", 0xff0000), ("x1", 0xff00), ("w3", 0xc0), ("w2", 0x30), ("w1", 0xc), ("w0", 0x3)],
        ),
        (
            "MSLUTSTART",
            &[("start_sin", 0xff), ("start_sin90", 0xff0000), ("offset_sin90", 0xff000000)],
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
            "PWM_AUTO",
            &[("pwm_ofs_auto", 0xff), ("pwm_grad_auto", 0xff0000)],
        ),
        (
            "PWMCONF",
            &[("pwm_ofs", 0xff), ("pwm_grad", 0xff00), ("pwm_freq", 0x30000), ("pwm_autoscale", 0x40000), ("pwm_autograd", 0x80000), ("freewheel", 0x300000), ("pwm_meas_sd_enable", 0x400000), ("pwm_dis_reg_stst", 0x800000), ("pwm_reg", 0xf000000), ("pwm_lim", 0xf0000000)],
        ),
        (
            "PWM_SCALE",
            &[("pwm_scale_sum", 0x3ff), ("pwm_scale_auto", 0x1ff0000)],
        ),
        (
            "TPOWERDOWN",
            &[("tpowerdown", 0xff)],
        ),
        (
            "TPWMTHRS",
            &[("tpwmthrs", 0xfffff)],
        ),
        (
            "TCOOLTHRS",
            &[("tcoolthrs", 0xfffff)],
        ),
        (
            "TSTEP",
            &[("tstep", 0xfffff)],
        ),
        (
            "THIGH",
            &[("thigh", 0xfffff)],
        ),
        (
            "DRV_CONF",
            &[("current_range", 0x3), ("slope_control", 0x30)],
        ),
        (
            "ADC_VSUPPLY_AIN",
            &[("adc_vsupply", 0x1fff), ("adc_ain", 0x1fff0000)],
        ),
        (
            "ADC_TEMP",
            &[("adc_temp", 0x1fff)],
        ),
        (
            "OTW_OV_VTH",
            &[("overvoltage_vth", 0x1fff), ("overtempprewarning_vth", 0x1fff0000)],
        ),
        (
            "SG4_THRS",
            &[("sg4_thrs", 0xff), ("sg4_filt_en", 0x100), ("sg4_angle_offset", 0x200)],
        ),
        (
            "SG4_RESULT",
            &[("sg4_result", 0x3ff)],
        ),
        (
            "SG4_IND",
            &[("sg4_ind_0", 0xff), ("sg4_ind_1", 0xff00), ("sg4_ind_2", 0xff0000), ("sg4_ind_3", 0xff000000)],
        ),
    ];

    /// tmc2240.SignedFields
    pub const SIGNED_FIELDS: &[&str] = &["cur_a", "cur_b", "sgt", "pwm_scale_auto", "offset_sin90"];
}

// tmc2240.FieldFormatters: tmc2130.py's plus the ADC values
#[optimize(size)]
fn tmc2240_formatter(name: &str, v: i64) -> Option<String> {
    use kiln_motion::py::fmt_f;
    Some(match name {
        // "0x%04x(%.1fC)" % (v, ((v - 2038) / 7.7))
        "adc_temp" | "overtempprewarning_vth" => format!("0x{v:04x}({}C)", fmt_f((v - 2038) as f64 / 7.7, 1)),
        // "0x%04x(%.3fV)" % (v, v * 0.009732)
        "adc_vsupply" | "overvoltage_vth" => format!("0x{v:04x}({}V)", fmt_f(v as f64 * 0.009732, 3)),
        // "0x%04x(%.3fmV)" % (v, v * 0.3052)
        "adc_ain" => format!("0x{v:04x}({}mV)", fmt_f(v as f64 * 0.3052, 3)),
        _ => return field_formatter(name, v),
    })
}

// tmc2240._adc_to_celsius
#[optimize(size)]
fn adc_to_celsius(adc_value: i64) -> f64 {
    (adc_value - 2038) as f64 / 7.7
}

/// One tmc2130.MCU_TMC_SPI_chain at run time
pub struct SpiChain {
    /// kiln-config's chain (its identity: one per CS pin)
    obj: Rc<TmcSpiChain>,
    pub spi: Rc<McuSpi>,
    pub mcu: usize,
    pub chain_len: i64,
    /// the status byte of the last register read (TMCStallguardDump's
    /// spi_status)
    pub last_status: u8,
    /// self.mutex (live mode; made at its first use)
    mutex: Option<kiln_reactor::Mutex>,
}

/// The driver's tables and frequency
struct Spec {
    module: &'static str,
    registers: &'static [(&'static str, u8)],
    read_registers: &'static [&'static str],
    fields: tmc::Fields,
    signed_fields: &'static [&'static str],
    formatter: fn(&str, i64) -> Option<String>,
    tmc_frequency: f64,
}

#[optimize(size)]
fn spec(kind: Kind) -> Spec {
    match kind {
        Kind::Tmc2130 => Spec {
            module: "tmc2130",
            registers: tmc2130::REGISTERS,
            read_registers: tmc2130::READ_REGISTERS,
            fields: tmc2130::FIELDS,
            signed_fields: tmc2130::SIGNED_FIELDS,
            formatter: field_formatter,
            tmc_frequency: 13200000.,
        },
        Kind::Tmc5160 => Spec {
            module: "tmc5160",
            registers: tmc5160::REGISTERS,
            read_registers: tmc5160::READ_REGISTERS,
            fields: tmc5160::FIELDS,
            signed_fields: tmc5160::SIGNED_FIELDS,
            formatter: field_formatter,
            tmc_frequency: 12000000.,
        },
        Kind::Tmc2240 => Spec {
            module: "tmc2240",
            registers: tmc2240::REGISTERS,
            read_registers: tmc2240::READ_REGISTERS,
            fields: tmc2240::FIELDS,
            signed_fields: tmc2240::SIGNED_FIELDS,
            formatter: tmc2240_formatter,
            tmc_frequency: 12500000.,
        },
    }
}

#[optimize(size)]
pub fn load_tmc2130(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_driver(p, config, "tmc2130")
}

#[optimize(size)]
pub fn load_tmc5160(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_driver(p, config, "tmc5160")
}

#[optimize(size)]
pub fn load_tmc2240(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_driver(p, config, "tmc2240")
}

// TMC2130.__init__ / TMC5160.__init__ / TMC2240.__init__
#[optimize(size)]
fn load_driver(p: &mut Printer, config: &ConfigWrapper, module: &str) -> Result<Object> {
    // batch hw: TMCVirtualPinHelper's runtime (sensorless homing)
    p.pins()?.borrow_mut().virtual_endstop_hook = Some(super::tmc_vpin::virtual_endstop_hook);
    let o = (p.registry.shape(module).load_config_prefix.unwrap())(p, config)?;
    let c = o.downcast_ref::<TmcSpiDriver>().expect("tmc spi shape");
    let sp = spec(c.kind);
    debug_assert_eq!(sp.module, module);
    let section = config.get_name().to_string();
    let name = section.split_whitespace().last().unwrap_or("").to_string();
    let mut fields = FieldHelper::new(sp.fields, sp.signed_fields, sp.formatter);
    // the current helper
    let kind = match c.kind {
        Kind::Tmc2130 => CurrentKind::Vsense,
        Kind::Tmc5160 => CurrentKind::Tmc5160,
        Kind::Tmc2240 => CurrentKind::Tmc2240 { rref: c.rref },
    };
    let current = CurrentHelper { sense_resistor: c.sense_resistor, req_hold_current: c.hold_current, kind };
    match kind {
        CurrentKind::Vsense => {
            let (vsense, irun, ihold) = current.calc_current(c.run_current, c.hold_current).map_err(tmc::PyExc::config)?;
            fields.set_field("vsense", vsense as u32, None, None);
            fields.set_field("ihold", ihold, None, None);
            fields.set_field("irun", irun, None, None);
        }
        _ => {
            if let CurrentKind::Tmc2240 { .. } = kind {
                let current_range = current.calc_current_range(&fields, c.run_current);
                fields.set_field("current_range", current_range as u32, None, None);
            }
            let (gscaler, irun, ihold) = current.gs_calc_current(&fields, c.run_current, c.hold_current).map_err(tmc::PyExc::config)?;
            fields.set_field("globalscaler", gscaler, None, None);
            fields.set_field("ihold", ihold, None, None);
            fields.set_field("irun", irun, None, None);
        }
    }
    // TMCCommandHelper: TMCErrorCheck, TMCMicrostepHelper
    let mut echeck = ErrorCheck::new(&section, &fields);
    if c.kind == Kind::Tmc2240 {
        echeck.temp_from_adc = Some(adc_to_celsius);
    }
    fields.set_field("mres", c.mres as u32, None, None);
    fields.set_field("intpol", c.interpolate as u32, None, None);
    // TMCWaveTableHelper (and tmc2240's offset_sin90)
    for (f, v) in &c.wave_fields {
        fields.set_field(f, field_value(v), None, None);
    }
    // TMCStealthchopHelper
    let mut tpwmthrs = 0xfffff;
    let en_pwm_mode = c.stealthchop_threshold.is_some();
    if let Some(v) = c.stealthchop_threshold {
        tpwmthrs = config_tstep_at(&fields, c.stealthchop_step_dist, v, sp.tmc_frequency)?;
    }
    fields.set_field("tpwmthrs", tpwmthrs, None, None);
    fields.set_field("en_pwm_mode", en_pwm_mode as u32, None, None);
    // TMCVcoolthrsHelper
    let mut tcoolthrs = 0;
    if let Some(v) = c.coolstep_threshold {
        tcoolthrs = config_tstep_at(&fields, c.coolstep_step_dist, v, sp.tmc_frequency)?;
    }
    fields.set_field("tcoolthrs", tcoolthrs, None, None);
    // TMCVhighHelper
    let mut thigh = 0;
    if let Some(v) = c.high_velocity_threshold {
        thigh = config_tstep_at(&fields, c.high_velocity_step_dist, v, sp.tmc_frequency)?;
    }
    fields.set_field("thigh", thigh, None, None);
    // Allow other registers to be set from the config
    for (f, v) in &c.fields {
        fields.set_field(f, field_value(v), None, None);
    }
    let (instance_id, addr) = match &c.transport {
        Transport::Uart { instance_id, addr, .. } => (instance_id.clone(), *addr),
        Transport::Spi { .. } => (None, 0),
    };
    let mcu_tmc = McuTmcUart::new(&name, sp.registers, instance_id, addr, sp.tmc_frequency);
    let tmc = Tmc::new(section, name.clone(), c.stepper_name.clone(), fields, mcu_tmc, current, echeck, sp.read_registers);
    // the MCU objects (bus.MCU_SPI or tmc_uart.py's), the runtime state
    let b = load::build(p);
    let i = {
        let mut b = b.borrow_mut();
        b.sync_steppers(p)?;
        let i = b.x.pkg_t.tmc.drivers.len();
        let mut tmc = tmc;
        match &c.transport {
            Transport::Uart { uart, .. } => {
                tmc.mcu_tmc.uart = tmc_uart::lookup_uart(&mut b, uart)?;
            }
            Transport::Spi { chain, chain_pos } => {
                let chains = &b.x.pkg_t.tmc.spi_chains;
                let ci = match chains.iter().position(|s| Rc::ptr_eq(&s.obj, chain)) {
                    Some(ci) => ci,
                    None => {
                        // MCU_TMC_SPI_chain: bus.MCU_SPI_from_config(config, 3, ...)
                        let mcu = b.chip(&chain.bus.chip_name)?;
                        let spi = Rc::new(McuSpi::new(mcu, &chain.bus, 3, false));
                        b.register_gen(mcu, spi.clone());
                        let ci = b.x.pkg_t.tmc.spi_chains.len();
                        b.x.pkg_t.tmc.spi_chains.push(SpiChain { obj: chain.clone(), spi, mcu, chain_len: chain.chain_len, last_status: 0, mutex: None });
                        ci
                    }
                };
                tmc.spi = Some((ci, *chain_pos));
            }
        }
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
    load::on_with(p, "klippy:mcu_identify", move |h, _| h.tmc_handle_mcu_identify(i));
    load::on_with(p, "klippy:connect", move |h, _| {
        h.tmc_handle_connect(i);
        Ok(())
    });
    Ok(o)
}

// MCU_TMC_SPI_chain._build_cmd
#[optimize(size)]
fn build_cmd(chain_len: i64, data: [u8; 5], chain_pos: i64) -> Vec<u8> {
    let mut out = vec![0u8; ((chain_len - chain_pos) * 5) as usize];
    out.extend_from_slice(&data);
    out.extend(std::iter::repeat_n(0u8, ((chain_pos - 1) * 5) as usize));
    out
}

// the chain's 5 response bytes of a position:
// pr[(chain_len - chain_pos) * 5 : (chain_len - chain_pos + 1) * 5]
#[optimize(size)]
fn chain_slice(pr: &[u8], chain_len: i64, chain_pos: i64) -> Vec<u8> {
    let a = ((chain_len - chain_pos) * 5) as usize;
    let b = ((chain_len - chain_pos + 1) * 5) as usize;
    pr.get(a.min(pr.len())..b.min(pr.len())).unwrap_or(&[]).to_vec()
}

impl Host {
    #[optimize(size)]
    fn tmc_spi_mcu(&self, mcu: usize) -> std::result::Result<std::sync::Arc<kiln_serial::mcu::Mcu>, CommandError> {
        if super::live_m::is_live(self) {
            return Ok(super::live_m::mcu_of(self, mcu));
        }
        self.batch.as_ref().map(|b| b.mcus[mcu].clone()).ok_or_else(|| internal("kiln-host: the MCUs are not connected"))
    }

    /// MCU_TMC_SPI_chain.mutex
    #[optimize(size)]
    fn tmc_spi_mutex(&mut self, ci: usize) -> kiln_reactor::Mutex {
        if let Some(m) = &self.pkg_t.tmc.spi_chains[ci].mutex {
            return m.clone();
        }
        let m = self.reactor.mutex(false);
        self.pkg_t.tmc.spi_chains[ci].mutex = Some(m.clone());
        m
    }

    #[optimize(size)]
    fn tmc_spi_lock(&mut self, ci: usize) -> Option<kiln_reactor::Mutex> {
        if !super::live_m::is_live(self) {
            // batch mode: never contended
            return None;
        }
        let m = self.tmc_spi_mutex(ci);
        if let Err(e) = m.lock(self) {
            crate::printer::not_ported_pause_pub(&e);
        }
        Some(m)
    }

    /// MCU_TMC_SPI.get_register_raw: (data, #receive_time)
    #[optimize(size)]
    pub fn tmc_spi_get_register_raw(&mut self, i: usize, reg_name: &str) -> std::result::Result<(u32, f64), CommandError> {
        let reg = self.pkg_t.tmc.drivers[i].mcu_tmc.reg(reg_name)?;
        let (ci, chain_pos) = self.pkg_t.tmc.drivers[i].spi.expect("spi driver");
        let m = self.tmc_spi_lock(ci);
        let r = self.tmc_spi_reg_read(ci, reg, chain_pos);
        if let Some(m) = m {
            m.unlock();
        }
        r
    }

    // MCU_TMC_SPI_chain.reg_read
    #[optimize(size)]
    fn tmc_spi_reg_read(&mut self, ci: usize, reg: u8, chain_pos: i64) -> std::result::Result<(u32, f64), CommandError> {
        let (spi, mcu, chain_len) = {
            let c = &self.pkg_t.tmc.spi_chains[ci];
            (c.spi.clone(), c.mcu, c.chain_len)
        };
        let cmd = build_cmd(chain_len, [reg, 0, 0, 0, 0], chain_pos);
        let m = self.tmc_spi_mcu(mcu)?;
        spi.spi_send(&m, &cmd, 0, 0);
        if !super::live_m::is_live(self) {
            // debugoutput: {"spi_status": 0, "data": 0, "#receive_time": .0}
            self.pkg_t.tmc.spi_chains[ci].last_status = 0;
            return Ok((0, 0.));
        }
        let (resp, receive_time) = spi.spi_transfer_live_t(self, &cmd).map_err(cerr)?;
        let pr = chain_slice(&resp, chain_len, chain_pos);
        if pr.len() < 5 {
            return Err(internal("IndexError: bytearray index out of range"));
        }
        let data = u32::from_be_bytes([pr[1], pr[2], pr[3], pr[4]]);
        self.pkg_t.tmc.spi_chains[ci].last_status = pr[0];
        Ok((data, receive_time))
    }

    /// MCU_TMC_SPI.set_register
    #[optimize(size)]
    pub fn tmc_spi_set_register(&mut self, i: usize, reg_name: &str, val: u32, print_time: Option<f64>) -> CResult {
        let reg = self.pkg_t.tmc.drivers[i].mcu_tmc.reg(reg_name)?;
        let (ci, chain_pos) = self.pkg_t.tmc.drivers[i].spi.expect("spi driver");
        let m = self.tmc_spi_lock(ci);
        let r = (|| {
            for _ in 0..5 {
                let v = self.tmc_spi_reg_write(ci, reg, val, chain_pos, print_time)?;
                if v == val {
                    return Ok(());
                }
            }
            let name = self.pkg_t.tmc.drivers[i].mcu_tmc.name.clone();
            Err(cerr(format!("Unable to write tmc spi '{name}' register {reg_name}")))
        })();
        if let Some(m) = m {
            m.unlock();
        }
        r
    }

    // MCU_TMC_SPI_chain.reg_write: the value read back
    #[optimize(size)]
    fn tmc_spi_reg_write(&mut self, ci: usize, reg: u8, val: u32, chain_pos: i64, print_time: Option<f64>) -> std::result::Result<u32, CommandError> {
        let (spi, mcu, chain_len) = {
            let c = &self.pkg_t.tmc.spi_chains[ci];
            (c.spi.clone(), c.mcu, c.chain_len)
        };
        let m = self.tmc_spi_mcu(mcu)?;
        let mut minclock = 0;
        if let Some(pt) = print_time {
            minclock = m.clocksync.print_time_to_clock(pt) as u64;
        }
        let v = val.to_be_bytes();
        let data = [(reg | 0x80), v[0], v[1], v[2], v[3]];
        let write_cmd = build_cmd(chain_len, data, chain_pos);
        if !super::live_m::is_live(self) {
            spi.spi_send(&m, &write_cmd, minclock, 0);
            return Ok(val);
        }
        let dummy_read = build_cmd(chain_len, [0; 5], chain_pos);
        let resp = spi.spi_transfer_with_preface_live(self, &write_cmd, &dummy_read, minclock).map_err(cerr)?;
        let pr = chain_slice(&resp, chain_len, chain_pos);
        if pr.len() < 5 {
            return Err(internal("IndexError: bytearray index out of range"));
        }
        Ok(u32::from_be_bytes([pr[1], pr[2], pr[3], pr[4]]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[optimize(size)]
    fn chain_commands() {
        // CPython: MCU_TMC_SPI_chain(config, 3)._build_cmd([1,2,3,4,5], 2)
        assert_eq!(build_cmd(3, [1, 2, 3, 4, 5], 2), [0, 0, 0, 0, 0, 1, 2, 3, 4, 5, 0, 0, 0, 0, 0]);
        assert_eq!(build_cmd(1, [1, 2, 3, 4, 5], 1), [1, 2, 3, 4, 5]);
        let pr: Vec<u8> = (0..15).collect();
        assert_eq!(chain_slice(&pr, 3, 2), [5, 6, 7, 8, 9]);
        assert_eq!(chain_slice(&pr, 3, 3), [0, 1, 2, 3, 4]);
    }

    #[test]
    #[optimize(size)]
    fn adc_formatters() {
        // CPython: tmc2240.FieldFormatters
        assert_eq!(tmc2240_formatter("adc_temp", 2300).unwrap(), "0x08fc(34.0C)");
        assert_eq!(tmc2240_formatter("adc_temp", 2000).unwrap(), "0x07d0(-4.9C)");
        assert_eq!(tmc2240_formatter("adc_vsupply", 2466).unwrap(), "0x09a2(23.999V)");
        assert_eq!(tmc2240_formatter("adc_ain", 100).unwrap(), "0x0064(30.520mV)");
        assert_eq!(tmc2240_formatter("mres", 4).unwrap(), "4(16usteps)");
    }

    #[test]
    #[optimize(size)]
    fn globalscaler_currents() {
        // CPython: TMC5160CurrentHelper with sense_resistor 0.022 and
        // 0.075; TMC2240CurrentHelper with Rref 12000
        let f = FieldHelper::new(tmc5160::FIELDS, tmc5160::SIGNED_FIELDS, field_formatter);
        let h = CurrentHelper { sense_resistor: 0.022, req_hold_current: 0., kind: CurrentKind::Tmc5160 };
        assert_eq!(h.gs_calc_current(&f, 1.5, 0.9), Ok((37, 31, 18)));
        let h = CurrentHelper { sense_resistor: 0.075, req_hold_current: 0., kind: CurrentKind::Tmc5160 };
        assert_eq!(h.gs_calc_current(&f, 10., 10.), Ok((0, 31, 31)));
        let mut f = FieldHelper::new(tmc2240::FIELDS, tmc2240::SIGNED_FIELDS, tmc2240_formatter);
        let h = CurrentHelper { sense_resistor: 0., req_hold_current: 0., kind: CurrentKind::Tmc2240 { rref: 12000. } };
        assert_eq!(h.calc_current_range(&f, 0.7), 1);
        f.set_field("current_range", 1, None, None);
        assert_eq!(h.gs_calc_current(&f, 0.7, 0.7), Ok((127, 31, 31)));
    }
}
