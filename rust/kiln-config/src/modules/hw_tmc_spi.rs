//! Batch hw: the config shapes of the SPI TMC drivers, extras/tmc2130.py,
//! tmc5160.py and tmc2240.py (a TMC2240 may also be on a TMC UART), with
//! tmc2130.py's MCU_TMC_SPI_chain (lookup_tmc_spi_chain) and the tmc.py
//! helpers they add to the TMC2209's: TMCWaveTableHelper, TMCVhighHelper
//! and the diag0/diag1 virtual pin. Register values are kiln-host's
//! (extras/hw_tmc_spi.rs), from the pub fields.

use super::motion_stepper::state;
use super::motion_tmc::{lookup_tmc_uart_bitbang, stepper_name_of, tmc_microstep_helper, tmc_tstep_helper, tmc_virtual_pin_helper, TmcUartBitbang};
use super::probe::{mcu_spi_from_config, BusConfig};
use crate::configfile::ConfigWrapper;
use crate::error::{Error, Result};
use crate::printer::{Object, Printer, Registry};
use crate::py::PyVal;
use std::cell::RefCell;
use std::rc::Rc;

#[optimize(size)]
pub fn register(r: &mut Registry) {
    r.register("tmc2130", crate::modules::lcp(|p, c| tmc_spi_load(p, c, Kind::Tmc2130)));
    r.register("tmc5160", crate::modules::lcp(|p, c| tmc_spi_load(p, c, Kind::Tmc5160)));
    r.register("tmc2240", crate::modules::lcp(|p, c| tmc_spi_load(p, c, Kind::Tmc2240)));
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Tmc2130,
    Tmc5160,
    Tmc2240,
}

/// tmc2130.MCU_TMC_SPI_chain (one per CS pin)
pub struct TmcSpiChain {
    /// MCU_SPI_from_config(config, 3, default_speed=4000000, share_type)
    pub bus: BusConfig,
    pub chain_len: i64,
    taken_chain_positions: RefCell<Vec<i64>>,
}

/// How the driver's registers are reached
pub enum Transport {
    /// tmc2130.MCU_TMC_SPI: its chain and chain position
    Spi { chain: Rc<TmcSpiChain>, chain_pos: i64 },
    /// tmc_uart.MCU_TMC_uart (a TMC2240 with uart_pin)
    Uart { instance_id: Option<Vec<bool>>, addr: i64, uart: Rc<TmcUartBitbang> },
}

/// One SPI-family driver's config values
pub struct TmcSpiDriver {
    pub kind: Kind,
    pub stepper_name: String,
    pub transport: Transport,
    pub run_current: f64,
    pub hold_current: f64,
    /// tmc2130/tmc5160's sense_resistor (0. for a TMC2240)
    pub sense_resistor: f64,
    /// tmc2240's rref (0. for the others)
    pub rref: f64,
    pub mres: i64,
    pub interpolate: bool,
    /// TMCWaveTableHelper's fields, then tmc2240's offset_sin90
    pub wave_fields: Vec<(String, PyVal)>,
    pub stealthchop_threshold: Option<f64>,
    pub stealthchop_step_dist: Option<f64>,
    pub coolstep_threshold: Option<f64>,
    pub coolstep_step_dist: Option<f64>,
    pub high_velocity_threshold: Option<f64>,
    pub high_velocity_step_dist: Option<f64>,
    /// set_config_field values in the module's order
    pub fields: Vec<(String, PyVal)>,
}

/// (name, default, minval, maxval, kind): kind b'B' a bool default, b'b'
/// an int default read with getboolean, b'i' getint (minval negative for
/// a signed field). Printed from the pinned modules.
type ConfigFields = &'static [(&'static str, i64, i64, i64, u8)];

/// tmc.TMCWaveTableHelper
const WAVE_FIELDS: ConfigFields = &[
    ("mslut0", 0xAAAAB554, 0, 0xffffffff, b'i'),
    ("mslut1", 0x4A9554AA, 0, 0xffffffff, b'i'),
    ("mslut2", 0x24492929, 0, 0xffffffff, b'i'),
    ("mslut3", 0x10104222, 0, 0xffffffff, b'i'),
    ("mslut4", 0xFBFFFFFF, 0, 0xffffffff, b'i'),
    ("mslut5", 0xB5BB777D, 0, 0xffffffff, b'i'),
    ("mslut6", 0x49295556, 0, 0xffffffff, b'i'),
    ("mslut7", 0x00404222, 0, 0xffffffff, b'i'),
    ("w0", 2, 0, 3, b'i'),
    ("w1", 1, 0, 3, b'i'),
    ("w2", 1, 0, 3, b'i'),
    ("w3", 1, 0, 3, b'i'),
    ("x1", 128, 0, 255, b'i'),
    ("x2", 255, 0, 255, b'i'),
    ("x3", 255, 0, 255, b'i'),
    ("start_sin", 0, 0, 255, b'i'),
    ("start_sin90", 247, 0, 255, b'i'),
];

/// tmc2240.TMC2240.__init__'s offset_sin90 (after the wave table)
const OFFSET_SIN90: ConfigFields = &[("offset_sin90", 0, -128, 127, b'i')];

/// tmc2130.TMC2130.__init__'s set_config_field calls
const TMC2130_FIELDS: ConfigFields = &[
    ("toff", 4, 0, 15, b'i'),
    ("hstrt", 0, 0, 7, b'i'),
    ("hend", 7, 0, 15, b'i'),
    ("tbl", 1, 0, 3, b'i'),
    ("vhighfs", 0, 0, 1, b'b'),
    ("vhighchm", 0, 0, 1, b'b'),
    ("semin", 0, 0, 15, b'i'),
    ("seup", 0, 0, 3, b'i'),
    ("semax", 0, 0, 15, b'i'),
    ("sedn", 0, 0, 3, b'i'),
    ("seimin", 0, 0, 1, b'b'),
    ("sgt", 0, -64, 63, b'i'),
    ("sfilt", 0, 0, 1, b'b'),
    ("iholddelay", 8, 0, 15, b'i'),
    ("pwm_ampl", 128, 0, 255, b'i'),
    ("pwm_grad", 4, 0, 255, b'i'),
    ("pwm_freq", 1, 0, 3, b'i'),
    ("pwm_autoscale", 1, 0, 1, b'B'),
    ("freewheel", 0, 0, 3, b'i'),
    ("tpowerdown", 0, 0, 255, b'i'),
];

/// tmc5160.TMC5160.__init__'s
const TMC5160_FIELDS: ConfigFields = &[
    ("multistep_filt", 1, 0, 1, b'B'),
    ("toff", 3, 0, 15, b'i'),
    ("hstrt", 5, 0, 7, b'i'),
    ("hend", 2, 0, 15, b'i'),
    ("fd3", 0, 0, 1, b'b'),
    ("disfdcc", 0, 0, 1, b'b'),
    ("chm", 0, 0, 1, b'b'),
    ("tbl", 2, 0, 3, b'i'),
    ("vhighfs", 0, 0, 1, b'b'),
    ("vhighchm", 0, 0, 1, b'b'),
    ("tpfd", 4, 0, 15, b'i'),
    ("diss2g", 0, 0, 1, b'b'),
    ("diss2vs", 0, 0, 1, b'b'),
    ("semin", 0, 0, 15, b'i'),
    ("seup", 0, 0, 3, b'i'),
    ("semax", 0, 0, 15, b'i'),
    ("sedn", 0, 0, 3, b'i'),
    ("seimin", 0, 0, 1, b'b'),
    ("sgt", 0, -64, 63, b'i'),
    ("sfilt", 0, 0, 1, b'b'),
    ("drvstrength", 0, 0, 3, b'i'),
    ("bbmclks", 4, 0, 15, b'i'),
    ("bbmtime", 0, 0, 31, b'i'),
    ("filt_isense", 0, 0, 3, b'i'),
    ("iholddelay", 6, 0, 15, b'i'),
    ("pwm_ofs", 30, 0, 255, b'i'),
    ("pwm_grad", 0, 0, 255, b'i'),
    ("pwm_freq", 0, 0, 3, b'i'),
    ("pwm_autoscale", 1, 0, 1, b'B'),
    ("pwm_autograd", 1, 0, 1, b'B'),
    ("freewheel", 0, 0, 3, b'i'),
    ("pwm_reg", 4, 0, 15, b'i'),
    ("pwm_lim", 12, 0, 15, b'i'),
    ("tpowerdown", 10, 0, 255, b'i'),
];

/// tmc2240.TMC2240.__init__'s (after offset_sin90)
const TMC2240_FIELDS: ConfigFields = &[
    ("multistep_filt", 1, 0, 1, b'B'),
    ("toff", 3, 0, 15, b'i'),
    ("hstrt", 5, 0, 7, b'i'),
    ("hend", 2, 0, 15, b'i'),
    ("fd3", 0, 0, 1, b'b'),
    ("disfdcc", 0, 0, 1, b'b'),
    ("chm", 0, 0, 1, b'b'),
    ("tbl", 2, 0, 3, b'i'),
    ("vhighfs", 0, 0, 1, b'b'),
    ("vhighchm", 0, 0, 1, b'b'),
    ("tpfd", 4, 0, 15, b'i'),
    ("diss2g", 0, 0, 1, b'b'),
    ("diss2vs", 0, 0, 1, b'b'),
    ("semin", 0, 0, 15, b'i'),
    ("seup", 0, 0, 3, b'i'),
    ("semax", 0, 0, 15, b'i'),
    ("sedn", 0, 0, 3, b'i'),
    ("seimin", 0, 0, 1, b'b'),
    ("sgt", 0, -64, 63, b'i'),
    ("sfilt", 0, 0, 1, b'b'),
    ("iholddelay", 6, 0, 15, b'i'),
    ("irundelay", 4, 0, 15, b'i'),
    ("pwm_ofs", 29, 0, 255, b'i'),
    ("pwm_grad", 0, 0, 255, b'i'),
    ("pwm_freq", 0, 0, 3, b'i'),
    ("pwm_autoscale", 1, 0, 1, b'B'),
    ("pwm_autograd", 1, 0, 1, b'B'),
    ("freewheel", 0, 0, 3, b'i'),
    ("pwm_reg", 4, 0, 15, b'i'),
    ("pwm_lim", 12, 0, 15, b'i'),
    ("tpowerdown", 10, 0, 255, b'i'),
    ("sg4_thrs", 0, 0, 255, b'i'),
    ("sg4_angle_offset", 1, 0, 1, b'b'),
    ("slope_control", 0, 0, 3, b'i'),
];

// tmc.FieldHelper.set_config_field: the config value
#[optimize(size)]
fn config_field(config: &ConfigWrapper, row: &(&'static str, i64, i64, i64, u8)) -> Result<PyVal> {
    let (f, default, minval, maxval, kind) = *row;
    let config_name = format!("driver_{}", f.to_uppercase());
    match kind {
        b'B' => config.getboolean(&config_name).d(PyVal::Bool(default != 0)).val(),
        b'b' => config.getboolean(&config_name).d(PyVal::Int(default)).val(),
        _ => config.getint(&config_name).d(default).minval(minval).maxval(maxval).val(),
    }
}

#[optimize(size)]
fn config_fields(config: &ConfigWrapper, rows: ConfigFields, out: &mut Vec<(String, PyVal)>) -> Result<()> {
    for row in rows {
        out.push((row.0.to_string(), config_field(config, row)?));
    }
    Ok(())
}

// tmc2130.lookup_tmc_spi_chain: (chain, chain_pos)
#[optimize(size)]
fn lookup_tmc_spi_chain(p: &mut Printer, config: &ConfigWrapper) -> Result<(Rc<TmcSpiChain>, i64)> {
    let chain_len = config.getint("chain_length").none().minval(2).oi()?;
    let Some(chain_len) = chain_len else {
        // Simple, non daisy chained SPI connection
        let bus = mcu_spi_from_config(p, config, "cs_pin", 4000000, None)?;
        return Ok((Rc::new(TmcSpiChain { bus, chain_len: 1, taken_chain_positions: RefCell::new(Vec::new()) }), 1));
    };
    // Shared SPI bus - lookup existing MCU_TMC_SPI_chain
    p.lookup_object("pins")?;
    let cs_pin = config.get("cs_pin").s()?;
    let cs = p.lookup_pin(&cs_pin, false, false, Some("tmc_spi_cs"))?;
    let share = format!("{}:{}", cs.chip_name, cs.pin);
    let st = state(p);
    let existing = st.borrow().pin_class.get(&share).cloned();
    let chain: Object = match existing {
        Some(c) => c,
        None => {
            let bus = mcu_spi_from_config(p, config, "cs_pin", 4000000, Some("tmc_spi_cs"))?;
            let c: Object = Rc::new(TmcSpiChain { bus, chain_len, taken_chain_positions: RefCell::new(Vec::new()) });
            st.borrow_mut().pin_class.insert(share, c.clone());
            c
        }
    };
    let Ok(chain) = chain.downcast::<TmcSpiChain>() else {
        return Err(Error::internal("AttributeError", "pin class has no attribute 'chain_len'"));
    };
    if chain_len != chain.chain_len {
        return Err(Error::config("TMC SPI chain must have same length"));
    }
    let chain_pos = config.getint("chain_position").minval(1).maxval(chain_len).i()?;
    if chain.taken_chain_positions.borrow().contains(&chain_pos) {
        return Err(Error::config("TMC SPI chain can not have duplicate position"));
    }
    chain.taken_chain_positions.borrow_mut().push(chain_pos);
    Ok((chain, chain_pos))
}

// tmc2130.TMC2130.__init__, tmc5160.TMC5160.__init__,
// tmc2240.TMC2240.__init__
#[optimize(size)]
fn tmc_spi_load(p: &mut Printer, config: &ConfigWrapper, kind: Kind) -> Result<Object> {
    // Setup mcu communication
    let transport = if kind == Kind::Tmc2240 && config.get("uart_pin").none().os()?.is_some() {
        // tmc_uart.MCU_TMC_uart(config, Registers, self.fields, 7, ...)
        let (instance_id, addr, uart) = lookup_tmc_uart_bitbang(p, config, 7)?;
        Transport::Uart { instance_id, addr, uart }
    } else {
        let (chain, chain_pos) = lookup_tmc_spi_chain(p, config)?;
        Transport::Spi { chain, chain_pos }
    };
    // Allow virtual pins to be created
    tmc_virtual_pin_helper(p, config, true)?;
    // the current helper
    let (mut sense_resistor, mut rref) = (0., 0.);
    let (run_current, hold_current) = match kind {
        Kind::Tmc2130 | Kind::Tmc5160 => {
            // tmc2130.TMCCurrentHelper / tmc5160.TMC5160CurrentHelper
            let (max_current, default_sense) = if kind == Kind::Tmc2130 { (2.0, 0.110) } else { (10.0, 0.075) };
            let run = config.getfloat("run_current").above(0.0).maxval(max_current).f()?;
            let hold = config.getfloat("hold_current").d(max_current).above(0.0).maxval(max_current).f()?;
            sense_resistor = config.getfloat("sense_resistor").d(default_sense).above(0.0).f()?;
            (run, hold)
        }
        Kind::Tmc2240 => {
            // tmc2240.TMC2240CurrentHelper
            rref = config.getfloat("rref").d(12000.).minval(12000.).maxval(60000.).f()?;
            // _get_ifs_rms(3)
            let max_cur = (36000. / rref) / 2f64.sqrt();
            let run = config.getfloat("run_current").above(0.0).maxval(max_cur).f()?;
            let hold = config.getfloat("hold_current").d(max_cur).above(0.0).maxval(max_cur).f()?;
            (run, hold)
        }
    };
    // TMCCommandHelper
    let name = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).last().unwrap_or("").to_string();
    p.load_object(config, "stepper_enable")?;
    // TMCErrorCheck: an adc_temp register (TMC2240)
    if kind == Kind::Tmc2240 {
        p.load_object(config, "heaters")?;
        super::heaters::register_monitor(p, config)?;
    }
    // TMCStallguardDump (BatchBulkHelper.add_mux_endpoint)
    p.register_mux_endpoint("tmc/stallguard_dump", "name", stepper_name_of(config).as_str())?;
    let (mres, interpolate) = tmc_microstep_helper(config)?;
    p.register_mux_command("SET_TMC_FIELD", "STEPPER", name.as_str())?;
    p.register_mux_command("INIT_TMC", "STEPPER", name.as_str())?;
    p.register_mux_command("SET_TMC_CURRENT", "STEPPER", name.as_str())?;
    // TMCCommandHelper.setup_register_dump
    p.register_mux_command("DUMP_TMC", "STEPPER", name.as_str())?;
    // TMCWaveTableHelper (and tmc2240's offset_sin90)
    let mut wave_fields = Vec::new();
    config_fields(config, WAVE_FIELDS, &mut wave_fields)?;
    if kind == Kind::Tmc2240 {
        config_fields(config, OFFSET_SIN90, &mut wave_fields)?;
    }
    // TMCStealthchopHelper, TMCVcoolthrsHelper, TMCVhighHelper
    let mut thresholds = Vec::new();
    for opt in ["stealthchop_threshold", "coolstep_threshold", "high_velocity_threshold"] {
        let v = config.getfloat(opt).none().minval(0.0).of()?;
        let mut step_dist = None;
        if let Some(v) = v {
            step_dist = tmc_tstep_helper(config, v)?;
        }
        thresholds.push((v, step_dist));
    }
    // Allow other registers to be set from the config
    let mut fields = Vec::new();
    let rows = match kind {
        Kind::Tmc2130 => TMC2130_FIELDS,
        Kind::Tmc5160 => TMC5160_FIELDS,
        Kind::Tmc2240 => TMC2240_FIELDS,
    };
    config_fields(config, rows, &mut fields)?;
    Ok(Rc::new(TmcSpiDriver {
        kind,
        stepper_name: stepper_name_of(config),
        transport,
        run_current,
        hold_current,
        sense_resistor,
        rref,
        mres,
        interpolate,
        wave_fields,
        stealthchop_threshold: thresholds[0].0,
        stealthchop_step_dist: thresholds[0].1,
        coolstep_threshold: thresholds[1].0,
        coolstep_step_dist: thresholds[1].1,
        high_velocity_threshold: thresholds[2].0,
        high_velocity_step_dist: thresholds[2].1,
        fields,
    }))
}
