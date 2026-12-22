//! extras/lis2dw.py (LIS2DW type, SPI or I2C) with adxl345.py's
//! AccelCommandHelper and bulk_sensor.py's helpers (bulk_sensor.rs).
//!
//! The config reads are kiln-config's shape (modules/probe.rs
//! `lis2dw_load_config`, adxl345's command helper and axes map, bus.py's
//! MCU_SPI_from_config). The MCU objects are bus.rs's McuSpi and the chip
//! (`config_lis2dw` and the `query_lis2dw` restart command, added at
//! construction).
//!
//! Live mode (stage 7 accelerometer): the register reads are spi_transfer
//! queries, a measurement is _start_measurements (WHO_AM_I, the register
//! setup, query_lis2dw, FixedFreqReader.note_start's status query), the
//! batch timer's _process_batch (sensor_bulk_status, the queued
//! sensor_bulk_data with ClockSyncRegression's times, _convert_samples) and
//! _finish_measurements; ACCELEROMETER_MEASURE, ACCELEROMETER_QUERY,
//! lis2dw/dump_lis2dw (BatchBulkHelper's API clients) and
//! resonance_tester's clients (start_internal_client) run on them.
//!
//! Batch mode: every register read is an spi_transfer, which mcu.py
//! answers with DummyResponse (response `b''`), so `read_reg`'s
//! `response[1]` raises IndexError: ACCELEROMETER_DEBUG_READ, the register
//! check of ACCELEROMETER_DEBUG_WRITE (after its spi_send went out) and
//! every measurement start (ACCELEROMETER_QUERY, ACCELEROMETER_MEASURE,
//! resonance_tester's commands, the API stream: `_start_measurements`
//! reads WHO_AM_I first) are an internal error, klippy's shutdown.
//!
//! Batch hw: an [adxl345] is the same object with `kind`
//! AccelKind::Adxl345; its chip code is hw_adxl345.rs. An [lis3dh]
//! (lis3dh.py: LIS2DW with LIS3DH_TYPE) is AccelKind::Lis3dh: its scale,
//! data rate, WHO_AM_I and register setup. An [mpu9250], [icm20948] or
//! [bmi160] is AccelKind::Mpu9250/Icm20948/Bmi160 (hw_accel.rs). A chip
//! can sit on I2C (AccelBus::I2c, bus.rs's McuI2c): its register reads
//! are then i2c_read queries.

use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::probe::{self as shape, Lis2dw as Lis2dwConfig};
use kiln_config::printer::{Object, Printer};
use kiln_config::{PyVal as CPyVal, Result};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::{py, toolhead};
use kiln_serial::log;
use kiln_serial::mcu::Mcu;

use super::adxl345::{self, AccelQuery};
use super::bulk_sensor::{self, Batch, BatchBulk, BulkQueue, Client, FixedFreqReader, Owner, Status};
use super::bus::{McuI2c, McuSpi};
use super::live_m;
use crate::gcode::{cerr, internal, CResult};
use crate::load;
use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::printer::Host;
use crate::pyval::PyVal;

// lis2dw.py's registers
const REG_LIS2DW_WHO_AM_I_ADDR: u8 = 0x0F;
const REG_LIS2DW_CTRL_REG1_ADDR: u8 = 0x20;
const REG_LIS2DW_CTRL_REG2_ADDR: u8 = 0x21;
const REG_LIS2DW_CTRL_REG6_ADDR: u8 = 0x25;
const REG_LIS2DW_FIFO_CTRL: u8 = 0x2E;
const REG_MOD_READ: u8 = 0x80;
const LIS2DW_DEV_ID: u8 = 0x44;
const LIS3DH_DEV_ID: u8 = 0x33;
const REG_LIS2DW_CTRL_REG4_ADDR: u8 = 0x23;
const REG_LIS2DW_CTRL_REG5_ADDR: u8 = 0x24;

/// lis2dw.FREEFALL_ACCEL, LIS2DW_SCALE
const FREEFALL_ACCEL: f64 = 9.80665;
fn lis2dw_scale() -> f64 {
    FREEFALL_ACCEL * 1.952 / 4.
}

/// lis2dw.LIS3DH_SCALE
fn lis3dh_scale() -> f64 {
    FREEFALL_ACCEL * 11.718 / 16.
}

/// lis2dw.BATCH_UPDATES, LIS2DW.data_rate (LIS2DW type)
const BATCH_UPDATES: f64 = 0.100;
const DATA_RATE: i64 = 1600;
/// LIS2DW.data_rate (LIS3DH type)
const LIS3DH_DATA_RATE: i64 = 1344;

const QUERY_LIS2DW: &str = "query_lis2dw oid=%c rest_ticks=%u";
const QUERY_STATUS: &str = "query_lis2dw_status oid=%c";

/// The chip's bus (bus.MCU_SPI or, batch hw, bus.MCU_I2C)
pub enum AccelBus {
    Spi(Rc<McuSpi>),
    I2c(Rc<McuI2c>),
}

impl AccelBus {
    pub fn mcu(&self) -> usize {
        match self {
            AccelBus::Spi(s) => s.mcu,
            AccelBus::I2c(i) => i.mcu,
        }
    }

    /// get_command_queue()
    pub fn cq(&self) -> kiln_serial::serialqueue::CommandQueue {
        match self {
            AccelBus::Spi(s) => s.cq.clone(),
            AccelBus::I2c(i) => i.cq.clone(),
        }
    }

    pub fn spi(&self) -> &Rc<McuSpi> {
        match self {
            AccelBus::Spi(s) => s,
            AccelBus::I2c(_) => panic!("an SPI chip's bus"),
        }
    }

    pub fn is_spi(&self) -> bool {
        matches!(self, AccelBus::Spi(_))
    }
}

/// The chip's own MCU object: create_oid() and the add_config_cmd calls
/// of LIS2DW.__init__ (construction time); its _build_config adds no
/// command, only lookups
pub struct ChipObj {
    pub what: String,
    pub kind: AccelKind,
    /// bus_oid_type: spi (false) or i2c
    pub i2c: bool,
    pub oid: Cell<Option<u32>>,
    /// the FixedFreqReader's BulkDataQueue
    pub queue: BulkQueue,
}

/// The chip type of an accelerometer in pkg_e.accels
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AccelKind {
    Lis2dw,
    /// batch hw: lis3dh.py (LIS2DW with LIS3DH_TYPE)
    Lis3dh,
    /// batch hw: adxl345.ADXL345 (hw_adxl345.rs)
    Adxl345,
    /// batch hw: mpu9250.MPU9250, icm20948.ICM20948, bmi160.BMI160
    /// (hw_accel.rs)
    Mpu9250,
    Icm20948,
    Bmi160,
}

impl AccelKind {
    /// the query and status commands' formats
    pub fn query_fmts(self) -> (&'static str, &'static str) {
        match self {
            AccelKind::Lis2dw | AccelKind::Lis3dh => (QUERY_LIS2DW, QUERY_STATUS),
            AccelKind::Adxl345 => (super::hw_adxl345::QUERY_ADXL345, super::hw_adxl345::QUERY_STATUS),
            AccelKind::Mpu9250 => ("query_mpu9250 oid=%c rest_ticks=%u", "query_mpu9250_status oid=%c"),
            AccelKind::Icm20948 => ("query_icm20948 oid=%c rest_ticks=%u", "query_icm20948_status oid=%c"),
            AccelKind::Bmi160 => ("query_bmi160 oid=%c rest_ticks=%u", "query_bmi160_status oid=%c"),
        }
    }
}

impl McuObject for ChipObj {
    // LIS2DW.__init__: config_lis2dw (bus_oid: the MCU_SPI made just
    // before), query_lis2dw rest_ticks=0 on_restart
    fn gen_cmd(&self, _mcu: &BuildCtx) -> Result<GenCmd> {
        let bus_type = if self.i2c { "i2c" } else { "spi" };
        match self.kind {
            AccelKind::Adxl345 => return Ok(super::hw_adxl345::gen_cmd(&self.what)),
            AccelKind::Mpu9250 | AccelKind::Icm20948 | AccelKind::Bmi160 => return Ok(super::hw_accel::gen_cmd(&self.what, self.kind, bus_type)),
            _ => {}
        }
        let lis_type = if self.kind == AccelKind::Lis3dh { "LIS3DH" } else { "LIS2DW" };
        let mut g = GenCmd::early(&self.what, format!("config_lis2dw oid={{oid}} bus_oid={{prev_oid}} bus_oid_type={bus_type} lis_chip_type={lis_type}"));
        g.restart = vec!["query_lis2dw oid={oid} rest_ticks=0".into()];
        Ok(g)
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    /// _build_config: lookup_command, FixedFreqReader.setup_query_command
    /// (lookup_query_command with sensor_bulk_status, the BulkDataQueue's
    /// sensor_bulk_data handler on the serial thread)
    fn connect(&self, mcu: &Arc<Mcu>) -> std::result::Result<(), String> {
        let mp = mcu.serial.get_msgparser();
        let (query, status) = self.kind.query_fmts();
        for f in [
            query,
            status,
            "sensor_bulk_status oid=%c clock=%u query_ticks=%u next_sequence=%hu buffered=%u possible_overflows=%hu",
            bulk_sensor_fmt(),
        ] {
            mp.lookup_command(f).map_err(|e| e.0)?;
        }
        let oid = self.oid.get().map(|o| o as i64);
        mcu.serial.register_response(Some(bulk_sensor::bulk_handler(&self.queue)), "sensor_bulk_data", oid);
        Ok(())
    }
}

/// bulk_sensor.SENSOR_BULK_FMT
fn bulk_sensor_fmt() -> &'static str {
    "sensor_bulk_data oid=%c sequence=%hu data=%*s"
}

/// lis2dw.LIS2DW (with its AccelCommandHelper, FixedFreqReader and
/// BatchBulkHelper)
pub struct Lis2dw {
    /// lis2dw or (batch hw) adxl345
    pub kind: AccelKind,
    /// ADXL345.data_rate (the lis2dw's is DATA_RATE)
    pub data_rate: i64,
    /// config.get_name()
    pub full_name: String,
    /// AccelCommandHelper.base_name, .name (the mux values: name, and
    /// None for a section without a name)
    pub base_name: String,
    pub name: String,
    pub default_chip: bool,
    pub bus: AccelBus,
    pub chip: Rc<ChipObj>,
    /// (index, scale) per output axis
    pub axes_map: Vec<(usize, f64)>,
    pub ffreader: FixedFreqReader,
    pub bulk: BatchBulk,
    pub last_error_count: i64,
    /// AccelCommandHelper.bg_client
    pub bg_client: Option<Rc<RefCell<AccelQuery>>>,
}

// lis2dw.load_config / load_config_prefix (LIS2DW.__init__, LIS2DW type)
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_typed(p, config, AccelKind::Lis2dw)
}

// lis3dh.load_config / load_config_prefix (LIS2DW.__init__, LIS3DH type)
pub fn load_config_lis3dh(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_typed(p, config, AccelKind::Lis3dh)
}

pub fn load_typed(p: &mut Printer, config: &ConfigWrapper, kind: AccelKind) -> Result<Object> {
    let (o, data_rate, spi_mode) = match kind {
        AccelKind::Lis3dh => (shape::lis2dw_load_config(p, config)?, LIS3DH_DATA_RATE, 3),
        AccelKind::Mpu9250 => (shape::mpu9250_load_config(p, config)?, 4000, 0),
        AccelKind::Icm20948 => (shape::icm20948_load_config(p, config)?, 4500, 0),
        AccelKind::Bmi160 => (shape::bmi160_load_config(p, config)?, 1600, 0),
        _ => (shape::lis2dw_load_config(p, config)?, DATA_RATE, 3),
    };
    let c = o.clone().downcast::<Lis2dwConfig>().map_err(|_| load::not_ported("lis2dw object"))?;
    let mcu = load::mcu_index(p, &c.bus.chip_name)?;
    let bus = if c.bus.addr.is_some() {
        // bus.MCU_I2C_from_config (batch hw)
        let i2c = Rc::new(McuI2c::new(mcu, &c.bus));
        load::register_gen(p, mcu, i2c.clone());
        AccelBus::I2c(i2c)
    } else {
        // bus.MCU_SPI_from_config(config, mode, default_speed=...)
        let spi = Rc::new(McuSpi::new(mcu, &c.bus, spi_mode, false));
        load::register_gen(p, mcu, spi.clone());
        AccelBus::Spi(spi)
    };
    // chip_smooth = self.data_rate * BATCH_UPDATES * 2
    let chip_smooth = data_rate as f64 * BATCH_UPDATES * 2.;
    let ffreader = FixedFreqReader::new(chip_smooth, 6);
    let chip = Rc::new(ChipObj { what: format!("{} config_lis2dw", config.get_name()), kind, i2c: !bus.is_spi(), oid: Cell::new(None), queue: ffreader.queue.clone() });
    load::register_gen(p, mcu, chip.clone());
    let parts = py::split(config.get_name());
    let (base_name, name) = (parts[0].to_string(), parts[parts.len() - 1].to_string());
    let default_chip = parts.len() == 1;
    for cmd in ["ACCELEROMETER_MEASURE", "ACCELEROMETER_QUERY", "ACCELEROMETER_DEBUG_READ", "ACCELEROMETER_DEBUG_WRITE"] {
        p.gcode.set_mux_handler(cmd, &CPyVal::Str(name.clone()), Cmd::Ported(cmd))?;
        if default_chip {
            p.gcode.set_mux_handler(cmd, &CPyVal::None, Cmd::Ported(cmd))?;
        }
    }
    let hdr = ["time", "x_acceleration", "y_acceleration", "z_acceleration"].iter().map(|s| PyVal::str(s)).collect();
    super::modules(p).borrow_mut().x.pkg_e.accels.push(Lis2dw {
        kind,
        data_rate,
        full_name: config.get_name().to_string(),
        base_name,
        name,
        default_chip,
        bus,
        chip,
        axes_map: c.axes_map.clone(),
        ffreader,
        bulk: BatchBulk::new(BATCH_UPDATES, PyVal::dict(vec![("header", PyVal::Tuple(hdr))])),
        last_error_count: 0,
        bg_client: None,
    });
    Ok(o)
}

/// The chip a mux command matched (its CHIP value, or None: the default)
fn mux_chip(h: &Host) -> std::result::Result<usize, kiln_motion::CommandError> {
    let v = h.mux_value.as_deref();
    h.pkg_e
        .accels
        .iter()
        .position(|a| match v {
            Some(v) => a.name == v,
            None => a.default_chip,
        })
        .ok_or_else(|| cerr(format!("kiln-host: no accelerometer for CHIP={v:?}")))
}

// gcmd.get(NAME, minval=0, maxval=MAX, parser=lambda x: int(x, 0))
fn get_reg(gcmd: &GCodeCommand, name: &str, maxval: i128) -> std::result::Result<i128, kiln_motion::CommandError> {
    let c = Check { minval: Some(Num::I(0)), maxval: Some(Num::I(maxval)), ..Check::NONE };
    Ok(gcmd.get_int_with(name, None, |s| py::parse_int_base(s, 0), c)?.unwrap())
}

/// An exception in a timer callback: klippy's run loop ends ("Unhandled
/// exception during run"); kiln-host stops as for anything not ported
pub fn unhandled(e: &kiln_motion::CommandError) -> ! {
    let m = format!(
        "kiln-host: an exception in the accelerometer's batch timer ({}) is not ported",
        e.0.trim_start_matches(crate::gcode::INTERNAL)
    );
    log::error(&m);
    eprintln!("{m}");
    std::process::exit(3);
}

impl Host {
    /// The accelerometer commands (adxl345.AccelCommandHelper's)
    pub fn accel_command(&mut self, name: &str, gcmd: &mut GCodeCommand) -> CResult {
        let i = mux_chip(self)?;
        match name {
            "ACCELEROMETER_MEASURE" => self.cmd_accelerometer_measure(i, gcmd),
            "ACCELEROMETER_QUERY" => self.cmd_accelerometer_query(i),
            "ACCELEROMETER_DEBUG_READ" => {
                let reg = get_reg(gcmd, "REG", 127)?;
                let val = match self.pkg_e.accels[i].kind {
                    AccelKind::Adxl345 => self.adxl345_read_reg(i, reg as u8)?,
                    _ => self.lis2dw_read_reg(i, reg as u8)?,
                };
                self.respond_info(&format!("Accelerometer REG[0x{reg:x}] = 0x{val:x}"), true);
                Ok(())
            }
            "ACCELEROMETER_DEBUG_WRITE" => {
                let reg = get_reg(gcmd, "REG", 127)?;
                let val = get_reg(gcmd, "VAL", 255)?;
                match self.pkg_e.accels[i].kind {
                    AccelKind::Lis2dw | AccelKind::Lis3dh => self.lis2dw_set_reg(i, reg as u8, val as u8, 0),
                    AccelKind::Adxl345 => self.adxl345_set_reg(i, reg as u8, val as u8),
                    _ => self.accel_set_reg(i, reg as u8, val as u8, 0),
                }
            }
            _ => unreachable!(),
        }
    }

    // AccelCommandHelper.cmd_ACCELEROMETER_MEASURE
    fn cmd_accelerometer_measure(&mut self, i: usize, gcmd: &GCodeCommand) -> CResult {
        if self.pkg_e.accels[i].bg_client.is_none() {
            // Start measurements
            let c = self.accel_start_internal_client(i)?;
            self.pkg_e.accels[i].bg_client = Some(c);
            self.respond_info("accelerometer measurements started", true);
            return Ok(());
        }
        // End measurements
        let name = gcmd.get("NAME", Some(&super::resonance_tester::strftime_now()))?.unwrap();
        if !super::resonance_tester::is_valid_name_suffix(&name) {
            return Err(cerr("Invalid NAME parameter"));
        }
        let bg_client = self.pkg_e.accels[i].bg_client.take().unwrap();
        self.accel_finish_measurements(&bg_client);
        // Write data to file
        let a = &self.pkg_e.accels[i];
        let filename = if a.base_name == a.name {
            format!("/tmp/{}-{name}.csv", a.base_name)
        } else {
            format!("/tmp/{}-{}-{name}.csv", a.base_name, a.name)
        };
        let samples = bg_client.borrow_mut().file_samples();
        adxl345::write_to_file(crate::live::replay::tmp_path(&filename), samples);
        self.respond_info(&format!("Writing raw accelerometer data to {filename} file"), true);
        Ok(())
    }

    // AccelCommandHelper.cmd_ACCELEROMETER_QUERY
    fn cmd_accelerometer_query(&mut self, i: usize) -> CResult {
        let aclient = self.accel_start_internal_client(i)?;
        toolhead::dwell(self, 1.);
        self.accel_finish_measurements(&aclient);
        let mut q = aclient.borrow_mut();
        let values = q.get_samples();
        let Some(&[_, accel_x, accel_y, accel_z]) = values.last() else {
            return Err(cerr("No accelerometer measurements found"));
        };
        drop(q);
        self.respond_info(
            &format!("accelerometer values (x, y, z): {}, {}, {}", py::fmt_f(accel_x, 6), py::fmt_f(accel_y, 6), py::fmt_f(accel_z, 6)),
            true,
        );
        Ok(())
    }

    /// AccelQueryHelper.finish_measurements
    pub fn accel_finish_measurements(&mut self, q: &Rc<RefCell<AccelQuery>>) {
        q.borrow_mut().request_end_time = self.mh.th.get_last_move_time();
        toolhead::wait_moves(self);
        q.borrow_mut().is_finished = true;
    }

    /// LIS2DW.start_internal_client: adxl345.AccelQueryHelper(printer)
    /// (toolhead.get_last_move_time) and BatchBulkHelper.add_client
    pub fn accel_start_internal_client(&mut self, i: usize) -> std::result::Result<Rc<RefCell<AccelQuery>>, kiln_motion::CommandError> {
        let aqh = Rc::new(RefCell::new(AccelQuery::new(self.mh.th.get_last_move_time())));
        self.bulk_add_client(Owner::Lis2dw(i), Client::Query(aqh.clone()))?;
        Ok(aqh)
    }

    /// The chip's board
    pub fn lis2dw_mcu(&self, i: usize) -> std::result::Result<Arc<Mcu>, kiln_motion::CommandError> {
        let m = self.pkg_e.accels[i].bus.mcu();
        if live_m::is_live(self) {
            return Ok(live_m::mcu_of(self, m));
        }
        self.batch.as_ref().map(|b| b.mcus[m].clone()).ok_or_else(|| internal("kiln-host: the MCUs are not connected"))
    }

    // LIS2DW._start_measurements (LIS2DW type, SPI)
    pub fn lis2dw_start_measurements(&mut self, i: usize) -> CResult {
        match self.pkg_e.accels[i].kind {
            AccelKind::Adxl345 => return self.adxl345_start_measurements(i),
            AccelKind::Mpu9250 | AccelKind::Icm20948 => return self.mpu_start_measurements(i),
            AccelKind::Bmi160 => return self.bmi160_start_measurements(i),
            _ => {}
        }
        // In case of miswiring, testing LIS2DW device ID prevents treating
        // noise or wrong signal as a correctly initialized device
        let lis3dh = self.pkg_e.accels[i].kind == AccelKind::Lis3dh;
        let lis_type = if lis3dh { "LIS3DH" } else { "LIS2DW" };
        let dev_id = self.lis2dw_read_reg(i, REG_LIS2DW_WHO_AM_I_ADDR)?;
        log::info(&format!("{lis_type}_dev_id: {dev_id:x}"));
        if !lis3dh {
            if dev_id != LIS2DW_DEV_ID {
                return Err(cerr(format!(
                    "Invalid lis2dw id (got {dev_id:x} vs {LIS2DW_DEV_ID:x}).\nThis is generally indicative of connection problems\n(e.g. faulty wiring) or a faulty lis2dw chip."
                )));
            }
            // Disable I2C
            self.lis2dw_set_reg(i, REG_LIS2DW_CTRL_REG2_ADDR, 0x06, 0)?;
            // Setup chip in requested query rate
            // ODR/2, +-16g, low-pass filter, Low-noise abled
            self.lis2dw_set_reg(i, REG_LIS2DW_CTRL_REG6_ADDR, 0x34, 0)?;
            // Continuous mode: If the FIFO is full
            // the new sample overwrites the older sample.
            self.lis2dw_set_reg(i, REG_LIS2DW_FIFO_CTRL, 0xC0, 0)?;
            // High-Performance / Low-Power mode 1600/200 Hz
            // High-Performance Mode (14-bit resolution)
            self.lis2dw_set_reg(i, REG_LIS2DW_CTRL_REG1_ADDR, 0x94, 0)?;
        } else {
            if dev_id != LIS3DH_DEV_ID {
                return Err(cerr(format!(
                    "Invalid lis3dh id (got {dev_id:x} vs {LIS3DH_DEV_ID:x}).\nThis is generally indicative of connection problems\n(e.g. faulty wiring) or a faulty lis3dh chip."
                )));
            }
            // High Resolution / Low Power mode 1344/5376 Hz
            // High Resolution mode (12-bit resolution)
            // Enable X Y Z axes
            self.lis2dw_set_reg(i, REG_LIS2DW_CTRL_REG1_ADDR, 0x97, 0)?;
            // Disable all filtering
            self.lis2dw_set_reg(i, REG_LIS2DW_CTRL_REG2_ADDR, 0, 0)?;
            // Set +-16g, High Resolution mode
            self.lis2dw_set_reg(i, REG_LIS2DW_CTRL_REG4_ADDR, 0x38, 0)?;
            // Enable FIFO
            self.lis2dw_set_reg(i, REG_LIS2DW_CTRL_REG5_ADDR, 0x40, 0)?;
            // Stream mode
            self.lis2dw_set_reg(i, REG_LIS2DW_FIFO_CTRL, 0x80, 0)?;
        }
        // Start bulk reading
        let m = self.lis2dw_mcu(i)?;
        let rest_ticks = m.seconds_to_clock(4. / self.pkg_e.accels[i].data_rate as f64);
        self.lis2dw_query_cmd(i, rest_ticks, false)?;
        self.lis2dw_set_reg(i, REG_LIS2DW_FIFO_CTRL, if lis3dh { 0x80 } else { 0xC0 }, 0)?;
        log::info(&format!("{lis_type} starting '{}' measurements", self.pkg_e.accels[i].name));
        // Initialize clock tracking
        self.ffreader_note_start(i)?;
        self.pkg_e.accels[i].last_error_count = 0;
        Ok(())
    }

    // LIS2DW._finish_measurements
    pub fn lis2dw_finish_measurements(&mut self, i: usize) -> CResult {
        match self.pkg_e.accels[i].kind {
            AccelKind::Adxl345 => return self.adxl345_finish_measurements(i),
            AccelKind::Mpu9250 | AccelKind::Icm20948 => return self.mpu_finish_measurements(i),
            AccelKind::Bmi160 => return self.bmi160_finish_measurements(i),
            _ => {}
        }
        // Halt bulk reading
        self.lis2dw_set_reg(i, REG_LIS2DW_FIFO_CTRL, 0x00, 0)?;
        self.lis2dw_query_cmd(i, 0, true)?;
        // FixedFreqReader.note_end
        self.pkg_e.accels[i].ffreader.clear_queue();
        let lis_type = if self.pkg_e.accels[i].kind == AccelKind::Lis3dh { "LIS3DH" } else { "LIS2DW" };
        log::info(&format!("{lis_type} finished '{}' measurements", self.pkg_e.accels[i].name));
        self.lis2dw_set_reg(i, REG_LIS2DW_FIFO_CTRL, 0x00, 0)
    }

    /// query_lis2dw_cmd.send / send_wait_ack (the bus's command queue)
    pub fn lis2dw_query_cmd(&mut self, i: usize, rest_ticks: i64, wait_ack: bool) -> CResult {
        let m = self.lis2dw_mcu(i)?;
        let oid = self.pkg_e.accels[i].chip.oid.get().expect("lis2dw oid") as i64;
        let cmd = live_m::encode(&m, self.pkg_e.accels[i].kind.query_fmts().0, &[oid, rest_ticks]).map_err(internal)?;
        let cq = self.pkg_e.accels[i].bus.cq();
        if !wait_ack {
            m.serial.raw_send(&cmd, 0, 0, &cq);
            return Ok(());
        }
        m.serial.raw_send_wait_ack_w(self, &cmd, 0, 0, &cq).map(|_| ()).map_err(|e| internal(format!("error: {}", e.0)))
    }

    // FixedFreqReader.note_start
    pub fn ffreader_note_start(&mut self, i: usize) -> CResult {
        let f = &mut self.pkg_e.accels[i].ffreader;
        f.last_sequence = 0;
        f.last_overflows = 0;
        // Clear local queue (clear any stale samples from previous session)
        f.clear_queue();
        // Set initial clock
        f.clear_duration_filter();
        self.ffreader_update_clock(i, true)?;
        self.pkg_e.accels[i].ffreader.clear_duration_filter();
        Ok(())
    }

    // FixedFreqReader._update_clock (query_status_cmd.send: the status)
    pub fn ffreader_update_clock(&mut self, i: usize, is_reset: bool) -> CResult {
        let m = self.lis2dw_mcu(i)?;
        let oid = self.pkg_e.accels[i].chip.oid.get().expect("lis2dw oid") as i64;
        let cmd = live_m::encode(&m, self.pkg_e.accels[i].kind.query_fmts().1, &[oid]).map_err(internal)?;
        let cq = self.pkg_e.accels[i].bus.cq();
        let mi = self.pkg_e.accels[i].bus.mcu();
        let params = live_m::query(self, mi, vec![cmd], "sensor_bulk_status", Some(oid), Some(&cq), 0, 0).map_err(cerr)?;
        let f = |k: &str| params.int(k).unwrap_or(0);
        let st = Status {
            mcu_clock: m.clocksync.clock32_to_clock64(f("clock") as u32) as i64,
            query_ticks: f("query_ticks"),
            next_sequence: f("next_sequence"),
            buffered: f("buffered"),
            possible_overflows: f("possible_overflows"),
        };
        let ticks_5us = m.seconds_to_clock(0.000005);
        self.pkg_e.accels[i].ffreader.update_clock(st, ticks_5us, is_reset);
        Ok(())
    }

    // LIS2DW._process_batch (FixedFreqReader.pull_samples, _convert_samples)
    pub fn lis2dw_process_batch(&mut self, i: usize, _eventtime: f64) -> std::result::Result<Option<Rc<Batch>>, kiln_motion::CommandError> {
        if self.pkg_e.accels[i].kind == AccelKind::Adxl345 {
            return self.adxl345_process_batch(i);
        }
        // Query MCU for sample timing and update clock synchronization
        self.ffreader_update_clock(i, false)?;
        let m = self.lis2dw_mcu(i)?;
        let a = &mut self.pkg_e.accels[i];
        // Pull sensor_bulk_data messages from local queue
        let raw_samples = a.ffreader.pull_queue();
        // ">hhh" (mpu9250, icm20948) or "<hhh"
        let unpack = match a.kind {
            AccelKind::Mpu9250 | AccelKind::Icm20948 => bulk_sensor::unpack_hhh_be,
            _ => bulk_sensor::unpack_hhh,
        };
        let samples = a.ffreader.samples_of(&raw_samples, |c| m.clocksync.clock_to_print_time(c), unpack)?;
        let ((x_pos, x_scale), (y_pos, y_scale), (z_pos, z_scale)) = (a.axes_map[0], a.axes_map[1], a.axes_map[2]);
        let k = match a.kind {
            AccelKind::Lis3dh => lis3dh_scale(),
            AccelKind::Mpu9250 | AccelKind::Icm20948 | AccelKind::Bmi160 => super::hw_accel::scale(a.kind),
            _ => lis2dw_scale(),
        };
        let (x_scale, y_scale, z_scale) = (x_scale * k, y_scale * k, z_scale * k);
        let data: Vec<[f64; 4]> = samples
            .iter()
            .map(|&(ptime, raw_xyz)| {
                let r = |p: usize, s: f64| py::round_ndigits(raw_xyz[p] as f64 * s, 6);
                [py::round_ndigits(ptime, 6), r(x_pos, x_scale), r(y_pos, y_scale), r(z_pos, z_scale)]
            })
            .collect();
        if data.is_empty() {
            return Ok(None);
        }
        Ok(Some(Rc::new(Batch { data, errors: a.last_error_count, overflows: a.ffreader.last_overflows , raw: None })))
    }

    // LIS2DW.read_reg (SPI): MCU_SPI.spi_transfer([reg | REG_MOD_READ,
    // 0x00]), response[1]; I2C (batch hw): i2c_read([reg], 1),
    // response[0] (the other chips' read_reg too)
    pub fn lis2dw_read_reg(&mut self, i: usize, reg: u8) -> std::result::Result<u8, kiln_motion::CommandError> {
        if let AccelBus::I2c(i2c) = &self.pkg_e.accels[i].bus {
            let i2c = i2c.clone();
            return match i2c.i2c_read(self, &[reg], 1, true) {
                Ok(Some(r)) => r.first().copied().ok_or_else(|| internal("IndexError: bytearray index out of range")),
                // batch mode, or the shutdown of a bus error: params is None
                Ok(None) => Err(internal("TypeError: 'NoneType' object is not subscriptable")),
                Err((_, m)) => Err(internal(m)),
            };
        }
        let data = [reg | REG_MOD_READ, 0x00];
        let response = if live_m::is_live(self) {
            let spi = self.pkg_e.accels[i].bus.spi().clone();
            spi.spi_transfer_live(self, &data).map_err(cerr)?
        } else {
            self.pkg_e.accels[i].bus.spi().spi_transfer(&data)
        };
        response.get(1).copied().ok_or_else(|| internal("IndexError: bytearray index out of range"))
    }

    // LIS2DW.set_reg (SPI)
    pub fn lis2dw_set_reg(&mut self, i: usize, reg: u8, val: u8, minclock: u64) -> CResult {
        self.accel_bus_write(i, reg, val, minclock)?;
        let stored_val = self.lis2dw_read_reg(i, reg)?;
        if stored_val != val {
            return Err(cerr(format!(
                "Failed to set LIS2DW register [0x{reg:x}] to 0x{val:x}: got 0x{stored_val:x}. This is generally indicative of connection problems (e.g. faulty wiring) or a faulty lis2dw chip."
            )));
        }
        Ok(())
    }

    /// set_reg's write: spi_send, or i2c_write([reg, val & 0xFF])
    pub fn accel_bus_write(&mut self, i: usize, reg: u8, val: u8, minclock: u64) -> CResult {
        match &self.pkg_e.accels[i].bus {
            AccelBus::Spi(spi) => {
                let spi = spi.clone();
                let mcu = self.lis2dw_mcu(i)?;
                spi.spi_send(&mcu, &[reg, val], minclock, 0);
                Ok(())
            }
            AccelBus::I2c(i2c) => {
                let i2c = i2c.clone();
                i2c.i2c_write(self, &[reg, val], minclock).map_err(|(_, m)| internal(m))
            }
        }
    }

    /// The lis2dw/dump_lis2dw endpoint (BatchBulkHelper._add_api_client of
    /// the chip whose name the "sensor" mux value is)
    pub fn lis2dw_dump_endpoint(&mut self, req: &mut crate::webhooks::request::WebRequest) -> std::result::Result<(), crate::webhooks::WebErr> {
        let sensor = req.get("sensor", None, None)?;
        let i = self
            .pkg_e
            .accels
            .iter()
            .position(|a| matches!(a.kind, AccelKind::Lis2dw | AccelKind::Lis3dh) && matches!(&sensor, PyVal::Str(s) if *s == a.name))
            .ok_or_else(|| crate::webhooks::WebErr::Command("kiln-host: no lis2dw for this sensor".into()))?;
        self.bulk_add_api_client(Owner::Lis2dw(i), req)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // lis2dw.py's constants as CPython computes them
    #[test]
    fn constants() {
        assert_eq!(lis2dw_scale(), 4.785645199999999);
        assert_eq!(DATA_RATE as f64 * BATCH_UPDATES * 2., 320.);
        // CPython: lis2dw.LIS3DH_SCALE
        assert_eq!(lis3dh_scale(), 7.18214529375);
    }
}
