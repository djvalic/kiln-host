//! Batch hw: extras/adxl345.py's ADXL345 (SPI). The object is an entry of
//! pkg_e.accels like the lis2dw (lis2dw.rs: AccelCommandHelper's commands,
//! the register reads, FixedFreqReader's clock, BatchBulkHelper and its
//! API clients, resonance_tester's chips); this file has the chip's own
//! code: the config commands, _start_measurements,
//! _finish_measurements, set_reg and _convert_samples ("BBBBB" samples).
//!
//! Batch mode: as for the lis2dw, a register read gets mcu.py's
//! DummyResponse (IndexError), so every measurement start is klippy's
//! internal error.

use std::cell::Cell;
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::hw::Adxl345 as Adxl345Config;
use kiln_config::printer::{Object, Printer};
use kiln_config::{PyVal as CPyVal, Result};
use kiln_motion::py;
use kiln_serial::log;

use super::bulk_sensor::{Batch, BatchBulk, FixedFreqReader};
use super::bus::McuSpi;
use super::lis2dw::{AccelKind, ChipObj, Lis2dw};
use crate::gcode::{cerr, CResult};
use crate::load;
use crate::mcu::GenCmd;
use crate::printer::Host;
use crate::pyval::PyVal;

// adxl345.py's registers
const REG_DEVID: u8 = 0x00;
const REG_BW_RATE: u8 = 0x2C;
const REG_POWER_CTL: u8 = 0x2D;
const REG_DATA_FORMAT: u8 = 0x31;
const REG_FIFO_CTL: u8 = 0x38;
const ADXL345_DEV_ID: u8 = 0xe5;
const SET_FIFO_CTL: u8 = 0x90;

/// adxl345.QUERY_RATES
#[optimize(size)]
fn query_rate(rate: i64) -> u8 {
    match rate {
        25 => 0x8,
        50 => 0x9,
        100 => 0xa,
        200 => 0xb,
        400 => 0xc,
        800 => 0xd,
        1600 => 0xe,
        _ => 0xf,
    }
}

/// adxl345.FREEFALL_ACCEL, SCALE_XY, SCALE_Z
const FREEFALL_ACCEL: f64 = 9.80665 * 1000.;
const SCALE_XY: f64 = 0.003774 * FREEFALL_ACCEL;
const SCALE_Z: f64 = 0.003906 * FREEFALL_ACCEL;

/// adxl345.BATCH_UPDATES
const BATCH_UPDATES: f64 = 0.100;

pub const QUERY_ADXL345: &str = "query_adxl345 oid=%c rest_ticks=%u";
pub const QUERY_STATUS: &str = "query_adxl345_status oid=%c";

/// ADXL345.__init__'s add_config_cmd calls (spi_oid: the MCU_SPI made
/// just before)
#[optimize(size)]
pub fn gen_cmd(what: &str) -> GenCmd {
    let mut g = GenCmd::early(what, "config_adxl345 oid={oid} spi_oid={prev_oid}".into());
    g.restart = vec!["query_adxl345 oid={oid} rest_ticks=0".into()];
    g
}

// adxl345.load_config / load_config_prefix (ADXL345.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let c = kiln_config::modules::hw::adxl345_config(p, config)?;
    let mcu = load::mcu_index(p, &c.bus.chip_name)?;
    // bus.MCU_SPI_from_config(config, 3, default_speed=5000000)
    let spi = Rc::new(McuSpi::new(mcu, &c.bus, 3, false));
    load::register_gen(p, mcu, spi.clone());
    // chip_smooth = self.data_rate * BATCH_UPDATES * 2
    let chip_smooth = c.data_rate as f64 * BATCH_UPDATES * 2.;
    let ffreader = FixedFreqReader::new(chip_smooth, 5);
    let chip = Rc::new(ChipObj {
        what: format!("{} config_adxl345", config.get_name()),
        kind: AccelKind::Adxl345,
        i2c: false,
        oid: Cell::new(None),
        queue: ffreader.queue.clone(),
    });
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
    // read_axes_map(config, SCALE_XY, SCALE_XY, SCALE_Z): the scale of the
    // source axis, negated for "-x"
    let scales = [SCALE_XY, SCALE_XY, SCALE_Z];
    let axes_map = c.axes_map.iter().map(|&(i, sign)| (i, if sign < 0. { -scales[i] } else { scales[i] })).collect();
    let hdr = ["time", "x_acceleration", "y_acceleration", "z_acceleration"].iter().map(|s| PyVal::str(s)).collect();
    super::modules(p).borrow_mut().x.pkg_e.accels.push(Lis2dw {
        kind: AccelKind::Adxl345,
        data_rate: c.data_rate,
        full_name: config.get_name().to_string(),
        base_name,
        name,
        default_chip,
        bus: super::lis2dw::AccelBus::Spi(spi),
        chip,
        axes_map,
        ffreader,
        bulk: BatchBulk::new(BATCH_UPDATES, PyVal::dict(vec![("header", PyVal::Tuple(hdr))])),
        last_error_count: 0,
        bg_client: None,
    });
    let o: Rc<Adxl345Config> = Rc::new(c);
    Ok(o)
}

/// ADXL345._convert_samples of one sample: None for an error sample
/// (yzhigh's bit 7, the MCU's 0xff fill)
#[optimize(size)]
pub fn convert(b: &[u8]) -> Option<[i64; 3]> {
    let (xlow, ylow, zlow, xzhigh, yzhigh) = (b[0] as i64, b[1] as i64, b[2] as i64, b[3] as i64, b[4] as i64);
    if yzhigh & 0x80 != 0 {
        return None;
    }
    let rx = (xlow | ((xzhigh & 0x1f) << 8)) - ((xzhigh & 0x10) << 9);
    let ry = (ylow | ((yzhigh & 0x1f) << 8)) - ((yzhigh & 0x10) << 9);
    let rz = (zlow | ((xzhigh & 0xe0) << 3) | ((yzhigh & 0xe0) << 6)) - ((yzhigh & 0x40) << 7);
    Some([rx, ry, rz])
}

impl Host {
    // ADXL345.read_reg: spi_transfer([reg | REG_MOD_READ, 0x00]),
    // response[1] (the lis2dw's read)
    #[optimize(size)]
    pub fn adxl345_read_reg(&mut self, i: usize, reg: u8) -> std::result::Result<u8, kiln_motion::CommandError> {
        self.lis2dw_read_reg(i, reg)
    }

    // ADXL345.set_reg
    #[optimize(size)]
    pub fn adxl345_set_reg(&mut self, i: usize, reg: u8, val: u8) -> CResult {
        let spi = self.pkg_e.accels[i].bus.spi().clone();
        let mcu = self.lis2dw_mcu(i)?;
        spi.spi_send(&mcu, &[reg, val], 0, 0);
        let stored_val = self.adxl345_read_reg(i, reg)?;
        if stored_val != val {
            return Err(cerr(format!(
                "Failed to set ADXL345 register [0x{reg:x}] to 0x{val:x}: got 0x{stored_val:x}. This is generally indicative of connection problems (e.g. faulty wiring) or a faulty adxl345 chip."
            )));
        }
        Ok(())
    }

    // ADXL345._start_measurements
    #[optimize(size)]
    pub fn adxl345_start_measurements(&mut self, i: usize) -> CResult {
        // In case of miswiring, testing ADXL345 device ID prevents treating
        // noise or wrong signal as a correctly initialized device
        let dev_id = self.adxl345_read_reg(i, REG_DEVID)?;
        if dev_id != ADXL345_DEV_ID {
            return Err(cerr(format!(
                "Invalid adxl345 id (got {dev_id:x} vs {ADXL345_DEV_ID:x}).\nThis is generally indicative of connection problems\n(e.g. faulty wiring) or a faulty adxl345 chip."
            )));
        }
        // Setup chip in requested query rate
        let rate = self.pkg_e.accels[i].data_rate;
        self.adxl345_set_reg(i, REG_POWER_CTL, 0x00)?;
        self.adxl345_set_reg(i, REG_DATA_FORMAT, 0x0B)?;
        self.adxl345_set_reg(i, REG_FIFO_CTL, 0x00)?;
        self.adxl345_set_reg(i, REG_BW_RATE, query_rate(rate))?;
        self.adxl345_set_reg(i, REG_FIFO_CTL, SET_FIFO_CTL)?;
        // Start bulk reading
        let m = self.lis2dw_mcu(i)?;
        let rest_ticks = m.seconds_to_clock(4. / rate as f64);
        self.lis2dw_query_cmd(i, rest_ticks, false)?;
        self.adxl345_set_reg(i, REG_POWER_CTL, 0x08)?;
        log::info(&format!("ADXL345 starting '{}' measurements", self.pkg_e.accels[i].name));
        // Initialize clock tracking
        self.ffreader_note_start(i)?;
        self.pkg_e.accels[i].last_error_count = 0;
        Ok(())
    }

    // ADXL345._finish_measurements
    #[optimize(size)]
    pub fn adxl345_finish_measurements(&mut self, i: usize) -> CResult {
        // Halt bulk reading
        self.adxl345_set_reg(i, REG_POWER_CTL, 0x00)?;
        self.lis2dw_query_cmd(i, 0, true)?;
        // FixedFreqReader.note_end
        self.pkg_e.accels[i].ffreader.clear_queue();
        log::info(&format!("ADXL345 finished '{}' measurements", self.pkg_e.accels[i].name));
        Ok(())
    }

    // ADXL345._process_batch (FixedFreqReader.pull_samples, _convert_samples)
    #[optimize(size)]
    pub fn adxl345_process_batch(&mut self, i: usize) -> std::result::Result<Option<Rc<Batch>>, kiln_motion::CommandError> {
        // pull_samples: Query MCU for sample timing and update clock
        // synchronization
        self.ffreader_update_clock(i, false)?;
        let m = self.lis2dw_mcu(i)?;
        let a = &mut self.pkg_e.accels[i];
        let raw_samples = a.ffreader.pull_queue();
        let samples = a.ffreader.samples_of(&raw_samples, |c| m.clocksync.clock_to_print_time(c), convert)?;
        let ((x_pos, x_scale), (y_pos, y_scale), (z_pos, z_scale)) = (a.axes_map[0], a.axes_map[1], a.axes_map[2]);
        let mut data = Vec::with_capacity(samples.len());
        for (ptime, raw) in samples {
            let Some(raw_xyz) = raw else {
                a.last_error_count += 1;
                continue;
            };
            let r = |p: usize, s: f64| py::round_ndigits(raw_xyz[p] as f64 * s, 6);
            data.push([py::round_ndigits(ptime, 6), r(x_pos, x_scale), r(y_pos, y_scale), r(z_pos, z_scale)]);
        }
        if data.is_empty() {
            return Ok(None);
        }
        Ok(Some(Rc::new(Batch { data, errors: a.last_error_count, overflows: a.ffreader.last_overflows , raw: None })))
    }

    /// The adxl345/dump_adxl345 endpoint (BatchBulkHelper._add_api_client
    /// of the chip whose name the "sensor" mux value is)
    #[optimize(size)]
    pub fn adxl345_dump_endpoint(&mut self, req: &mut crate::webhooks::request::WebRequest) -> std::result::Result<(), crate::webhooks::WebErr> {
        let sensor = req.get("sensor", None, None)?;
        let i = self
            .pkg_e
            .accels
            .iter()
            .position(|a| a.kind == AccelKind::Adxl345 && matches!(&sensor, PyVal::Str(s) if *s == a.name))
            .ok_or_else(|| crate::webhooks::WebErr::Command("kiln-host: no adxl345 for this sensor".into()))?;
        self.bulk_add_api_client(super::bulk_sensor::Owner::Lis2dw(i), req)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // adxl345.py's constants and _convert_samples as CPython computes them
    #[test]
    #[optimize(size)]
    fn constants_and_samples() {
        assert_eq!(SCALE_XY, 37.010297099999995);
        assert_eq!(SCALE_Z, 38.3047749);
        assert_eq!(convert(&[0x34, 0x12, 0xf0, 0xff, 0x7f]), Some([-204, -238, -16]));
        assert_eq!(convert(&[1, 2, 3, 0x0f, 0x00]), Some([3841, 2, 3]));
        assert_eq!(convert(&[0xff; 5]), None);
    }
}
