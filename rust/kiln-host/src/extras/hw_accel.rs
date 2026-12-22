//! Batch hw: extras/mpu9250.py, icm20948.py and bmi160.py, the other
//! accelerometers. They are lis2dw.rs's object (pkg_e.accels, AccelKind
//! Mpu9250, Icm20948, Bmi160) with their own chip setup here: the
//! commands, AccelCommandHelper, the FixedFreqReader and BatchBulkHelper
//! are the lis2dw's. The MPU-9250 and ICM-20948 are I2C chips; the BMI160
//! is SPI or I2C. The config reads are kiln-config's shapes
//! (modules/probe.rs `mpu9250_load_config`, ...).

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;
use kiln_serial::log;

use super::bulk_sensor::Owner;
use super::lis2dw::{load_typed, AccelKind};
use crate::gcode::{cerr, CResult};
use crate::mcu::GenCmd;
use crate::printer::Host;
use crate::pyval::PyVal;

/// mpu9250.FREEFALL_ACCEL (and the others')
const FREEFALL_ACCEL: f64 = 9.80665 * 1000.;

/// The chip's SCALE (mpu9250: 1/4096 g/LSB, icm20948: 1/2048 g/LSB,
/// bmi160: FREEFALL_ACCEL / 2048.)
#[optimize(size)]
pub fn scale(kind: AccelKind) -> f64 {
    match kind {
        AccelKind::Mpu9250 => 0.000244140625 * FREEFALL_ACCEL,
        AccelKind::Icm20948 => 0.00048828125 * FREEFALL_ACCEL,
        _ => FREEFALL_ACCEL / 2048.,
    }
}

/// The chip's MCU commands: mpu9250 and icm20948 add theirs in
/// _build_config (the oid at construction); bmi160 at construction
#[optimize(size)]
pub fn gen_cmd(what: &str, kind: AccelKind, bus_type: &str) -> GenCmd {
    match kind {
        AccelKind::Bmi160 => {
            let mut g = GenCmd::early(what, format!("config_bmi160 oid={{oid}} bus_oid={{prev_oid}} bus_oid_type={bus_type}"));
            g.restart = vec!["query_bmi160 oid={oid} rest_ticks=0".into()];
            g
        }
        _ => {
            let chip = if kind == AccelKind::Mpu9250 { "mpu9250" } else { "icm20948" };
            GenCmd {
                oid_at_build: false,
                config: vec![format!("config_{chip} oid={{oid}} i2c_oid={{prev_oid}}")],
                restart: vec![format!("query_{chip} oid={{oid}} rest_ticks=0")],
                ..GenCmd::none(what)
            }
        }
    }
}

// mpu9250.load_config / load_config_prefix (MPU9250.__init__)
#[optimize(size)]
pub fn load_mpu9250(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_typed(p, config, AccelKind::Mpu9250)
}

// icm20948.load_config / load_config_prefix (ICM20948.__init__)
#[optimize(size)]
pub fn load_icm20948(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_typed(p, config, AccelKind::Icm20948)
}

// bmi160.load_config / load_config_prefix (BMI160.__init__)
#[optimize(size)]
pub fn load_bmi160(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    load_typed(p, config, AccelKind::Bmi160)
}

/// mpu9250.MPU_DEV_IDS / icm20948.ICM_DEV_IDS
#[optimize(size)]
fn dev_name(kind: AccelKind, dev_id: u8) -> Option<&'static str> {
    if kind == AccelKind::Icm20948 {
        return (dev_id == 0xEA).then_some("icm-20948");
    }
    Some(match dev_id {
        0x74 => "mpu-9515",
        0x73 => "mpu-9255",
        0x71 => "mpu-9250",
        0x70 => "mpu-6500",
        0x68 => "mpu-6050",
        0x75 | 0x69 => "mpu-unknown (DEFECTIVE! USE WITH CAUTION!)",
        _ => return None,
    })
}

impl Host {
    /// set_reg of the mpu9250, icm20948 (an i2c_write) and bmi160 (the
    /// write, a 2 ms pause, the check of registers from 0x40 but REG_CMD)
    #[optimize(size)]
    pub fn accel_set_reg(&mut self, i: usize, reg: u8, val: u8, minclock: u64) -> CResult {
        if self.pkg_e.accels[i].kind != AccelKind::Bmi160 {
            return self.accel_bus_write(i, reg, val, minclock);
        }
        // BMI160.set_reg: spi_transfer (a query) or i2c_write
        if self.pkg_e.accels[i].bus.is_spi() {
            let spi = self.pkg_e.accels[i].bus.spi().clone();
            if super::live_m::is_live(self) {
                // (no caller passes a minclock)
                let _ = minclock;
                spi.spi_transfer_live(self, &[reg, val]).map_err(cerr)?;
            } else {
                spi.spi_transfer(&[reg, val]);
            }
        } else {
            self.accel_bus_write(i, reg, val, minclock)?;
        }
        let t = self.monotonic() + 0.002;
        self.pause(t);
        if reg >= 0x40 && reg != 0x7E {
            let stored_val = self.lis2dw_read_reg(i, reg)?;
            if stored_val != val {
                return Err(cerr(format!(
                    "Failed to set BMI160 register [0x{reg:x}] to 0x{val:x}: got 0x{stored_val:x}. This is generally indicative of connection problems (e.g. faulty wiring) or a faulty bmi160 chip."
                )));
            }
        }
        Ok(())
    }

    // MPU9250._start_measurements / ICM20948._start_measurements
    #[optimize(size)]
    pub fn mpu_start_measurements(&mut self, i: usize) -> CResult {
        let kind = self.pkg_e.accels[i].kind;
        let icm = kind == AccelKind::Icm20948;
        // In case of miswiring, testing the device ID prevents treating
        // noise or wrong signal as a correctly initialized device
        if icm {
            // REG_BANK_SEL, SET_BANK_0
            self.accel_set_reg(i, 0x7F, 0x00, 0)?;
        }
        let reg_devid = if icm { 0x00 } else { 0x75 };
        let dev_id = self.lis2dw_read_reg(i, reg_devid)?;
        match dev_name(kind, dev_id) {
            None => {
                let what = if icm { "icm20948" } else { "mpu" };
                return Err(cerr(format!(
                    "Invalid {what} id (got {dev_id:x}).\nThis is generally indicative of connection problems\n(e.g. faulty wiring) or a faulty chip."
                )));
            }
            Some(n) => log::info(&format!("Found {n} with id {dev_id:x}")),
        }
        // Setup chip in requested query rate
        if icm {
            self.accel_set_reg(i, 0x06, 0x01, 0)?;
            self.accel_set_reg(i, 0x07, 0x07, 0)?;
            // Don't add 20ms pause for accelerometer chip wake up
            self.lis2dw_read_reg(i, reg_devid)?;
            self.accel_set_reg(i, 0x7F, 0x20, 0)?;
            self.accel_set_reg(i, 0x10, 0x00, 0)?;
            self.accel_set_reg(i, 0x11, 0x00, 0)?;
            self.accel_set_reg(i, 0x14, 0x06, 0)?;
            self.accel_set_reg(i, 0x7F, 0x00, 0)?;
            // Reset fifo
            self.accel_set_reg(i, 0x67, 0x00, 0)?;
            self.accel_set_reg(i, 0x68, 0x1F, 0)?;
            self.accel_set_reg(i, 0x68, 0x00, 0)?;
            self.accel_set_reg(i, 0x03, 0x40, 0)?;
            // clear FIFO overflow flag (REG_INT_STATUS_2)
            self.lis2dw_read_reg(i, 0x1B)?;
        } else {
            self.accel_set_reg(i, 0x6B, 0x00, 0)?;
            self.accel_set_reg(i, 0x6C, 0x07, 0)?;
            // Add 20ms pause for accelerometer chip wake up
            self.lis2dw_read_reg(i, reg_devid)?;
            let m = self.lis2dw_mcu(i)?;
            let systime = self.monotonic();
            let next_time = m.estimated_print_time(systime) + 0.020;
            let minclock = m.clocksync.print_time_to_clock(next_time) as u64;
            self.accel_set_reg(i, 0x19, 0x00, minclock)?;
            self.accel_set_reg(i, 0x1A, 0x01, 0)?;
            self.accel_set_reg(i, 0x1C, 0x10, 0)?;
            self.accel_set_reg(i, 0x1D, 0x08, 0)?;
            // Reset fifo
            self.accel_set_reg(i, 0x23, 0x00, 0)?;
            self.accel_set_reg(i, 0x6A, 0x04, 0)?;
            self.accel_set_reg(i, 0x6A, 0x40, 0)?;
            // clear FIFO overflow flag (REG_INT_STATUS)
            self.lis2dw_read_reg(i, 0x3A)?;
        }
        // Start bulk reading
        let m = self.lis2dw_mcu(i)?;
        let rest_ticks = m.seconds_to_clock(4. / self.pkg_e.accels[i].data_rate as f64);
        self.lis2dw_query_cmd(i, rest_ticks, false)?;
        self.accel_set_reg(i, if icm { 0x67 } else { 0x23 }, if icm { 0x10 } else { 0x08 }, 0)?;
        let chip = if icm { "ICM20948" } else { "MPU9250" };
        log::info(&format!("{chip} starting '{}' measurements", self.pkg_e.accels[i].name));
        // Initialize clock tracking
        self.ffreader_note_start(i)?;
        self.pkg_e.accels[i].last_error_count = 0;
        Ok(())
    }

    // MPU9250._finish_measurements / ICM20948._finish_measurements
    #[optimize(size)]
    pub fn mpu_finish_measurements(&mut self, i: usize) -> CResult {
        let icm = self.pkg_e.accels[i].kind == AccelKind::Icm20948;
        // Halt bulk reading
        self.accel_set_reg(i, if icm { 0x67 } else { 0x23 }, 0x00, 0)?;
        self.lis2dw_query_cmd(i, 0, true)?;
        self.pkg_e.accels[i].ffreader.clear_queue();
        let chip = if icm { "ICM20948" } else { "MPU9250" };
        log::info(&format!("{chip} finished '{}' measurements", self.pkg_e.accels[i].name));
        if icm {
            self.accel_set_reg(i, 0x06, 0x41, 0)?;
            self.accel_set_reg(i, 0x07, 0x3F, 0)
        } else {
            self.accel_set_reg(i, 0x6B, 0x40, 0)?;
            self.accel_set_reg(i, 0x6C, 0x3F, 0)
        }
    }

    // BMI160._start_measurements
    #[optimize(size)]
    pub fn bmi160_start_measurements(&mut self, i: usize) -> CResult {
        if self.pkg_e.accels[i].bus.is_spi() {
            // dummy read to switch to SPI mode
            self.lis2dw_read_reg(i, 0x7F)?;
            let t = self.monotonic() + 0.010;
            self.pause(t);
        }
        let dev_id = self.lis2dw_read_reg(i, 0x00)?;
        if dev_id != 0xD1 {
            return Err(cerr(format!(
                "Invalid bmi160 id (got {dev_id:x} vs d1).\nThis is generally indicative of connection problems\n(e.g. faulty wiring) or a faulty bmi160 chip."
            )));
        }
        // CMD_ACC_PM_NORMAL
        self.accel_set_reg(i, 0x7E, 0x11, 0)?;
        let t = self.monotonic() + 0.050;
        self.pause(t);
        self.accel_set_reg(i, 0x40, 0x2C, 0)?;
        self.accel_set_reg(i, 0x41, 0x0C, 0)?;
        self.accel_set_reg(i, 0x45, 0x00, 0)?;
        self.accel_set_reg(i, 0x47, 0x40, 0)?;
        // CMD_FIFO_FLUSH
        self.accel_set_reg(i, 0x7E, 0xB0, 0)?;
        let t = self.monotonic() + 0.010;
        self.pause(t);
        let m = self.lis2dw_mcu(i)?;
        let rest_ticks = m.seconds_to_clock(4. / self.pkg_e.accels[i].data_rate as f64);
        self.lis2dw_query_cmd(i, rest_ticks, false)?;
        log::info(&format!("BMI160 starting '{}' measurements", self.pkg_e.accels[i].name));
        self.ffreader_note_start(i)?;
        self.pkg_e.accels[i].last_error_count = 0;
        Ok(())
    }

    // BMI160._finish_measurements
    #[optimize(size)]
    pub fn bmi160_finish_measurements(&mut self, i: usize) -> CResult {
        // CMD_ACC_PM_SUSPEND
        self.accel_set_reg(i, 0x7E, 0x10, 0)?;
        self.lis2dw_query_cmd(i, 0, true)?;
        self.pkg_e.accels[i].ffreader.clear_queue();
        log::info(&format!("BMI160 finished '{}' measurements", self.pkg_e.accels[i].name));
        Ok(())
    }

    /// The chip's dump endpoint (BatchBulkHelper._add_api_client)
    #[optimize(size)]
    pub fn accel_dump_endpoint(&mut self, req: &mut crate::webhooks::request::WebRequest, kind: AccelKind) -> std::result::Result<(), crate::webhooks::WebErr> {
        let sensor = req.get("sensor", None, None)?;
        let i = self
            .pkg_e
            .accels
            .iter()
            .position(|a| a.kind == kind && matches!(&sensor, PyVal::Str(s) if *s == a.name))
            .ok_or_else(|| crate::webhooks::WebErr::Command("kiln-host: no accelerometer for this sensor".into()))?;
        self.bulk_add_api_client(Owner::Lis2dw(i), req)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // CPython: mpu9250.SCALE, icm20948.SCALE, bmi160.SCALE
    #[test]
    #[optimize(size)]
    fn scales() {
        assert_eq!(scale(AccelKind::Mpu9250), 2.39420166015625);
        assert_eq!(scale(AccelKind::Icm20948), 4.7884033203125);
        assert_eq!(scale(AccelKind::Bmi160), 4.7884033203125);
    }
}
