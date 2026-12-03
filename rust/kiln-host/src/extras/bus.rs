//! extras/bus.py: MCU_SPI (hardware and software SPI) and
//! MCU_SPI_from_config's object, in batch mode. The config reads are
//! kiln-config's shape (modules/probe.rs `mcu_spi_from_config`,
//! `BusConfig`); resolve_bus_name's errors and pin reservations are its
//! connect checks (connect_checks.rs), which run before the boards'
//! config is built.
//!
//! Batch mode (mcu.py `CommandQueryWrapper` with `DummyResponse`): a
//! query (spi_transfer) sends nothing and answers with every field 0, the
//! response bytes empty; `spi_send` goes out on the bus's own command
//! queue. Live mode: spi_transfer is the query (stage 7 accelerometer). MCU_I2C is not ported (an I2C chip's board config is an error
//! naming it).

use std::cell::{Cell, OnceCell, RefCell};
use std::sync::Arc;

use kiln_config::modules::probe::BusConfig;
use kiln_config::Result;
use kiln_proto::message::{MessageFormat, Value};
use kiln_serial::mcu::Mcu;
use kiln_serial::serialqueue::CommandQueue;

use crate::load;
use crate::mcu::{BuildCtx, GenCmd, McuObject};

/// The spi_set_sw_bus format (try_lookup_command in build_config)
const SPI_SET_SW_BUS: &str = "spi_set_sw_bus oid=%c miso_pin=%u mosi_pin=%u sclk_pin=%u mode=%u pulse_ticks=%u";
const SPI_SEND: &str = "spi_send oid=%c data=%*s";
const SPI_TRANSFER: &str = "spi_transfer oid=%c data=%*s";
const SPI_TRANSFER_RESPONSE: &str = "spi_transfer_response oid=%c response=%*s";

/// bus.MCU_SPI
pub struct McuSpi {
    /// the MCU (index in klippy's MCU order) and its name
    pub mcu: usize,
    pub mcu_name: String,
    /// the CS pin; None: config_spi_without_cs
    pub pin: Option<String>,
    pub cs_active_high: bool,
    pub mode: i64,
    pub speed: i64,
    /// spi_bus (hardware SPI; None: resolve_bus_name's default)
    pub bus: Option<String>,
    /// miso, mosi, sclk (software SPI)
    pub sw_pins: Option<Vec<String>>,
    /// create_oid() at construction
    pub oid: Cell<Option<u32>>,
    /// alloc_command_queue()
    pub cq: CommandQueue,
    /// spi_send(data) calls before build_config: init commands
    /// ("spi_send oid=%d data=%s", add_config_cmd is_init: stage 17's
    /// spi_temperature chips)
    pub init_sends: RefCell<Vec<Vec<u8>>>,
    /// spi_send_cmd (lookup_command at build_config)
    send_cmd: OnceCell<Arc<MessageFormat>>,
    /// spi_transfer_cmd (lookup_query_command at build_config)
    transfer_cmd: OnceCell<Arc<MessageFormat>>,
}

impl McuSpi {
    // bus.MCU_SPI.__init__ (from MCU_SPI_from_config's values)
    pub fn new(mcu: usize, c: &BusConfig, mode: i64, cs_active_high: bool) -> McuSpi {
        McuSpi {
            mcu,
            mcu_name: c.chip_name.clone(),
            pin: c.pin.clone(),
            cs_active_high,
            mode,
            speed: c.speed,
            bus: c.bus.clone(),
            sw_pins: c.sw_pins.clone(),
            oid: Cell::new(None),
            cq: CommandQueue::alloc(),
            init_sends: RefCell::new(Vec::new()),
            send_cmd: OnceCell::new(),
            transfer_cmd: OnceCell::new(),
        }
    }

    pub fn get_oid(&self) -> u32 {
        self.oid.get().expect("MCU_SPI oid")
    }

    /// MCU_SPI.spi_send(data, minclock, reqclock) after build_config (the
    /// path before it is `init_sends`)
    pub fn spi_send(&self, mcu: &Mcu, data: &[u8], minclock: u64, reqclock: u64) {
        let mf = self.send_cmd.get().expect("spi_send: MCU not connected");
        let bytes = mf
            .encode(&[Value::Int(self.get_oid() as i64), Value::Bytes(data.to_vec())])
            .unwrap_or_else(|e| panic!("{SPI_SEND}: {}", e.0));
        mcu.serial.raw_send(&bytes, minclock, reqclock, &self.cq);
    }

    /// MCU_SPI.spi_transfer(data): batch mode's DummyResponse (nothing
    /// sent; `response` empty)
    pub fn spi_transfer(&self, _data: &[u8]) -> Vec<u8> {
        Vec::new()
    }

    /// MCU_SPI.spi_transfer(data) in live mode (stage 7 accelerometer):
    /// the query on the bus's queue, spi_transfer_response's bytes; Err:
    /// the command error's text
    pub fn spi_transfer_live(&self, h: &mut crate::printer::Host, data: &[u8]) -> std::result::Result<Vec<u8>, String> {
        let mf = self.transfer_cmd.get().ok_or_else(|| "spi_transfer: MCU not connected".to_string())?;
        let oid = self.get_oid() as i64;
        let cmd = mf.encode(&[Value::Int(oid), Value::Bytes(data.to_vec())]).map_err(|e| e.0)?;
        let p = super::live_m::query(h, self.mcu, vec![cmd], "spi_transfer_response", Some(oid), Some(&self.cq), 0, 0)?;
        Ok(match p.get("response") {
            Some(Value::Bytes(b)) => b.clone(),
            _ => Vec::new(),
        })
    }
}

impl McuObject for McuSpi {
    // MCU_SPI.__init__'s add_config_cmd and build_config's
    fn gen_cmd(&self, mcu: &BuildCtx) -> Result<GenCmd> {
        let first = match &self.pin {
            None => "config_spi_without_cs oid={oid}".to_string(),
            Some(pin) => format!("config_spi oid={{oid}} pin={pin} cs_active_high={}", self.cs_active_high as i64),
        };
        let mut g = GenCmd::early(&format!("spi {}", self.pin.as_deref().unwrap_or("(no cs)")), first);
        // spi_send before build_config: "%02x" per byte
        for d in self.init_sends.borrow().iter() {
            let hex: String = d.iter().map(|b| format!("{b:02x}")).collect();
            g.init.push(format!("spi_send oid={{oid}} data={hex}"));
        }
        let late = match &self.sw_pins {
            Some(sw) => {
                if !mcu.has_command(SPI_SET_SW_BUS) {
                    // configfile.deprecate_mcu_code(mcu, 'spi_set_sw_bus')
                    return Err(load::not_ported("spi_set_software_bus (MCU code without spi_set_sw_bus)"));
                }
                // seconds_to_clock(1./self.speed)
                let pulse_ticks = mcu.seconds_to_clock(1. / self.speed as f64)?;
                format!(
                    "spi_set_sw_bus oid={{oid}} miso_pin={} mosi_pin={} sclk_pin={} mode={} pulse_ticks={pulse_ticks}",
                    sw[0], sw[1], sw[2], self.mode
                )
            }
            None => {
                // resolve_bus_name(self.mcu, "spi_bus", self.bus): its
                // errors were the connect checks'
                let bus = kiln_config::connect_checks::bus_name(&self.mcu_name, mcu.mp, "spi_bus", self.bus.as_deref())?;
                format!("spi_set_bus oid={{oid}} spi_bus={bus} mode={} rate={}", self.mode, self.speed)
            }
        };
        g.late = vec![late];
        Ok(g)
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    /// build_config's lookup_command and lookup_query_command
    fn connect(&self, mcu: &Arc<Mcu>) -> std::result::Result<(), String> {
        let mp = mcu.serial.get_msgparser();
        let mf = mp.lookup_command(SPI_SEND).map_err(|e| e.0)?;
        let _ = self.send_cmd.set(mf);
        let mf = mp.lookup_command(SPI_TRANSFER).map_err(|e| e.0)?;
        let _ = self.transfer_cmd.set(mf);
        mp.lookup_command(SPI_TRANSFER_RESPONSE).map_err(|e| e.0)?;
        Ok(())
    }
}

/// bus.MCU_I2C: not ported. Its config object stands in the callback
/// list so the board isn't generated without it; building it is the error.
pub struct McuI2cUnported {
    pub what: String,
}

impl McuObject for McuI2cUnported {
    fn gen_cmd(&self, _mcu: &BuildCtx) -> Result<GenCmd> {
        Err(load::not_ported(format!("bus.MCU_I2C ({})", self.what)))
    }
    fn set_oid(&self, _oid: u32) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg(sw: bool) -> BusConfig {
        BusConfig {
            chip_name: "eboard".into(),
            pin: Some("PA4".into()),
            speed: 500000,
            bus: if sw { None } else { Some("spi1".into()) },
            sw_pins: if sw { Some(vec!["PA6".into(), "PA7".into(), "PA5".into()]) } else { None },
            addr: None,
        }
    }

    // klippy's eboard lines (oracle config.json): config_spi oid=1 at
    // construction, spi_set_sw_bus from build_config (1/500000 s at
    // 144 MHz: 288 ticks)
    #[test]
    fn software_and_hardware_spi() {
        const EBOARD: &[u8] = include_bytes!("../../../../data/mcu-dicts/v0.13.0-803-g4cd711119/eboard.dict");
        let mp = kiln_proto::dict::MessageParser::from_dict(EBOARD).unwrap();
        let ctx = BuildCtx { mp: &mp, freq: 144000000., print_time: 0. };
        let g = McuSpi::new(1, &cfg(true), 3, false).gen_cmd(&ctx).unwrap();
        assert!(g.early && !g.oid_at_build);
        assert_eq!(g.line(&g.config[0], 1), "config_spi oid=1 pin=PA4 cs_active_high=0");
        assert_eq!(g.line(&g.late[0], 1), "spi_set_sw_bus oid=1 miso_pin=PA6 mosi_pin=PA7 sclk_pin=PA5 mode=3 pulse_ticks=288");
        let g = McuSpi::new(1, &cfg(false), 3, false).gen_cmd(&ctx).unwrap();
        assert_eq!(g.line(&g.late[0], 1), "spi_set_bus oid=1 spi_bus=spi1 mode=3 rate=500000");
        // no spi_bus: the enumeration's bus 0 (the last name with value 0)
        let mut c = cfg(false);
        c.bus = None;
        c.pin = None;
        let g = McuSpi::new(1, &c, 3, false).gen_cmd(&ctx).unwrap();
        assert_eq!(g.line(&g.config[0], 2), "config_spi_without_cs oid=2");
        assert_eq!(g.line(&g.late[0], 2), "spi_set_bus oid=2 spi_bus=spi2_PB14_PB15_PB13 mode=3 rate=500000");
    }
}
