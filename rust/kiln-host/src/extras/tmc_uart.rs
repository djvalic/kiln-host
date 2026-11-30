//! extras/tmc_uart.py in batch mode: MCU_TMC_uart_bitbang (its
//! config_tmcuart object, oid at construction, one per uart pin, shared by
//! the drivers on it), MCU_analog_mux (the select pins: config_digital_out
//! lines added at construction, no move queue slot) and MCU_TMC_uart (one
//! per driver).
//!
//! Batch mode (klippy's `debugoutput` start argument, always set here):
//! MCU_TMC_uart._do_get_register returns 0 for every register and
//! set_register returns before it sends anything, so no tmcuart_send or
//! update_digital_out (the mux's `activate`) ever reaches a stream, the
//! per-MCU mutex (lookup_tmc_uart_mutex) is never held across a pause and
//! IFCNT is never read. Only their register-name lookups (KeyError) and
//! the config objects remain.

use std::cell::Cell;
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::modules::motion_tmc::TmcUartBitbang;
use kiln_config::Result;
use kiln_motion::CommandError;
use kiln_serial::mcu::Mcu;

use crate::gcode::internal;
use crate::load::Build;
use crate::mcu::{BuildCtx, GenCmd, McuObject};

/// tmc_uart.TMC_BAUD_RATE, TMC_BAUD_RATE_AVR
pub const TMC_BAUD_RATE: i64 = 40000;
pub const TMC_BAUD_RATE_AVR: i64 = 9000;

/// One select pin of tmc_uart.MCU_analog_mux: its config_digital_out,
/// added with add_config_cmd at construction (no config callback, no move
/// queue slot)
pub struct MuxPin {
    what: String,
    pub pin: String,
    /// create_oid() at construction (after the uart's)
    pub oid: Cell<Option<u32>>,
}

impl McuObject for MuxPin {
    // tmc_uart.MCU_analog_mux.__init__: the pin's add_config_cmd
    fn gen_cmd(&self, _mcu: &BuildCtx) -> Result<GenCmd> {
        Ok(GenCmd::early(&self.what, format!("config_digital_out oid={{oid}} pin={} value=0 default_value=0 max_duration=0", self.pin)))
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
}

/// tmc_uart.MCU_TMC_uart_bitbang
pub struct Uart {
    /// index in the host's MCU list; also the mutex's MCU
    /// (lookup_tmc_uart_mutex: one reactor mutex per MCU)
    pub mcu: usize,
    pub rx_pin: String,
    pub pullup: i64,
    pub tx_pin: String,
    /// MCU_analog_mux's select pins
    pub analog_mux: Option<Vec<Rc<MuxPin>>>,
    /// create_oid() at construction
    pub oid: Cell<Option<u32>>,
    /// the config object (rx_pin_params['class']): its identity
    obj: Rc<TmcUartBitbang>,
    /// alloc_command_queue() (live mode: tmcuart_send goes on it)
    pub cq: kiln_serial::serialqueue::CommandQueue,
}

impl McuObject for Uart {
    // tmc_uart.MCU_TMC_uart_bitbang.build_config: the config text
    fn gen_cmd(&self, mcu: &BuildCtx) -> Result<GenCmd> {
        let mut baud = TMC_BAUD_RATE;
        let mcu_type = mcu.mp.get_constant("MCU").unwrap_or_default();
        if mcu_type.starts_with("atmega") || mcu_type.starts_with("at90usb") {
            baud = TMC_BAUD_RATE_AVR;
        }
        let bit_ticks = mcu.seconds_to_clock(1. / baud as f64)?;
        let mut g = GenCmd::none(&format!("tmc uart {}", self.rx_pin));
        g.config = vec![format!(
            "config_tmcuart oid={{oid}} rx_pin={} pull_up={} tx_pin={} bit_time={}",
            self.rx_pin, self.pullup, self.tx_pin, bit_ticks
        )];
        g.oid_at_build = false;
        Ok(g)
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    /// build_config's lookup_query_command and the mux's lookup_command
    fn connect(&self, mcu: &Arc<Mcu>) -> std::result::Result<(), String> {
        let mp = mcu.serial.get_msgparser();
        mp.lookup_command("tmcuart_send oid=%c write=%*s read=%c").map_err(|e| e.0)?;
        if self.analog_mux.is_some() {
            mp.lookup_command("update_digital_out oid=%c value=%c").map_err(|e| e.0)?;
        }
        Ok(())
    }
}

/// The runtime uart of a driver's config object: made (its config
/// callback registered, its oid and the mux pins' created) the first time
/// a driver on its pins loads, as lookup_tmc_uart_bitbang constructs it.
/// Returns its index in Tmcs::uarts.
pub fn lookup_uart(b: &mut Build, obj: &Rc<TmcUartBitbang>) -> Result<usize> {
    if let Some(u) = b.x.pkg_t.tmc.uarts.iter().position(|u| Rc::ptr_eq(&u.obj, obj)) {
        return Ok(u);
    }
    let mcu = b.chip(&obj.mcu)?;
    let analog_mux = obj.analog_mux.as_ref().map(|m| {
        m.pins
            .iter()
            .map(|pin| Rc::new(MuxPin { what: format!("tmc uart {} select pin {pin}", obj.rx_pin), pin: pin.clone(), oid: Cell::new(None) }))
            .collect::<Vec<_>>()
    });
    let uart = Rc::new(Uart {
        mcu,
        rx_pin: obj.rx_pin.clone(),
        pullup: obj.pullup,
        tx_pin: obj.tx_pin.clone(),
        analog_mux,
        oid: Cell::new(None),
        obj: obj.clone(),
        cq: kiln_serial::serialqueue::CommandQueue::alloc(),
    });
    // the oids in create_oid order: the uart's, then the select pins'
    b.register_gen(mcu, uart.clone());
    for m in uart.analog_mux.iter().flatten() {
        b.register_gen(mcu, m.clone());
    }
    let u = b.x.pkg_t.tmc.uarts.len();
    b.x.pkg_t.tmc.uarts.push(uart);
    Ok(u)
}

/// tmc_uart.MCU_TMC_uart
pub struct McuTmcUart {
    pub name: String,
    pub name_to_reg: &'static [(&'static str, u8)],
    /// the MCU_TMC_uart_bitbang (index in Tmcs::uarts)
    pub uart: usize,
    pub instance_id: Option<Vec<bool>>,
    pub addr: i64,
    pub tmc_frequency: f64,
    /// self.ifcnt (live mode: set_register's write check)
    pub ifcnt: Cell<Option<u32>>,
}

impl McuTmcUart {
    // tmc_uart.MCU_TMC_uart.__init__
    pub fn new(name: &str, name_to_reg: &'static [(&'static str, u8)], instance_id: Option<Vec<bool>>, addr: i64, tmc_frequency: f64) -> McuTmcUart {
        McuTmcUart { name: name.to_string(), name_to_reg, uart: usize::MAX, instance_id, addr, tmc_frequency, ifcnt: Cell::new(None) }
    }

    // self.name_to_reg[reg_name]
    pub fn reg(&self, reg_name: &str) -> std::result::Result<u8, CommandError> {
        self.name_to_reg
            .iter()
            .find(|(n, _)| *n == reg_name)
            .map(|(_, r)| *r)
            .ok_or_else(|| internal(format!("KeyError: '{reg_name}'")))
    }

    // tmc_uart.MCU_TMC_uart.get_register (_do_get_register in batch mode:
    // 0, receive time 0.)
    pub fn get_register(&self, reg_name: &str) -> std::result::Result<u32, CommandError> {
        self.reg(reg_name)?;
        Ok(0)
    }

    // tmc_uart.MCU_TMC_uart.set_register (batch mode: returns before the
    // mutex, nothing sent)
    pub fn set_register(&self, reg_name: &str, _val: u32, _print_time: Option<f64>) -> std::result::Result<(), CommandError> {
        self.reg(reg_name)?;
        Ok(())
    }

    pub fn get_tmc_frequency(&self) -> Option<f64> {
        Some(self.tmc_frequency)
    }
}

// ---- M: MCU_TMC_uart_bitbang's datagrams (live mode) ----

/// `_calc_crc8`: CRC8-ATM of a datagram
pub fn calc_crc8(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &b0 in data {
        let mut b = b0;
        for _ in 0..8 {
            if ((crc >> 7) ^ (b & 0x01)) != 0 {
                crc = (crc << 1) ^ 0x07;
            } else {
                crc <<= 1;
            }
            b >>= 1;
        }
    }
    crc
}

/// `_add_serial_bits`: start and stop bits around each byte
pub fn add_serial_bits(data: &[u8]) -> Vec<u8> {
    let mut out: u128 = 0;
    let mut pos = 0u32;
    for &d in data {
        let b = ((d as u128) << 1) | 0x200;
        out |= b << pos;
        pos += 10;
    }
    (0..pos.div_ceil(8)).map(|i| ((out >> (i * 8)) & 0xff) as u8).collect()
}

/// `_encode_read(sync, addr, reg)`
pub fn encode_read(sync: u8, addr: u8, reg: u8) -> Vec<u8> {
    let mut msg = vec![sync, addr, reg];
    msg.push(calc_crc8(&msg));
    add_serial_bits(&msg)
}

/// `_encode_write(sync, addr, reg, val)`
pub fn encode_write(sync: u8, addr: u8, reg: u8, val: u32) -> Vec<u8> {
    let mut msg = vec![sync, addr, reg, (val >> 24) as u8, (val >> 16) as u8, (val >> 8) as u8, val as u8];
    msg.push(calc_crc8(&msg));
    add_serial_bits(&msg)
}

/// `_decode_read(reg, data)`: None when the reply is not a valid one
pub fn decode_read(reg: u8, data: &[u8]) -> Option<u32> {
    if data.len() != 10 {
        return None;
    }
    let mut mval: u128 = 0;
    for (i, &d) in data.iter().enumerate() {
        mval |= (d as u128) << (i * 8);
    }
    let b = |sh: u32| ((mval >> sh) & 0xff) as u32;
    let val = (b(31) << 24) | (b(41) << 16) | (b(51) << 8) | b(61);
    // Verify start/stop bits and crc
    if encode_write(0x05, 0xff, reg, val) != data {
        return None;
    }
    Some(val)
}

#[cfg(test)]
mod tests {
    use super::*;

    // tmc_uart.py's framing round trip (the TMC2209 reply form)
    #[test]
    fn datagrams() {
        assert_eq!(encode_read(0xf5, 0, 0x02).len(), 5);
        let w = encode_write(0x05, 0xff, 0x6c, 0x34030053);
        assert_eq!(w.len(), 10);
        assert_eq!(decode_read(0x6c, &w), Some(0x34030053));
        let mut bad = w.clone();
        bad[9] ^= 0x10;
        assert_eq!(decode_read(0x6c, &bad), None);
        assert_eq!(decode_read(0x6d, &w), None);
    }
}
