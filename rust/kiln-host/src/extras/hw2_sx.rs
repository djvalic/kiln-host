//! Batch hw2: sx1509.py, the I2C GPIO expander. Its pins are
//! output_pin's (SX1509_digital_out and SX1509_pwm): register writes on
//! bus.MCU_I2C with async_write_only (i2c_transfer with read_len 0 sent
//! without waiting, the i2c_response only logged on an error).
//!
//! The config reads and the register cache are kiln-config's
//! (modules/hw2.rs `Sx1509`, `SxPin`).

use std::cell::{Cell, OnceCell};
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::hw2::{self as shw2, Sx1509, SxPin};
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;
use kiln_motion::CommandError;
use kiln_proto::message::{MessageFormat, Value};
use kiln_serial::log;
use kiln_serial::mcu::Mcu;

use super::bus::McuI2c;
use crate::load;
use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::mcu_pins::McuIo;
use crate::printer::Host;

const I2C_TRANSFER: &str = "i2c_transfer oid=%c write=%*s read_len=%u";
const I2C_RESPONSE: &str = "i2c_response oid=%c i2c_bus_status=%c response=%*s";

/// sx1509.SX1509 at runtime: its MCU_I2C and _last_clock
pub struct SxRt {
    pub chip: Rc<Sx1509>,
    pub mcu: usize,
    pub i2c: Rc<McuI2c>,
    pub last_clock: Cell<i64>,
    /// i2c_write_only_cmd's format and the board (at connect)
    cmd: OnceCell<Arc<MessageFormat>>,
    board: OnceCell<Arc<Mcu>>,
}

impl SxRt {
    /// MCU_I2C.i2c_write / i2c_write_noack with async_write_only:
    /// i2c_write_only_cmd.send([oid, data, 0], minclock, reqclock)
    #[optimize(size)]
    fn write(&self, data: &[u8], minclock: i64, reqclock: i64) {
        let (Some(mf), Some(board)) = (self.cmd.get(), self.board.get()) else {
            panic!("sx1509: i2c_transfer before the MCU connected");
        };
        let oid = self.i2c.get_oid() as i64;
        let cmd = mf
            .encode(&[Value::Int(oid), Value::Bytes(data.to_vec()), Value::Int(0)])
            .unwrap_or_else(|e| panic!("i2c_transfer: {}", e.0));
        board.serial.raw_send(&cmd, minclock as u64, reqclock as u64, &self.i2c.cq);
    }

    // SX1509.send_register(reg, print_time)
    #[optimize(size)]
    fn send_register(&self, io: &dyn McuIo, reg: u8, print_time: f64) -> std::result::Result<(), CommandError> {
        let data = self.chip.register_bytes(reg);
        crate::mcu_pins::py_int(print_time).map_err(|e| crate::gcode::internal(e.msg))?;
        let clock = io.print_time_to_clock(print_time);
        self.write(&data, self.last_clock.get(), clock);
        self.last_clock.set(clock);
        Ok(())
    }
}

/// The chip's MCU object: the i2c_transfer lookup and, live, the
/// i2c_response handler (MCU_I2C._async_write_status)
struct SxResp(Rc<SxRt>);

impl McuObject for SxResp {
    #[optimize(size)]
    fn gen_cmd(&self, _mcu: &BuildCtx) -> Result<GenCmd> {
        Ok(GenCmd::none("sx1509"))
    }
    #[optimize(size)]
    fn set_oid(&self, _oid: u32) {}
    #[optimize(size)]
    fn connect(&self, mcu: &Arc<Mcu>) -> std::result::Result<(), String> {
        let mp = mcu.serial.get_msgparser();
        let mf = mp.lookup_command(I2C_TRANSFER).map_err(|e| e.0)?;
        let _ = self.0.cmd.set(mf);
        mp.lookup_command(I2C_RESPONSE).map_err(|e| e.0)?;
        let _ = self.0.board.set(mcu.clone());
        Ok(())
    }
    #[optimize(size)]
    fn live_responses(self: Rc<Self>, _mcu: &Arc<Mcu>) -> Vec<crate::live::mcu::LiveResponse> {
        let rt = self.0.clone();
        let oid = rt.i2c.get_oid() as i64;
        let handler: crate::live::mcu::RespFn = Rc::new(move |_h: &mut Host, p: &kiln_serial::serialhdl::Params| {
            // MCU_I2C._async_write_status
            let status = match p.get("i2c_bus_status") {
                Some(Value::Enum(s)) => s.clone(),
                Some(Value::Int(i)) => i.to_string(),
                _ => String::new(),
            };
            if status == "SUCCESS" {
                return;
            }
            log::error(&format!("MCU '{}' I2C request to addr {} reports error {status}", rt.i2c.mcu_name, rt.i2c.addr));
        });
        vec![crate::live::mcu::LiveResponse { name: "i2c_response".into(), oid: Some(oid), pre: None, handler }]
    }
}

// sx1509.load_config_prefix (SX1509.__init__)
#[optimize(size)]
pub fn sx1509_load(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let c = shw2::sx1509_config(p, config)?;
    let mcu = load::mcu_index(p, &c.bus.chip_name)?;
    let i2c = Rc::new(McuI2c::new(mcu, &c.bus));
    load::register_gen(p, mcu, i2c.clone());
    let rt = Rc::new(SxRt { chip: c.clone(), mcu, i2c, last_clock: Cell::new(0), cmd: OnceCell::new(), board: OnceCell::new() });
    load::register_gen(p, mcu, Rc::new(SxResp(rt.clone())));
    *c.runtime.borrow_mut() = Some(rt.clone());
    // SX1509.handle_connect
    load::on_with(p, "klippy:connect", move |h, _| {
        h.sx_handle_connect(&rt).map_err(|e| kiln_config::Error::internal("error", e.0))
    });
    Ok(c)
}

impl Host {
    // SX1509.handle_connect
    #[optimize(size)]
    fn sx_handle_connect(&mut self, rt: &SxRt) -> std::result::Result<(), CommandError> {
        // Reset the chip, Default RegClock/RegMisc 0x0
        rt.write(&[shw2::SX_REG_RESET, 0x12], 0, 0);
        rt.write(&[shw2::SX_REG_RESET, 0x34], 0, 0);
        // Enable Oscillator
        rt.write(&[shw2::SX_REG_CLOCK, 1 << 6], 0, 0);
        // Setup Clock Divider
        rt.write(&[shw2::SX_REG_MISC, 1 << 4], 0, 0);
        // Transfer all regs with their initial cached state
        let regs: Vec<u8> = rt.chip.regs.borrow().iter().map(|e| e.0).collect();
        let board = rt.board.get().cloned().expect("sx1509 board");
        for reg in regs {
            let curtime = self.monotonic();
            let printtime = self.pkg_h.estimated_print_time_of(rt.mcu, curtime);
            rt.send_register(&*board, reg, printtime)?;
        }
        Ok(())
    }
}

/// output_pin's SX1509_digital_out / SX1509_pwm
pub struct SxOut {
    pub rt: Rc<SxRt>,
    pub pin: Rc<SxPin>,
}

impl SxOut {
    /// The pin object of output_pin's setup_pin, when it is an SX1509's
    #[optimize(size)]
    pub fn of(o: &Object) -> Option<Rc<SxOut>> {
        let pin = o.clone().downcast::<SxPin>().ok()?;
        let rt = pin.chip.runtime.borrow().clone()?.downcast::<SxRt>().ok()?;
        Some(Rc::new(SxOut { rt, pin }))
    }

    #[optimize(size)]
    pub fn mcu(&self) -> usize {
        self.rt.mcu
    }

    // SX1509_digital_out.set_digital / SX1509_pwm.set_pwm
    #[optimize(size)]
    pub fn set(&self, io: &dyn McuIo, print_time: f64, value: f64) -> std::result::Result<(), CommandError> {
        let (pin, chip) = (&self.pin, &self.rt.chip);
        if !pin.is_pwm {
            // int(value) ^ self._invert
            if ((value as i64) != 0) ^ pin.invert {
                chip.set_bits(0x10, pin.bitmask);
            } else {
                chip.clear_bits(0x10, pin.bitmask);
            }
            return self.rt.send_register(io, 0x10, print_time);
        }
        // ~int(255 * value) if not self._invert else int(255 * value) & 0xFF
        let v = (255. * value) as i64;
        chip.set_register(pin.i_on_reg, if !pin.invert { !v } else { v & 0xFF });
        self.rt.send_register(io, pin.i_on_reg, print_time)
    }
}
