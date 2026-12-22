//! extras/neopixel.py and extras/dotstar.py (batch hw): LED chains on an
//! MCU pin (neopixel_update / neopixel_send) or a software SPI bus
//! (dotstar: spi_send frames). Their LEDHelper (SET_LED, SET_LED_TEMPLATE,
//! the status) is led.rs's: each chain is a `PwmLed` without pins whose
//! `chain` points here, and led.rs's update_leds hands the chain's
//! transmits to `update_chain`. The config is kiln-config's shape
//! (modules/hw.rs).
//!
//! Batch mode (start args with debugoutput): neopixel_send is never sent,
//! as klippy's send_data returns before it.

use std::cell::{Cell, OnceCell, RefCell};
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::hw;
use kiln_config::printer::{Object, Printer};
use kiln_proto::message::{MessageFormat, Value};
use kiln_serial::mcu::Mcu;
use kiln_serial::serialqueue::CommandQueue;

use super::bus::{McuI2c, McuSpi};
use super::led::{LedHelper, PwmLed};
use super::pkg_o::{self, Obj};
use crate::gcode::CResult;
use crate::load;
use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::printer::Host;

/// neopixel.BACKGROUND_PRIORITY_CLOCK (and dotstar's)
const BACKGROUND_PRIORITY_CLOCK: u64 = 0x7fffffff00000000;
/// neopixel.BIT_MAX_TIME, RESET_MIN_TIME
const BIT_MAX_TIME: f64 = 0.000004;
const RESET_MIN_TIME: f64 = 0.000050;

const NEOPIXEL_UPDATE: &str = "neopixel_update oid=%c pos=%hu data=%*s";
const NEOPIXEL_SEND: &str = "neopixel_send oid=%c";
const NEOPIXEL_RESULT: &str = "neopixel_result oid=%c success=%c";

/// The neopixel's MCU object (create_oid at construction, its config
/// callback build_config)
pub struct NeoPixelObj {
    pub pin: String,
    pub data_size: usize,
    pub oid: Cell<Option<u32>>,
    /// build_config's alloc_command_queue()
    pub cq: CommandQueue,
    update_cmd: OnceCell<Arc<MessageFormat>>,
    send_cmd: OnceCell<Arc<MessageFormat>>,
}

impl McuObject for NeoPixelObj {
    // PrinterNeoPixel.build_config
    #[optimize(size)]
    fn gen_cmd(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        let bmt = mcu.seconds_to_clock(BIT_MAX_TIME)?;
        let rmt = mcu.seconds_to_clock(RESET_MIN_TIME)?;
        let cfg = format!("config_neopixel oid={{oid}} pin={} data_size={} bit_max_ticks={bmt} reset_min_ticks={rmt}", self.pin, self.data_size);
        Ok(GenCmd { config: vec![cfg], oid_at_build: false, ..GenCmd::none("neopixel") })
    }
    #[optimize(size)]
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    #[optimize(size)]
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        let mp = mcu.serial.get_msgparser();
        let _ = self.update_cmd.set(mp.lookup_command(NEOPIXEL_UPDATE).map_err(|e| e.0)?);
        let _ = self.send_cmd.set(mp.lookup_command(NEOPIXEL_SEND).map_err(|e| e.0)?);
        mp.lookup_command(NEOPIXEL_RESULT).map_err(|e| e.0)?;
        Ok(())
    }
}

/// A chain's transport
pub enum ChainKind {
    NeoPixel {
        obj: Rc<NeoPixelObj>,
        /// color_map: (led index, "RGBW" index) per color_data byte
        color_map: Vec<(usize, usize)>,
        color_data: RefCell<Vec<u8>>,
        old_color_data: RefCell<Vec<u8>>,
    },
    Dotstar {
        spi: Rc<McuSpi>,
        prev_data: RefCell<Option<Vec<[f64; 4]>>>,
    },
    /// pca9533.PCA9533
    Pca9533 { i2c: Rc<McuI2c> },
    /// pca9632.PCA9632: its color_map and prev_regs
    Pca9632 { i2c: Rc<McuI2c>, color_map: Vec<usize>, prev_regs: RefCell<Vec<(u8, u8)>> },
}

/// A neopixel or dotstar chain
pub struct Chain {
    pub mcu: usize,
    pub kind: ChainKind,
}

/// The chain's PwmLed in pkg_o (no pins) and its status object
#[optimize(size)]
fn add_led(p: &mut Printer, config: &ConfigWrapper, c: &kiln_config::modules::heaters_fan::LedColor, led_count: usize, mcu: usize, chain: Chain) -> kiln_config::Result<usize> {
    let ci = {
        let b = super::modules(p);
        let mut b = b.borrow_mut();
        b.x.pkg_hw.chains.push(chain);
        b.x.pkg_hw.chains.len() - 1
    };
    let rt = pkg_o::rt(p);
    let mut r = rt.borrow_mut();
    // Support setting an led template
    super::output_pin::lookup_template_eval(p, &mut r)?;
    let helper = LedHelper::new(c, led_count);
    let color = helper.led_state[0];
    let i = r.leds.len();
    r.leds.push(PwmLed { pins: Vec::new(), mcu, last_print_time: 0., prev_color: color, helper, chain: Some(ci) });
    r.objs.push((config.get_name().to_string(), Obj::Led(i)));
    drop(r);
    // Register commands
    let name = kiln_config::PyVal::Str(c.name.clone());
    p.gcode.set_mux_handler("SET_LED", &name, Cmd::Ported("SET_LED"))?;
    p.gcode.set_mux_handler("SET_LED_TEMPLATE", &name, Cmd::Ported("SET_LED_TEMPLATE"))?;
    Ok(i)
}

// neopixel.load_config_prefix (PrinterNeoPixel.__init__)
#[optimize(size)]
pub fn neopixel_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let mut marks = load::gen_marks(p);
    let c = hw::neopixel_config(p, config)?;
    let mcu = load::mcu_index(p, &c.mcu)?;
    let obj = Rc::new(NeoPixelObj {
        pin: c.pin.clone(),
        data_size: c.color_map.len(),
        oid: Cell::new(None),
        cq: CommandQueue::alloc(),
        update_cmd: OnceCell::new(),
        send_cmd: OnceCell::new(),
    });
    load::register_gen_at(p, mcu, &mut marks, obj.clone());
    // Initialize color data
    let mut color_data = vec![0u8; c.color_map.len()];
    let initial = [c.color.red, c.color.green, c.color.blue, c.color.white];
    for (cdidx, &(_, cidx)) in c.color_map.iter().enumerate() {
        color_data[cdidx] = color_byte(initial[cidx]);
    }
    let old: Vec<u8> = color_data.iter().map(|d| d ^ 1).collect();
    let kind = ChainKind::NeoPixel { obj, color_map: c.color_map.clone(), color_data: RefCell::new(color_data), old_color_data: RefCell::new(old) };
    let led = add_led(p, config, &c.color, c.chain_count, mcu, Chain { mcu, kind })?;
    // Register callbacks
    load::on_with(p, "klippy:connect", move |h, _| {
        // pkg_o's boards and reactor (LEDHelper's transmit callbacks)
        pkg_o::connect(h);
        let ci = h.pkg_o.rt.borrow().leds[led].chain.expect("chain");
        h.neopixel_send_data(ci, None).map_err(load::cmd_err)
    });
    Ok(Rc::new(c))
}

// dotstar.load_config_prefix (PrinterDotstar.__init__)
#[optimize(size)]
pub fn dotstar_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let mut marks = load::gen_marks(p);
    let c = hw::dotstar_config(p, config)?;
    let mcu = load::mcu_index(p, &c.bus.chip_name)?;
    let spi = Rc::new(McuSpi::new(mcu, &c.bus, 0, false));
    load::register_gen_at(p, mcu, &mut marks, spi.clone());
    let kind = ChainKind::Dotstar { spi, prev_data: RefCell::new(None) };
    let led = add_led(p, config, &c.color, c.chain_count, mcu, Chain { mcu, kind })?;
    // PrinterDotstar.handle_connect
    load::on_with(p, "klippy:connect", move |h, _| {
        pkg_o::connect(h);
        let (ci, state) = {
            let r = h.pkg_o.rt.borrow();
            (r.leds[led].chain.expect("chain"), r.leds[led].helper.led_state.clone())
        };
        h.update_chain(ci, &state, None).map_err(load::cmd_err)
    });
    Ok(Rc::new(c))
}

// pca9533.load_config_prefix / pca9632.load_config_prefix
#[optimize(size)]
pub fn pca9533_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    pca_load(p, config, false)
}

#[optimize(size)]
pub fn pca9632_load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    pca_load(p, config, true)
}

#[optimize(size)]
fn pca_load(p: &mut Printer, config: &ConfigWrapper, is_9632: bool) -> kiln_config::Result<Object> {
    let mut marks = load::gen_marks(p);
    let c = hw::pca_led_config(p, config, is_9632)?;
    let mcu = load::mcu_index(p, &c.bus.chip_name)?;
    let i2c = Rc::new(McuI2c::new(mcu, &c.bus));
    load::register_gen_at(p, mcu, &mut marks, i2c.clone());
    let kind = if is_9632 {
        ChainKind::Pca9632 { i2c, color_map: c.color_map.clone(), prev_regs: RefCell::new(Vec::new()) }
    } else {
        ChainKind::Pca9533 { i2c }
    };
    let led = add_led(p, config, &c.color, 1, mcu, Chain { mcu, kind })?;
    // handle_connect
    load::on_with(p, "klippy:connect", move |h, _| {
        pkg_o::connect(h);
        let (ci, state) = {
            let r = h.pkg_o.rt.borrow();
            (r.leds[led].chain.expect("chain"), r.leds[led].helper.led_state.clone())
        };
        h.pca_connect(ci).map_err(load::cmd_err)?;
        h.update_chain(ci, &state, None).map_err(load::cmd_err)
    });
    Ok(Rc::new(c))
}

/// int(v * 255. + .5) of a colour in [0, 1]
#[optimize(size)]
fn color_byte(v: f64) -> u8 {
    (v * 255. + 0.5) as i64 as u8
}

impl Host {
    /// MCU_I2C.i2c_write(data, minclock, reqclock)
    #[optimize(size)]
    fn pca_write(&mut self, i2c: &Rc<McuI2c>, data: &[u8], minclock: u64, reqclock: u64) -> CResult {
        i2c.i2c_write_req(self, data, minclock, reqclock).map_err(|(_, m)| crate::gcode::internal(m))
    }

    // pca9632.PCA9632.reg_write
    #[optimize(size)]
    fn pca9632_reg_write(&mut self, ci: usize, reg: u8, val: u8, minclock: u64) -> CResult {
        let ChainKind::Pca9632 { i2c, prev_regs, .. } = &self.pkg_hw.chains[ci].kind else { unreachable!() };
        {
            let mut pr = prev_regs.borrow_mut();
            match pr.iter_mut().find(|(r, _)| *r == reg) {
                Some(e) if e.1 == val => return Ok(()),
                Some(e) => e.1 = val,
                None => pr.push((reg, val)),
            }
        }
        let i2c = i2c.clone();
        self.pca_write(&i2c, &[reg, val], minclock, BACKGROUND_PRIORITY_CLOCK)
    }

    // PCA9533.handle_connect / PCA9632.handle_connect up to update_leds
    #[optimize(size)]
    fn pca_connect(&mut self, ci: usize) -> CResult {
        match &self.pkg_hw.chains[ci].kind {
            ChainKind::Pca9533 { i2c } => {
                let i2c = i2c.clone();
                // PCA9533_PWM0, PCA9533_PWM1
                self.pca_write(&i2c, &[0b010, 85], 0, 0)?;
                self.pca_write(&i2c, &[0b100, 170], 0, 0)
            }
            ChainKind::Pca9632 { .. } => {
                // Configure MODE1
                self.pca9632_reg_write(ci, 0x00, 0x00, 0)?;
                // Configure MODE2 (DIMMING, INVERT, CHANGE ON STOP,TOTEM)
                self.pca9632_reg_write(ci, 0x01, 0x15, 0)
            }
            _ => Ok(()),
        }
    }

    /// The chain's update_leds(led_state, print_time)
    #[optimize(size)]
    pub fn update_chain(&mut self, ci: usize, led_state: &[[f64; 4]], print_time: Option<f64>) -> CResult {
        let minclock_of = |h: &Host| match print_time {
            Some(pt) => super::live_m::mcu_of(h, h.pkg_hw.chains[ci].mcu).clocksync.print_time_to_clock(pt) as u64,
            None => 0,
        };
        match &self.pkg_hw.chains[ci].kind {
            ChainKind::Pca9533 { i2c } => {
                // PCA9533.update_leds
                let rmap = [0u8, 2, 3, 1, 1];
                let c: Vec<u8> = led_state[0].iter().map(|&v| rmap[(v * 4.) as i64 as usize]).collect();
                let (red, green, blue, white) = (c[0], c[1], c[2], c[3]);
                let ls0 = (white << 6) | (blue << 4) | (green << 2) | red;
                let i2c = i2c.clone();
                let minclock = minclock_of(self);
                return self.pca_write(&i2c, &[0b101, ls0], minclock, BACKGROUND_PRIORITY_CLOCK);
            }
            ChainKind::Pca9632 { color_map, .. } => {
                // PCA9632.update_leds
                let minclock = minclock_of(self);
                let color: Vec<u8> = led_state[0].iter().map(|&v| color_byte(v)).collect();
                let l: Vec<u8> = color_map.iter().map(|&idx| color[idx]).collect();
                for (k, reg) in [0x02u8, 0x03, 0x04, 0x05].into_iter().enumerate() {
                    self.pca9632_reg_write(ci, reg, l[k], minclock)?;
                }
                // LED_PWM << PCA9632_LEDn for each lit channel
                let mut ledout = 0u8;
                for (k, shift) in [0u8, 2, 4, 6].into_iter().enumerate() {
                    if l[k] != 0 {
                        ledout |= 0x02 << shift;
                    }
                }
                return self.pca9632_reg_write(ci, 0x08, ledout, minclock);
            }
            _ => {}
        }
        match &self.pkg_hw.chains[ci].kind {
            ChainKind::NeoPixel { color_map, color_data, .. } => {
                // PrinterNeoPixel.update_leds: update_color_data, send_data
                let mut cd = color_data.borrow_mut();
                for (cdidx, &(lidx, cidx)) in color_map.iter().enumerate() {
                    cd[cdidx] = color_byte(led_state[lidx][cidx]);
                }
                drop(cd);
                self.neopixel_send_data(ci, print_time)
            }
            ChainKind::Pca9533 { .. } | ChainKind::Pca9632 { .. } => unreachable!(),
            ChainKind::Dotstar { spi, prev_data } => {
                // PrinterDotstar.update_leds
                if prev_data.borrow().as_deref() == Some(led_state) {
                    return Ok(());
                }
                *prev_data.borrow_mut() = Some(led_state.to_vec());
                // Build data to send
                let mut data = vec![0u8; (led_state.len() + 2) * 4];
                for (i, c) in led_state.iter().enumerate() {
                    let idx = (i + 1) * 4;
                    data[idx] = 0xff;
                    data[idx + 1] = color_byte(c[2]);
                    data[idx + 2] = color_byte(c[1]);
                    data[idx + 3] = color_byte(c[0]);
                }
                let n = data.len();
                data[n - 4..].fill(0xff);
                // Transmit update
                let spi = spi.clone();
                let m = super::live_m::mcu_of(self, self.pkg_hw.chains[ci].mcu);
                let minclock = match print_time {
                    Some(pt) => m.clocksync.print_time_to_clock(pt) as u64,
                    None => 0,
                };
                for d in data.chunks(20) {
                    spi.spi_send(&m, d, minclock, BACKGROUND_PRIORITY_CLOCK);
                }
                Ok(())
            }
        }
    }

    // PrinterNeoPixel.send_data(print_time)
    #[optimize(size)]
    fn neopixel_send_data(&mut self, ci: usize, print_time: Option<f64>) -> CResult {
        let mcu = self.pkg_hw.chains[ci].mcu;
        let ChainKind::NeoPixel { obj, color_data, old_color_data, .. } = &self.pkg_hw.chains[ci].kind else { return Ok(()) };
        let obj = obj.clone();
        let new_data = color_data.borrow().clone();
        {
            let old_data = old_color_data.borrow();
            if new_data == *old_data {
                return Ok(());
            }
            // Find the position of all changed bytes in this framebuffer
            let mut diffs: Vec<[usize; 2]> = new_data.iter().zip(old_data.iter()).enumerate().filter(|(_, (n, o))| n != o).map(|(i, _)| [i, 1]).collect();
            // Batch together changes that are close to each other
            let mut i = diffs.len() as isize - 2;
            while i >= 0 {
                let iu = i as usize;
                let [pos, _] = diffs[iu];
                let [nextpos, nextcount] = diffs[iu + 1];
                if pos + 5 >= nextpos && nextcount < 16 {
                    diffs[iu][1] = nextcount + (nextpos - pos);
                    diffs.remove(iu + 1);
                }
                i -= 1;
            }
            // Transmit changes
            let m = super::live_m::mcu_of(self, mcu);
            let oid = obj.oid.get().expect("neopixel oid") as i64;
            let ucmd = obj.update_cmd.get().expect("neopixel_update: MCU not connected");
            for [pos, count] in diffs {
                let b = ucmd
                    .encode(&[Value::Int(oid), Value::Int(pos as i64), Value::Bytes(new_data[pos..pos + count].to_vec())])
                    .map_err(|e| crate::gcode::internal(e.0))?;
                m.serial.raw_send(&b, 0, BACKGROUND_PRIORITY_CLOCK, &obj.cq);
            }
        }
        if let ChainKind::NeoPixel { old_color_data, .. } = &self.pkg_hw.chains[ci].kind {
            *old_color_data.borrow_mut() = new_data;
        }
        // Instruct mcu to update the LEDs
        let m = super::live_m::mcu_of(self, mcu);
        let minclock = match print_time {
            Some(pt) => m.clocksync.print_time_to_clock(pt) as u64,
            None => 0,
        };
        if self.printer.get_start_args().contains_key("debugoutput") {
            return Ok(());
        }
        let oid = obj.oid.get().expect("neopixel oid") as i64;
        let scmd = obj.send_cmd.get().expect("neopixel_send: MCU not connected");
        let cmd = scmd.encode(&[Value::Int(oid)]).map_err(|e| crate::gcode::internal(e.0))?;
        for _ in 0..8 {
            let params = super::live_m::query(self, mcu, vec![cmd.clone()], "neopixel_result", Some(oid), Some(&obj.cq), minclock, BACKGROUND_PRIORITY_CLOCK)
                .map_err(crate::gcode::cerr)?;
            if params.int("success").unwrap_or(0) != 0 {
                return Ok(());
            }
        }
        kiln_serial::log::info("Neopixel update did not succeed");
        Ok(())
    }
}
