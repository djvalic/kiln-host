//! mcu.py's pin objects: `MCU_digital_out`, `MCU_pwm`, `MCU_adc`, with
//! their config callback (`_build_config`, through mcu.rs's McuObject),
//! their setup_* calls and their send side.
//!
//! A module makes the object where klippy's `setup_pin` does, keeps the
//! `Rc` as its runtime handle and registers it as the MCU's config
//! callback there (`load::register_gen`). Every field is a `Cell`: the
//! setup_* calls may come after the registration (as in Python), and the
//! runtime uses the object without a RefCell borrow. The send side goes
//! through `McuIo` (kiln-serial's Mcu, or a replay's stub MCU).

use std::any::Any;
use std::cell::{Cell, OnceCell};
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::Error;
use kiln_motion::py;
use kiln_motion::CommandError;
use kiln_proto::message::{MessageFormat, Value};
use kiln_serial::mcu::Mcu;
use kiln_serial::serialqueue::CommandQueue;

use crate::mcu::{BuildCtx, GenCmd, McuObject};

/// mcu.py MAX_SCHEDULE_TICKS
pub const MAX_SCHEDULE_TICKS: i64 = (1 << 31) - 1;

/// Python `int(x)` of a float, as far as an i64 holds it (ValueError /
/// OverflowError texts as CPython's)
pub fn py_int(x: f64) -> kiln_config::Result<i64> {
    if x.is_nan() {
        return Err(Error::internal("ValueError", "cannot convert float NaN to integer"));
    }
    if x.is_infinite() {
        return Err(Error::internal("OverflowError", "cannot convert float infinity to integer"));
    }
    let t = x.trunc();
    if !(-9223372036854775808.0..9223372036854775808.0).contains(&t) {
        return Err(Error { kind: kiln_config::ErrorKind::NotPorted, msg: "kiln-host: an integer beyond 64 bits is not ported".into() });
    }
    Ok(t as i64)
}

/// `math.ceil(x)` to an int (the same errors as int())
fn py_ceil(x: f64) -> kiln_config::Result<i64> {
    py_int(x.ceil())
}

/// A runtime error as klippy's exception (not a command error)
fn internal(e: Error) -> CommandError {
    crate::gcode::internal(e.msg)
}

/// What a pin object asks its MCU at runtime (mcu.py MCU's clocksync
/// wrappers, CommandWrapper.send)
pub trait McuIo {
    fn print_time_to_clock(&self, print_time: f64) -> i64;
    fn clock_to_print_time(&self, clock: f64) -> f64;
    fn clock32_to_clock64(&self, clock32: u32) -> i64;
    /// `CommandWrapper.send(data, minclock, reqclock)` on the command's queue
    fn send(&self, cmd: &McuCommand, data: &[i64], minclock: u64, reqclock: u64);
}

impl McuIo for Mcu {
    fn print_time_to_clock(&self, print_time: f64) -> i64 {
        self.clocksync.print_time_to_clock(print_time)
    }
    fn clock_to_print_time(&self, clock: f64) -> f64 {
        self.clocksync.clock_to_print_time(clock)
    }
    fn clock32_to_clock64(&self, clock32: u32) -> i64 {
        self.clocksync.clock32_to_clock64(clock32) as i64
    }
    fn send(&self, cmd: &McuCommand, data: &[i64], minclock: u64, reqclock: u64) {
        let bytes = cmd.encode(data);
        self.serial.raw_send(&bytes, minclock, reqclock, &cmd.cq);
    }
}

/// `print_time_to_clock(print_time)` of a runtime call, guarded as
/// Python's int() (a NaN or infinite print time raises)
fn clock_of(io: &dyn McuIo, print_time: f64) -> Result<i64, CommandError> {
    py_int(print_time).map_err(internal)?;
    let clock = io.print_time_to_clock(print_time);
    if clock == i64::MAX || clock == i64::MIN {
        return Err(crate::gcode::internal("kiln-host: a clock beyond 64 bits is not ported"));
    }
    Ok(clock)
}

/// mcu.py `CommandWrapper` of a pin object: the msgformat, its command
/// queue (alloc_command_queue) and the dictionary's format (looked up at
/// connect)
pub struct McuCommand {
    pub msgformat: &'static str,
    pub cq: CommandQueue,
    mf: OnceCell<Arc<MessageFormat>>,
}

impl McuCommand {
    pub fn new(msgformat: &'static str) -> McuCommand {
        McuCommand { msgformat, cq: CommandQueue::alloc(), mf: OnceCell::new() }
    }

    /// A command on a queue another command shares (`cq=cmd_queue`)
    pub fn with_cq(msgformat: &'static str, cq: CommandQueue) -> McuCommand {
        McuCommand { msgformat, cq, mf: OnceCell::new() }
    }

    /// `mcu.lookup_command(msgformat, cq=...)` (msgproto's error text)
    pub fn lookup(&self, mcu: &Mcu) -> Result<(), String> {
        let mf = mcu.serial.get_msgparser().lookup_command(self.msgformat).map_err(|e| e.0)?;
        let _ = self.mf.set(mf);
        Ok(())
    }

    /// The dictionary's format (after `lookup`)
    pub fn format(&self) -> Option<Arc<MessageFormat>> {
        self.mf.get().cloned()
    }

    /// The command's bytes (`self._cmd.encode(data)`)
    pub fn encode(&self, data: &[i64]) -> Vec<u8> {
        let mf = self.mf.get().unwrap_or_else(|| panic!("{}: not looked up (MCU not connected)", self.msgformat));
        let values: Vec<Value> = data.iter().map(|&v| Value::Int(v)).collect();
        mf.encode(&values).unwrap_or_else(|e| panic!("{}: {}", self.msgformat, e.0))
    }

    /// The command as text ("queue_digital_out oid=7 clock=0 on_ticks=1")
    pub fn text(&self, data: &[i64]) -> String {
        let mut parts = self.msgformat.split_whitespace();
        let mut out = parts.next().unwrap_or("").to_string();
        for (p, v) in parts.zip(data) {
            let name = p.split('=').next().unwrap_or(p);
            out.push_str(&format!(" {name}={v}"));
        }
        out
    }
}

// ----------------------------------------------------------------------
// MCU_digital_out
// ----------------------------------------------------------------------

/// mcu.py `MCU_digital_out`
pub struct McuDigitalOut {
    /// the MCU (index in klippy's MCU order)
    pub mcu: usize,
    pub pin: String,
    pub invert: bool,
    pub start_value: Cell<bool>,
    pub shutdown_value: Cell<bool>,
    pub max_duration: Cell<f64>,
    pub oid: Cell<Option<u32>>,
    pub last_clock: Cell<i64>,
    pub set_cmd: McuCommand,
    /// stage 15: multi_pin.PrinterMultiPin: the pins after this one (each
    /// setup_* and set_digital goes to every pin in order)
    pub extra: std::cell::RefCell<Vec<Rc<McuDigitalOut>>>,
    /// the board (connect): an extra pin's sends go to its own MCU
    pub board: OnceCell<Arc<Mcu>>,
}

impl McuDigitalOut {
    /// multi_pin.PrinterMultiPin over digital_out pins (mcu, pin, invert)
    pub fn multi(pins: &[(usize, String, bool)]) -> Rc<McuDigitalOut> {
        let head = McuDigitalOut::new(pins[0].0, &pins[0].1, pins[0].2);
        for (m, pin, inv) in &pins[1..] {
            head.extra.borrow_mut().push(McuDigitalOut::new(*m, pin, *inv));
        }
        head
    }

    /// The config callbacks this object stands for (multi_pin: every pin),
    /// by MCU index, in setup_pin order
    pub fn gens(self: &Rc<Self>) -> Vec<(usize, Rc<dyn McuObject>)> {
        let mut v: Vec<(usize, Rc<dyn McuObject>)> = vec![(self.mcu, self.clone())];
        v.extend(self.extra.borrow().iter().map(|e| (e.mcu, e.clone() as Rc<dyn McuObject>)));
        v
    }

    /// `MCU_digital_out.__init__(mcu, pin_params)`
    pub fn new(mcu: usize, pin: &str, invert: bool) -> Rc<McuDigitalOut> {
        Rc::new(McuDigitalOut {
            mcu,
            pin: pin.to_string(),
            invert,
            start_value: Cell::new(invert),
            shutdown_value: Cell::new(invert),
            max_duration: Cell::new(2.),
            oid: Cell::new(None),
            last_clock: Cell::new(0),
            set_cmd: McuCommand::new("queue_digital_out oid=%c clock=%u on_ticks=%u"),
            extra: std::cell::RefCell::new(Vec::new()),
            board: OnceCell::new(),
        })
    }

    /// `setup_max_duration(max_duration)`
    pub fn setup_max_duration(&self, max_duration: f64) {
        self.max_duration.set(max_duration);
        self.extra.borrow().iter().for_each(|e| e.setup_max_duration(max_duration));
    }

    /// `setup_start_value(start_value, shutdown_value)`
    pub fn setup_start_value(&self, start_value: bool, shutdown_value: bool) {
        self.start_value.set(start_value ^ self.invert);
        self.shutdown_value.set(shutdown_value ^ self.invert);
        self.extra.borrow().iter().for_each(|e| e.setup_start_value(start_value, shutdown_value));
    }

    /// `_build_config`
    pub fn build_config(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        let (start, shutdown) = (self.start_value.get(), self.shutdown_value.get());
        if py::truthy(self.max_duration.get()) && start != shutdown {
            return Err(Error::pins("Pin with max duration must have start value equal to shutdown value"));
        }
        let mdur_ticks = mcu.seconds_to_clock(self.max_duration.get())?;
        if mdur_ticks > MAX_SCHEDULE_TICKS {
            return Err(Error::pins("Digital pin max duration too large"));
        }
        Ok(GenCmd::new(
            &format!("digital_out {}", self.pin),
            format!(
                "config_digital_out oid={{oid}} pin={} value={} default_value={} max_duration={}",
                self.pin, start as i32, shutdown as i32, mdur_ticks
            ),
            format!("update_digital_out oid={{oid}} value={}", start as i32),
            true,
            1,
        ))
    }

    /// `set_digital(print_time, value)`
    pub fn set_digital(&self, io: &dyn McuIo, print_time: f64, value: bool) -> Result<(), CommandError> {
        let clock = clock_of(io, print_time)?;
        let oid = self.oid.get().expect("digital_out: no oid (MCU not configured)");
        io.send(&self.set_cmd, &[oid as i64, clock, (value ^ self.invert) as i64], self.last_clock.get() as u64, clock as u64);
        self.last_clock.set(clock);
        // multi_pin: the other pins, each on its board
        for e in self.extra.borrow().iter() {
            let eio: &dyn McuIo = match e.board.get() {
                Some(m) => &**m,
                None => io,
            };
            e.set_digital(eio, print_time, value)?;
        }
        Ok(())
    }
}

impl McuObject for McuDigitalOut {
    fn gen_cmd(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        self.build_config(mcu)
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        let _ = self.board.set(mcu.clone());
        self.set_cmd.lookup(mcu)
    }
}

// ----------------------------------------------------------------------
// MCU_pwm
// ----------------------------------------------------------------------

/// mcu.py `MCU_pwm`
pub struct McuPwm {
    pub mcu: usize,
    pub pin: String,
    pub invert: bool,
    pub hardware_pwm: Cell<bool>,
    pub cycle_time: Cell<f64>,
    pub max_duration: Cell<f64>,
    pub start_value: Cell<f64>,
    pub shutdown_value: Cell<f64>,
    pub oid: Cell<Option<u32>>,
    pub last_clock: Cell<i64>,
    pub last_value: Cell<f64>,
    pub pwm_max: Cell<f64>,
    /// the MCU's CLOCK_FREQ (seconds_to_clock), from `_build_config`
    pub mcu_freq: Cell<f64>,
    pub set_cmd: OnceCell<McuCommand>,
    /// stage 15: multi_pin.PrinterMultiPin: the pins after this one (each
    /// setup_* and set_pwm goes to every pin in order) and that this
    /// object is one (next_aligned_print_time returns print_time)
    pub extra: std::cell::RefCell<Vec<Rc<McuPwm>>>,
    pub multi: Cell<bool>,
    /// the board (connect): an extra pin's sends go to its own MCU
    pub board: OnceCell<Arc<Mcu>>,
}

impl McuPwm {
    /// multi_pin.PrinterMultiPin over pwm pins (mcu, pin, invert)
    pub fn multi(pins: &[(usize, String, bool)]) -> Rc<McuPwm> {
        let head = McuPwm::new(pins[0].0, &pins[0].1, pins[0].2);
        for (m, pin, inv) in &pins[1..] {
            head.extra.borrow_mut().push(McuPwm::new(*m, pin, *inv));
        }
        head.multi.set(true);
        head
    }

    /// The config callbacks this object stands for (multi_pin: every pin),
    /// by MCU index, in setup_pin order
    pub fn gens(self: &Rc<Self>) -> Vec<(usize, Rc<dyn McuObject>)> {
        let mut v: Vec<(usize, Rc<dyn McuObject>)> = vec![(self.mcu, self.clone())];
        v.extend(self.extra.borrow().iter().map(|e| (e.mcu, e.clone() as Rc<dyn McuObject>)));
        v
    }

    /// `MCU_pwm.__init__(mcu, pin_params)`
    pub fn new(mcu: usize, pin: &str, invert: bool) -> Rc<McuPwm> {
        let inv = if invert { 1. } else { 0. };
        Rc::new(McuPwm {
            mcu,
            pin: pin.to_string(),
            invert,
            hardware_pwm: Cell::new(false),
            cycle_time: Cell::new(0.100),
            max_duration: Cell::new(2.),
            start_value: Cell::new(inv),
            shutdown_value: Cell::new(inv),
            oid: Cell::new(None),
            last_clock: Cell::new(0),
            last_value: Cell::new(0.),
            pwm_max: Cell::new(0.),
            mcu_freq: Cell::new(0.),
            set_cmd: OnceCell::new(),
            extra: std::cell::RefCell::new(Vec::new()),
            multi: Cell::new(false),
            board: OnceCell::new(),
        })
    }

    /// `setup_max_duration(max_duration)`
    pub fn setup_max_duration(&self, max_duration: f64) {
        self.max_duration.set(max_duration);
        self.extra.borrow().iter().for_each(|e| e.setup_max_duration(max_duration));
    }

    /// `setup_cycle_time(cycle_time, hardware_pwm=False)`
    pub fn setup_cycle_time(&self, cycle_time: f64, hardware_pwm: bool) {
        self.cycle_time.set(cycle_time);
        self.hardware_pwm.set(hardware_pwm);
        self.extra.borrow().iter().for_each(|e| e.setup_cycle_time(cycle_time, hardware_pwm));
    }

    /// `setup_start_value(start_value, shutdown_value)`
    pub fn setup_start_value(&self, start_value: f64, shutdown_value: f64) {
        self.extra.borrow().iter().for_each(|e| e.setup_start_value(start_value, shutdown_value));
        self.setup_start_value_one(start_value, shutdown_value);
    }

    fn setup_start_value_one(&self, mut start_value: f64, mut shutdown_value: f64) {
        if self.invert {
            start_value = 1. - start_value;
            shutdown_value = 1. - shutdown_value;
        }
        self.start_value.set(py::max2(0., py::min2(1., start_value)));
        self.shutdown_value.set(py::max2(0., py::min2(1., shutdown_value)));
        self.last_value.set(self.start_value.get());
    }

    /// `_build_config`
    pub fn build_config(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        let (start, shutdown) = (self.start_value.get(), self.shutdown_value.get());
        if py::truthy(self.max_duration.get()) && start != shutdown {
            return Err(Error::pins("Pin with max duration must have start value equal to shutdown value"));
        }
        self.mcu_freq.set(mcu.freq);
        // curtime = reactor.monotonic(); printtime = estimated_print_time
        self.last_clock.set(mcu.print_time_to_clock(mcu.print_time + 0.200)?);
        let cycle_ticks = mcu.seconds_to_clock(self.cycle_time.get())?;
        let mdur_ticks = mcu.seconds_to_clock(self.max_duration.get())?;
        if mdur_ticks > MAX_SCHEDULE_TICKS {
            return Err(Error::pins("PWM pin max duration too large"));
        }
        let what = format!("pwm {}", self.pin);
        if self.hardware_pwm.get() {
            let pwm_max = mcu.get_constant_float("PWM_MAX")?;
            self.pwm_max.set(pwm_max);
            let config = format!(
                "config_pwm_out oid={{oid}} pin={} cycle_ticks={} value={} default_value={} max_duration={}",
                self.pin,
                cycle_ticks,
                py_int(start * pwm_max)?,
                py_int(shutdown * pwm_max)?,
                mdur_ticks
            );
            let svalue = py_int(start * pwm_max + 0.5)?;
            let restart = format!("queue_pwm_out oid={{oid}} clock={} value={}", self.last_clock.get(), svalue);
            let _ = self.set_cmd.set(McuCommand::new("queue_pwm_out oid=%c clock=%u value=%hu"));
            return Ok(GenCmd::new(&what, config, restart, true, 1));
        }
        // Software PWM
        if !(shutdown == 0. || shutdown == 1.) {
            return Err(Error::pins("shutdown value must be 0.0 or 1.0 on soft pwm"));
        }
        if cycle_ticks > MAX_SCHEDULE_TICKS {
            return Err(Error::pins("PWM pin cycle time too large"));
        }
        let config = vec![
            format!(
                "config_digital_out oid={{oid}} pin={} value={} default_value={} max_duration={}",
                self.pin,
                (start >= 1.0) as i32,
                (shutdown >= 0.5) as i32,
                mdur_ticks
            ),
            format!("set_digital_out_pwm_cycle oid={{oid}} cycle_ticks={cycle_ticks}"),
        ];
        self.pwm_max.set(cycle_ticks as f64);
        let svalue = py_int(start * cycle_ticks as f64 + 0.5)?;
        let init = vec![format!("queue_digital_out oid={{oid}} clock={} on_ticks={}", self.last_clock.get(), svalue)];
        let _ = self.set_cmd.set(McuCommand::new("queue_digital_out oid=%c clock=%u on_ticks=%u"));
        let mut g = GenCmd::new(&what, String::new(), String::new(), true, 1);
        g.config = config;
        g.restart = Vec::new();
        g.init = init;
        Ok(g)
    }

    /// `next_aligned_print_time(print_time, allow_early=0.)`
    pub fn next_aligned_print_time(&self, io: &dyn McuIo, print_time: f64, allow_early: f64) -> Result<f64, CommandError> {
        // multi_pin.PrinterMultiPin.next_aligned_print_time
        if self.multi.get() {
            return Ok(print_time);
        }
        // Filter cases where there is no need to sync anything
        if self.hardware_pwm.get() {
            return Ok(print_time);
        }
        let last_value = self.last_value.get();
        if last_value == 1. || last_value == 0. {
            return Ok(print_time);
        }
        // Simplify the calling and allow scheduling slightly earlier
        let req_ptime = print_time - py::min2(allow_early, 0.5 * self.cycle_time.get());
        let cycle_ticks = py_int(self.cycle_time.get() * self.mcu_freq.get()).map_err(internal)?;
        let req_clock = clock_of(io, req_ptime)?;
        let last_clock = self.last_clock.get();
        if cycle_ticks == 0 {
            return Err(crate::gcode::internal("ZeroDivisionError: division by zero"));
        }
        let pulses = (req_clock - last_clock + cycle_ticks - 1).div_euclid(cycle_ticks);
        let next_clock = last_clock + pulses * cycle_ticks;
        Ok(io.clock_to_print_time(next_clock as f64))
    }

    // MCU_pwm.set_pwm(print_time, value) of one pin
    fn set_pwm_one(&self, io: &dyn McuIo, print_time: f64, mut value: f64) -> Result<(), CommandError> {
        if self.invert {
            value = 1. - value;
        }
        let v = py_int(py::max2(0., py::min2(1., value)) * self.pwm_max.get() + 0.5).map_err(internal)?;
        let clock = clock_of(io, print_time)?;
        let oid = self.oid.get().expect("pwm: no oid (MCU not configured)");
        let cmd = self.set_cmd.get().expect("pwm: not configured");
        io.send(cmd, &[oid as i64, clock, v], self.last_clock.get() as u64, clock as u64);
        self.last_clock.set(clock);
        self.last_value.set(value);
        Ok(())
    }

    /// `set_pwm(print_time, value)`; multi_pin: every pin in order, each
    /// on its board
    pub fn set_pwm(&self, io: &dyn McuIo, print_time: f64, value: f64) -> Result<(), CommandError> {
        self.set_pwm_one(io, print_time, value)?;
        for e in self.extra.borrow().iter() {
            let eio: &dyn McuIo = match e.board.get() {
                Some(m) => &**m,
                None => io,
            };
            e.set_pwm_one(eio, print_time, value)?;
        }
        Ok(())
    }
}

impl McuObject for McuPwm {
    fn gen_cmd(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        self.build_config(mcu)
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        let _ = self.board.set(mcu.clone());
        match self.set_cmd.get() {
            Some(c) => c.lookup(mcu),
            None => Ok(()),
        }
    }
}

// ----------------------------------------------------------------------
// MCU_adc
// ----------------------------------------------------------------------

/// `setup_adc_callback(callback)`: called with the context of the
/// response (the Host, or a replay's) and the samples
/// [(read_time, value)]
pub type AdcCallback = Rc<dyn Fn(&mut dyn Any, &[(f64, f64)])>;

/// mcu.py `MCU_adc`
pub struct McuAdc {
    pub mcu: usize,
    pub pin: String,
    pub min_sample: Cell<f64>,
    pub max_sample: Cell<f64>,
    pub sample_time: Cell<f64>,
    pub report_time: Cell<f64>,
    pub sample_count: Cell<i64>,
    pub batch_num: Cell<i64>,
    pub range_check_count: Cell<i64>,
    pub report_clock: Cell<i64>,
    pub last_state: Cell<(f64, f64)>,
    pub oid: Cell<Option<u32>>,
    callback: Cell<Option<AdcCallback>>,
    pub inv_max_adc: Cell<f64>,
    /// the old query_analog_in (one value per report) was used
    pub old_format: Cell<bool>,
    /// batch hw2: adc_scaled's MCU_scaled_adc over this MCU_adc (its
    /// _handle_callback) and that object's _last_state
    pub scale: OnceCell<Rc<AdcScale>>,
    pub scaled_last: Cell<(f64, f64)>,
    /// batch hw2: an ads1x1x pin's chip (handle_report_time_update after
    /// setup_adc_sample); such a pin has no MCU object
    pub chip_hook: OnceCell<Rc<dyn Fn()>>,
}

/// adc_scaled.PrinterADCScaled's smoothed vref and vssa readings
pub struct AdcScale {
    pub last_vref: Cell<(f64, f64)>,
    pub last_vssa: Cell<(f64, f64)>,
    pub inv_smooth_time: f64,
}

impl AdcScale {
    // PrinterADCScaled.calc_smooth
    fn calc_smooth(&self, read_time: f64, read_value: f64, last: (f64, f64)) -> (f64, f64) {
        let (last_time, last_value) = last;
        let time_diff = read_time - last_time;
        let value_diff = read_value - last_value;
        let adj_time = kiln_motion::py::min2(time_diff * self.inv_smooth_time, 1.);
        let smoothed_value = last_value + value_diff * adj_time;
        (read_time, smoothed_value)
    }

    // PrinterADCScaled.vref_callback / vssa_callback
    pub fn update(&self, vssa: bool, samples: &[(f64, f64)]) {
        let (read_time, read_value) = *samples.last().unwrap();
        let cell = if vssa { &self.last_vssa } else { &self.last_vref };
        cell.set(self.calc_smooth(read_time, read_value, cell.get()));
    }
}

/// BYTES_PER_SAMPLE
const BYTES_PER_SAMPLE: usize = 2;

impl McuAdc {
    /// `MCU_adc.__init__(mcu, pin_params)`
    pub fn new(mcu: usize, pin: &str) -> Rc<McuAdc> {
        Rc::new(McuAdc {
            mcu,
            pin: pin.to_string(),
            min_sample: Cell::new(0.),
            max_sample: Cell::new(0.),
            sample_time: Cell::new(0.),
            report_time: Cell::new(0.),
            sample_count: Cell::new(0),
            batch_num: Cell::new(0),
            range_check_count: Cell::new(0),
            report_clock: Cell::new(0),
            last_state: Cell::new((0., 0.)),
            oid: Cell::new(None),
            callback: Cell::new(None),
            inv_max_adc: Cell::new(0.),
            old_format: Cell::new(false),
            scale: OnceCell::new(),
            scaled_last: Cell::new((0., 0.)),
            chip_hook: OnceCell::new(),
        })
    }

    /// `setup_adc_sample(report_time, sample_time=0., sample_count=1,
    /// batch_num=1, minval=0., maxval=1., range_check_count=0)`
    #[allow(clippy::too_many_arguments)]
    pub fn setup_adc_sample(
        &self,
        report_time: f64,
        sample_time: f64,
        sample_count: i64,
        batch_num: i64,
        minval: f64,
        maxval: f64,
        range_check_count: i64,
    ) {
        self.report_time.set(report_time);
        self.sample_time.set(sample_time);
        self.sample_count.set(sample_count);
        self.batch_num.set(1.max((48 / 2).min(batch_num)));
        self.min_sample.set(minval);
        self.max_sample.set(maxval);
        self.range_check_count.set(range_check_count);
        if let Some(f) = self.chip_hook.get() {
            f();
        }
    }

    /// `setup_adc_callback(callback)`
    pub fn setup_adc_callback(&self, callback: AdcCallback) {
        self.callback.set(Some(callback));
    }

    /// `get_last_value()` (an adc_scaled pin: MCU_scaled_adc's)
    pub fn get_last_value(&self) -> (f64, f64) {
        if self.scale.get().is_some() {
            return self.scaled_last.get();
        }
        self.last_state.get()
    }

    /// `_build_config`
    pub fn build_config(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        let what = format!("adc {}", self.pin);
        let sample_count = self.sample_count.get();
        if sample_count == 0 {
            return Ok(GenCmd::none(&what));
        }
        let config = format!("config_analog_in oid={{oid}} pin={}", self.pin);
        let query_slot = mcu.query_slot()?;
        let sample_ticks = mcu.seconds_to_clock(self.sample_time.get())?;
        let mcu_adc_max = mcu.get_constant_float("ADC_MAX")?;
        let max_adc = sample_count as f64 * mcu_adc_max;
        if max_adc >= (1 << 16) as f64 {
            return Err(Error::config(format!("ADC sample_count={sample_count} too large for MCU")));
        }
        self.inv_max_adc.set(1.0 / max_adc);
        self.report_clock.set(mcu.seconds_to_clock(self.report_time.get())?);
        let min_sample = 0.max(0xffff.min(py_int(self.min_sample.get() * max_adc)?));
        let max_sample = 0.max(0xffff.min(py_ceil(self.max_sample.get() * max_adc)?));
        // Setup periodic query and register response handler
        let oldcmd = "query_analog_in oid=%c clock=%u sample_ticks=%u sample_count=%c rest_ticks=%u min_value=%hu max_value=%hu range_check_count=%c";
        let init = if self.batch_num.get() == 1 && mcu.has_command(oldcmd) {
            self.old_format.set(true);
            format!(
                "query_analog_in oid={{oid}} clock={{query_slot}} sample_ticks={} sample_count={} rest_ticks={} min_value={} max_value={} range_check_count={}",
                sample_ticks,
                sample_count,
                self.report_clock.get(),
                min_sample,
                max_sample,
                self.range_check_count.get()
            )
        } else {
            self.old_format.set(false);
            let bytes_per_report = self.batch_num.get() * BYTES_PER_SAMPLE as i64;
            format!(
                "query_analog_in oid={{oid}} clock={{query_slot}} sample_ticks={} sample_count={} rest_ticks={} bytes_per_report={} min_value={} max_value={} range_check_count={}",
                sample_ticks,
                sample_count,
                self.report_clock.get(),
                bytes_per_report,
                min_sample,
                max_sample,
                self.range_check_count.get()
            )
        };
        let mut g = GenCmd::new(&what, config, String::new(), true, 0);
        g.restart = Vec::new();
        g.init = vec![init];
        g.query_slot = Some(query_slot);
        Ok(g)
    }

    /// The response format register_serial_response waits for
    pub fn response_format(&self) -> &'static str {
        if self.old_format.get() {
            "analog_in_state oid=%c next_clock=%u value=%hu"
        } else {
            "analog_in_state oid=%c next_clock=%u values=%*s"
        }
    }

    /// The samples to the callback, as a report's handler does (the
    /// heater replay delivers its own)
    pub fn report(&self, cx: &mut dyn Any, samples: &[(f64, f64)]) -> Result<(), (&'static str, String)> {
        // Report the data
        self.last_state.set(*samples.last().unwrap());
        if let Some(sc) = self.scale.get() {
            // MCU_scaled_adc._handle_callback
            let max_adc = sc.last_vref.get().1;
            let min_adc = sc.last_vssa.get().1;
            let den = max_adc - min_adc;
            if den == 0. {
                return Err(("ZeroDivisionError", "division by zero".into()));
            }
            let adj: Vec<(f64, f64)> = samples.iter().map(|&(t, v)| (t, (v - min_adc) / den)).collect();
            self.scaled_last.set(*adj.last().unwrap());
            self.call(cx, &adj);
            return Ok(());
        }
        self.call(cx, samples);
        Ok(())
    }

    fn call(&self, cx: &mut dyn Any, samples: &[(f64, f64)]) {
        if let Some(cb) = self.callback.take() {
            cb(cx, samples);
            let again = self.callback.take();
            self.callback.set(again.or(Some(cb)));
        }
    }

    /// `_old_handle_analog_in_state(params)`
    pub fn old_handle_analog_in_state(&self, cx: &mut dyn Any, io: &dyn McuIo, next_clock32: u32, value: u16) -> Result<(), (&'static str, String)> {
        let last_value = value as f64 * self.inv_max_adc.get();
        let next_clock = io.clock32_to_clock64(next_clock32);
        let last_read_clock = next_clock - self.report_clock.get();
        let last_read_time = io.clock_to_print_time(last_read_clock as f64);
        self.report(cx, &[(last_read_time, last_value)])
    }

    /// `_handle_analog_in_state(params)`: `values` the raw bytes. Err:
    /// Python's exception (no samples: IndexError)
    pub fn handle_analog_in_state(&self, cx: &mut dyn Any, io: &dyn McuIo, next_clock32: u32, raw_values: &[u8]) -> Result<(), (&'static str, String)> {
        // Extract adc values and their sample time
        let next_clock = io.clock32_to_clock64(next_clock32);
        let num = raw_values.len() / BYTES_PER_SAMPLE;
        if num == 0 {
            return Err(("IndexError", "list index out of range".into()));
        }
        let report_clock = self.report_clock.get();
        let inv = self.inv_max_adc.get();
        let mut buf = [(0f64, 0f64); 24];
        let mut big = Vec::new();
        let samples: &mut [(f64, f64)] = if num <= buf.len() {
            &mut buf[..num]
        } else {
            big.resize(num, (0., 0.));
            &mut big
        };
        for (i, s) in samples.iter_mut().enumerate() {
            let clock = next_clock - (num - i) as i64 * report_clock;
            let raw = u16::from_le_bytes([raw_values[i * BYTES_PER_SAMPLE], raw_values[i * BYTES_PER_SAMPLE + 1]]);
            *s = (io.clock_to_print_time(clock as f64), raw as f64 * inv);
        }
        self.report(cx, samples)
    }
}

impl McuObject for McuAdc {
    fn gen_cmd(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        self.build_config(mcu)
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        if self.oid.get().is_none() {
            return Ok(());
        }
        // AsyncResponseWrapper._register (a post_init callback): the
        // response format must be in the dictionary. In batch mode no
        // report arrives, so nothing is registered with the serial reader.
        mcu.serial.get_msgparser().lookup_command(self.response_format()).map(|_| ()).map_err(|e| e.0)
    }
    /// Live mode: analog_in_state (oid) to the reactor, its next_clock
    /// extended to 64 bits on the dispatch thread at receive time (as
    /// klippy's handler does it in the serial thread)
    fn live_responses(self: Rc<Self>, mcu: &Arc<Mcu>) -> Vec<crate::live::mcu::LiveResponse> {
        let Some(oid) = self.oid.get() else { return Vec::new() };
        // (a Weak: the reader keeps the hook, the clocksync keeps the reader)
        let cs = Arc::downgrade(&mcu.clocksync);
        let pre: kiln_serial::serialhdl::PreHook = Arc::new(move |p: &mut kiln_serial::serialhdl::Params| {
            if let Some(cs) = cs.upgrade() {
                p.ext_clock = p.int("next_clock").map(|c| cs.clock32_to_clock64(c as u32));
            }
        });
        let m = mcu.clone();
        let me = self.clone();
        let handler: crate::live::mcu::RespFn = Rc::new(move |h: &mut crate::printer::Host, p: &kiln_serial::serialhdl::Params| {
            if let Err(e) = me.deliver(h, &*m, p) {
                kiln_serial::log::exception(&format!("{}Exception in serial callback", m.serial.warn_prefix), e.0, &e.1);
            }
        });
        vec![crate::live::mcu::LiveResponse { name: "analog_in_state".into(), oid: Some(oid as i64), pre: Some(pre), handler }]
    }
}

/// An MCU's clock wrappers with the 32-bit clock of one delivered response
/// already extended (Params::ext_clock, done at receive time)
pub struct Extended<'a> {
    pub io: &'a dyn McuIo,
    pub clock64: i64,
}

impl McuIo for Extended<'_> {
    fn print_time_to_clock(&self, print_time: f64) -> i64 {
        self.io.print_time_to_clock(print_time)
    }
    fn clock_to_print_time(&self, clock: f64) -> f64 {
        self.io.clock_to_print_time(clock)
    }
    fn clock32_to_clock64(&self, _clock32: u32) -> i64 {
        self.clock64
    }
    fn send(&self, cmd: &McuCommand, data: &[i64], minclock: u64, reqclock: u64) {
        self.io.send(cmd, data, minclock, reqclock)
    }
}

impl McuAdc {
    /// A delivered analog_in_state: the old or the batched handler, with
    /// the clock the dispatch thread extended (without one, the 32-bit
    /// value as it came)
    pub fn deliver(&self, cx: &mut dyn Any, io: &dyn McuIo, p: &kiln_serial::serialhdl::Params) -> Result<(), (&'static str, String)> {
        let next_clock32 = p.int("next_clock").unwrap_or(0) as u32;
        let clock64 = p.ext_clock.map(|c| c as i64).unwrap_or(next_clock32 as i64);
        let xio = Extended { io, clock64 };
        if self.old_format.get() {
            let value = p.int("value").unwrap_or(0) as u16;
            self.old_handle_analog_in_state(cx, &xio, next_clock32, value)
        } else {
            let raw = p.get("values").and_then(Value::as_bytes).unwrap_or(&[]).to_vec();
            self.handle_analog_in_state(cx, &xio, next_clock32, &raw)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kiln_proto::dict::MessageParser;
    use std::cell::RefCell;

    const MAINBOARD: &[u8] = include_bytes!("../../../data/mcu-dicts/v0.13.0-803-g4cd711119/mainboard.dict");
    const EBOARD: &[u8] = include_bytes!("../../../data/mcu-dicts/v0.13.0-803-g4cd711119/eboard.dict");

    fn f(hex: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(hex, 16).unwrap())
    }

    /// klippy's text for one object at an oid (generate's form)
    fn lines(g: &GenCmd, oid: u32) -> (Vec<String>, Vec<String>, Vec<String>) {
        let m = |v: &Vec<String>| v.iter().map(|c| g.line(c, oid)).collect();
        (m(&g.config), m(&g.restart), m(&g.init))
    }

    fn ctx(mp: &MessageParser, print_time: f64) -> BuildCtx<'_> {
        BuildCtx { mp, freq: mp.get_constant_float("CLOCK_FREQ").unwrap(), print_time }
    }

    /// A stub MCU: clocksync at (0, freq), sends kept as text
    struct Io {
        freq: f64,
        sent: RefCell<Vec<String>>,
    }

    impl McuIo for Io {
        fn print_time_to_clock(&self, print_time: f64) -> i64 {
            (print_time * self.freq) as i64
        }
        fn clock_to_print_time(&self, clock: f64) -> f64 {
            clock / self.freq
        }
        fn clock32_to_clock64(&self, clock32: u32) -> i64 {
            clock32 as i64
        }
        fn send(&self, cmd: &McuCommand, data: &[i64], minclock: u64, reqclock: u64) {
            self.sent.borrow_mut().push(format!("{} minclock={minclock} reqclock={reqclock}", cmd.text(data)));
        }
    }

    // heaters.py Heater.__init__: the heater_bed's PB9 (pwm_cycle_time
    // 0.100, MAX_HEAT_TIME 3.0); oracle config.json, mainboard oid 14
    #[test]
    fn heater_bed_pwm_pb9() {
        let mp = MessageParser::from_dict(MAINBOARD).unwrap();
        let pwm = McuPwm::new(0, "PB9", false);
        pwm.setup_cycle_time(0.100, false);
        pwm.setup_max_duration(3.0);
        let g = pwm.build_config(&ctx(&mp, 0.)).unwrap();
        assert_eq!((g.oid_at_build, g.move_slots), (true, 1));
        assert_eq!(
            lines(&g, 14),
            (
                vec![
                    "config_digital_out oid=14 pin=PB9 value=0 default_value=0 max_duration=432000000".to_string(),
                    "set_digital_out_pwm_cycle oid=14 cycle_ticks=14400000".to_string()
                ],
                vec![],
                vec!["queue_digital_out oid=14 clock=28800000 on_ticks=0".to_string()]
            )
        );
        assert_eq!(pwm.pwm_max.get(), 14400000.);
    }

    // heater_replay.py's eboard PA8 heater at estimated print time 0.75
    // (s01: start 1235.25, systime_offset 1234.5): its config lines and the
    // first two queue_digital_out sends of s01's trace
    #[test]
    fn heater_pwm_replay_sends() {
        let mp = MessageParser::from_dict(EBOARD).unwrap();
        let pwm = McuPwm::new(1, "PA8", false);
        pwm.setup_cycle_time(0.100, false);
        pwm.setup_max_duration(3.0);
        let g = pwm.build_config(&ctx(&mp, 1235.25 - 1234.5)).unwrap();
        assert_eq!(lines(&g, 12).2, vec!["queue_digital_out oid=12 clock=136800000 on_ticks=0".to_string()]);
        pwm.set_oid(12);
        let io = Io { freq: 144000000., sent: RefCell::new(Vec::new()) };
        pwm.set_pwm(&io, f("400876c8b4395810"), f("3ff0000000000000")).unwrap();
        pwm.set_pwm(&io, f("4015d4fdf3b645a2"), f("3ff0000000000000")).unwrap();
        assert_eq!(
            *io.sent.borrow(),
            vec![
                "queue_digital_out oid=12 clock=440352000 on_ticks=14400000 minclock=136800000 reqclock=440352000",
                "queue_digital_out oid=12 clock=785952000 on_ticks=14400000 minclock=440352000 reqclock=785952000"
            ]
        );
        // value: int(max(0., min(1., v)) * pwm_max + 0.5); NaN as min(1., nan)
        pwm.set_pwm(&io, 6., 0.25).unwrap();
        pwm.set_pwm(&io, 7., f64::NAN).unwrap();
        pwm.set_pwm(&io, 8., -1.).unwrap();
        let s = io.sent.borrow();
        assert!(s[2].contains("on_ticks=3600000 "), "{}", s[2]);
        assert!(s[3].contains("on_ticks=14400000 "), "{}", s[3]);
        assert!(s[4].contains("on_ticks=0 "), "{}", s[4]);
        drop(s);
        assert!(crate::gcode::is_internal(&pwm.set_pwm(&io, f64::NAN, 0.).unwrap_err()));
    }

    // fan.py Fan.__init__: heater_fan heat_fan on eboard PB4 (cycle_time
    // 0.010, max_duration 0, start 0, shutdown_speed 1); eboard oid 7
    #[test]
    fn eboard_fan_pwm_pb4() {
        let mp = MessageParser::from_dict(EBOARD).unwrap();
        let pwm = McuPwm::new(1, "PB4", false);
        pwm.setup_max_duration(0.);
        pwm.setup_cycle_time(0.010, false);
        pwm.setup_start_value(0., py::max2(0., py::min2(1.0, 1.0)));
        let g = pwm.build_config(&ctx(&mp, 0.)).unwrap();
        assert_eq!(
            lines(&g, 7),
            (
                vec![
                    "config_digital_out oid=7 pin=PB4 value=0 default_value=1 max_duration=0".to_string(),
                    "set_digital_out_pwm_cycle oid=7 cycle_ticks=1440000".to_string()
                ],
                vec![],
                vec!["queue_digital_out oid=7 clock=28800000 on_ticks=0".to_string()]
            )
        );
        // errors as klippy's
        pwm.setup_max_duration(2.);
        assert_eq!(pwm.build_config(&ctx(&mp, 0.)).err().unwrap().msg, "Pin with max duration must have start value equal to shutdown value");
        pwm.setup_max_duration(0.);
        pwm.setup_start_value(0., 0.5);
        assert_eq!(pwm.build_config(&ctx(&mp, 0.)).err().unwrap().msg, "shutdown value must be 0.0 or 1.0 on soft pwm");
        pwm.setup_start_value(0., 0.);
        pwm.setup_cycle_time(15., false);
        assert_eq!(pwm.build_config(&ctx(&mp, 0.)).err().unwrap().msg, "PWM pin cycle time too large");
        pwm.setup_cycle_time(0.010, false);
        pwm.setup_max_duration(15.);
        assert_eq!(pwm.build_config(&ctx(&mp, 0.)).err().unwrap().msg, "PWM pin max duration too large");
        pwm.setup_max_duration(f64::NAN);
        let e = pwm.build_config(&ctx(&mp, 0.)).err().unwrap();
        assert_eq!((e.kind, e.msg.as_str()), (kiln_config::ErrorKind::Internal("ValueError".into()), "cannot convert float NaN to integer"));
        // inverted: start/shutdown as 1 - v
        let inv = McuPwm::new(1, "PB4", true);
        inv.setup_max_duration(0.);
        inv.setup_start_value(0.25, 0.);
        let g = inv.build_config(&ctx(&mp, 0.)).unwrap();
        assert_eq!(g.config[0], "config_digital_out oid={oid} pin=PB4 value=0 default_value=1 max_duration=0");
        assert_eq!(g.init[0], "queue_digital_out oid={oid} clock=28800000 on_ticks=10800000");
    }

    #[test]
    fn hardware_pwm() {
        let mp = MessageParser::from_dict(MAINBOARD).unwrap();
        let pwm = McuPwm::new(0, "PB9", false);
        pwm.setup_max_duration(0.);
        pwm.setup_cycle_time(0.001, true);
        pwm.setup_start_value(0.3, 0.);
        // PWM_MAX 32768: "%d" % (0.3 * 32768.) and int(0.3 * 32768. + 0.5)
        let g = pwm.build_config(&ctx(&mp, 0.)).unwrap();
        assert_eq!(g.config, vec!["config_pwm_out oid={oid} pin=PB9 cycle_ticks=144000 value=9830 default_value=0 max_duration=0"]);
        assert_eq!(g.restart, vec!["queue_pwm_out oid={oid} clock=28800000 value=9830"]);
        assert!(g.init.is_empty());
        assert_eq!(pwm.pwm_max.get(), 32768.);
    }

    // heaters.py: the heater_bed's thermistor on PA0 (REPORT_TIME 0.300,
    // SAMPLE_TIME 0.001, SAMPLE_COUNT 8, RANGE_CHECK_COUNT 4, minval and
    // maxval from heater_replay's trace); mainboard oid 13. And the
    // extruder's on eboard PA0, oid 11.
    #[test]
    fn adc_pa0() {
        let mp = MessageParser::from_dict(MAINBOARD).unwrap();
        let adc = McuAdc::new(0, "PA0");
        adc.setup_adc_sample(0.300, 0.001, 8, 1, f("3fd8a928b1e57a39"), f("3fef852f423faba9"), 4);
        let g = adc.build_config(&ctx(&mp, 0.)).unwrap();
        assert_eq!((g.oid_at_build, g.move_slots), (true, 0));
        assert_eq!(
            lines(&g, 13),
            (
                vec!["config_analog_in oid=13 pin=PA0".to_string()],
                vec![],
                vec!["query_analog_in oid=13 clock=162720000 sample_ticks=144000 sample_count=8 rest_ticks=43200000 bytes_per_report=2 min_value=12623 max_value=32269 range_check_count=4".to_string()]
            )
        );
        let mp = MessageParser::from_dict(EBOARD).unwrap();
        let adc = McuAdc::new(1, "PA0");
        adc.setup_adc_sample(0.300, 0.001, 8, 1, f("3f87455ba03c2c18"), f("3fef852f423faba9"), 4);
        let g = adc.build_config(&ctx(&mp, 0.)).unwrap();
        assert_eq!(
            lines(&g, 11).2,
            vec!["query_analog_in oid=11 clock=159840000 sample_ticks=144000 sample_count=8 rest_ticks=43200000 bytes_per_report=2 min_value=372 max_value=32269 range_check_count=4".to_string()]
        );
        // no samples: no oid, no command
        let none = McuAdc::new(1, "PA1");
        assert!(none.build_config(&ctx(&mp, 0.)).unwrap().config.is_empty());
        // sample_count * ADC_MAX >= 1 << 16
        adc.setup_adc_sample(0.300, 0.001, 17, 1, 0., 1., 4);
        assert_eq!(adc.build_config(&ctx(&mp, 0.)).err().unwrap().msg, "ADC sample_count=17 too large for MCU");
    }

    #[test]
    fn adc_reports() {
        let mp = MessageParser::from_dict(MAINBOARD).unwrap();
        let adc = McuAdc::new(0, "PA0");
        adc.setup_adc_sample(0.300, 0.001, 8, 1, 0., 1., 4);
        adc.build_config(&ctx(&mp, 0.)).unwrap();
        let got: Rc<RefCell<Vec<(f64, f64)>>> = Rc::new(RefCell::new(Vec::new()));
        let g2 = got.clone();
        adc.setup_adc_callback(Rc::new(move |_cx, s| g2.borrow_mut().extend_from_slice(s)));
        let io = Io { freq: 144000000., sent: RefCell::new(Vec::new()) };
        // two samples: (ctpt(next_clock - (num - i) * report_clock), v * inv_max_adc)
        adc.handle_analog_in_state(&mut (), &io, 500000000, &[0x10, 0x27, 0xff, 0x7f]).unwrap();
        let inv = 1.0 / (8. * 4095.);
        let want = vec![
            ((500000000 - 2 * 43200000) as f64 / 144000000., 10000. * inv),
            ((500000000 - 43200000) as f64 / 144000000., 32767. * inv),
        ];
        assert_eq!(*got.borrow(), want);
        assert_eq!(adc.get_last_value(), want[1]);
        assert!(adc.handle_analog_in_state(&mut (), &io, 0, &[]).is_err());
        adc.old_handle_analog_in_state(&mut (), &io, 500000000, 100).unwrap();
        assert_eq!(adc.get_last_value(), ((500000000 - 43200000) as f64 / 144000000., 100. * inv));
    }

    // live mode: an analog_in_state delivered through the reactor with
    // its next_clock extended to 64 bits on the dispatch thread (an hour
    // in, past the first 32-bit wrap at 144 MHz: ~29.8 s); delivered
    // without the extension (wrong on purpose) the sample times are the
    // board's clock modulo 2**32, 2**32 / 144e6 = 29.83 s off
    #[test]
    fn adc_delivered_with_clock_extension() {
        let mp = MessageParser::from_dict(MAINBOARD).unwrap();
        let adc = McuAdc::new(0, "PA0");
        adc.setup_adc_sample(0.300, 0.001, 8, 1, 0., 1., 4);
        adc.build_config(&ctx(&mp, 0.)).unwrap();
        let got: Rc<RefCell<Vec<(f64, f64)>>> = Rc::new(RefCell::new(Vec::new()));
        let g2 = got.clone();
        adc.setup_adc_callback(Rc::new(move |_cx, s| g2.borrow_mut().extend_from_slice(s)));
        let io = Io { freq: 144000000., sent: RefCell::new(Vec::new()) };
        let clock64: u64 = 3600 * 144000000 + 12345;
        let clock32 = clock64 as u32;
        let cmd = mp.create_command(&format!("analog_in_state oid=13 next_clock={clock32} values=1027")).unwrap();
        let blk = kiln_proto::frame::encode_msgblock(1, &cmd);
        let msg = mp.parse(&blk).unwrap();
        let mut p = kiln_serial::serialhdl::Params { msg, sent_time: 0., receive_time: 0., ext_clock: None };
        // the registration's hook (dispatch thread): the clocksync's
        // clock32_to_clock64 from its last clock (a get_clock 0.1 s before)
        adc.set_oid(13);
        let link = kiln_serial::mcu::Printer::new(kiln_serial::reactor::Reactor::new());
        let cfg = kiln_serial::mcu::BoardConfig {
            name: "mcu".into(), serial: String::new(), baud: 0, oid_count: 0, config_cmds: vec![], restart_cmds: vec![],
            init_cmds: vec![], expect_crc: None, responses: vec![],
        };
        let m = Mcu::new(&link, cfg, kiln_serial::clocksync::ClockSync::new());
        m.clocksync.state.lock().unwrap().last_clock = clock64 - 14400000;
        let r = adc.clone().live_responses(&m);
        assert_eq!((r.len(), r[0].name.as_str(), r[0].oid), (1, "analog_in_state", Some(13)));
        (r[0].pre.as_ref().expect("the clock extension hook"))(&mut p);
        assert_eq!(p.ext_clock, Some(clock64));
        adc.deliver(&mut (), &io, &p).unwrap();
        let want_t = (clock64 as i64 - 43200000) as f64 / 144000000.;
        assert_eq!(got.borrow()[0], (want_t, 10000. / (8. * 4095.)));
        // without the extension: the 32-bit clock as it came
        p.ext_clock = None;
        adc.deliver(&mut (), &io, &p).unwrap();
        let wrong = got.borrow()[1].0;
        assert!((want_t - wrong - 4294967296. / 144000000. * ((clock64 >> 32) as f64)).abs() < 1e-6, "{want_t} {wrong}");
        assert_ne!(wrong, want_t);
    }

    // stepper_enable.py's enable pin: MCU_digital_out with max_duration 0
    // (the IFS's PA5, inverted), and the send side
    #[test]
    fn digital_out() {
        let mp = MessageParser::from_dict(MAINBOARD).unwrap();
        let o = McuDigitalOut::new(0, "PB1", true);
        o.setup_max_duration(0.);
        let g = o.build_config(&ctx(&mp, 0.)).unwrap();
        assert_eq!(
            lines(&g, 17),
            (
                vec!["config_digital_out oid=17 pin=PB1 value=1 default_value=1 max_duration=0".to_string()],
                vec!["update_digital_out oid=17 value=1".to_string()],
                vec![]
            )
        );
        o.set_oid(17);
        let io = Io { freq: 144000000., sent: RefCell::new(Vec::new()) };
        o.set_digital(&io, 0.5, true).unwrap();
        o.set_digital(&io, 1.25, false).unwrap();
        assert_eq!(
            *io.sent.borrow(),
            vec![
                "queue_digital_out oid=17 clock=72000000 on_ticks=0 minclock=0 reqclock=72000000",
                "queue_digital_out oid=17 clock=180000000 on_ticks=1 minclock=72000000 reqclock=180000000"
            ]
        );
        // __init__'s max_duration 2. with start != shutdown
        let o = McuDigitalOut::new(0, "PA2", false);
        o.setup_start_value(true, false);
        assert_eq!(o.build_config(&ctx(&mp, 0.)).err().unwrap().msg, "Pin with max duration must have start value equal to shutdown value");
        o.setup_start_value(false, false);
        assert_eq!(o.build_config(&ctx(&mp, 0.)).unwrap().config[0], "config_digital_out oid={oid} pin=PA2 value=0 default_value=0 max_duration=288000000");
        o.setup_max_duration(15.);
        assert_eq!(o.build_config(&ctx(&mp, 0.)).err().unwrap().msg, "Digital pin max duration too large");
    }

    #[test]
    fn python_int() {
        assert_eq!(py_int(2.9).unwrap(), 2);
        assert_eq!(py_int(-2.9).unwrap(), -2);
        assert_eq!(py_int(f64::INFINITY).err().unwrap().msg, "cannot convert float infinity to integer");
        assert_eq!(py_int(1e19).err().unwrap().kind, kiln_config::ErrorKind::NotPorted);
        assert_eq!(py_ceil(2.1).unwrap(), 3);
    }
}
