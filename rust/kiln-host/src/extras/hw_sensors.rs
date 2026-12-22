//! The I2C and 1-wire temperature sensors (batch hw): htu21d.py (HTU21D,
//! SI7013/20/21, SHT21), sht3x.py, aht10.py (AHT1X/2X/3X), lm75.py,
//! bme280.py (BME280, BMP280, BME680, BMP180, BMP388 by chip id) over
//! bus.py's MCU_I2C (bus.rs `McuI2c`), and ds18b20.py on a Linux MCU.
//!
//! The config reads are kiln-config's (modules/hw.rs `BusSensor`), which
//! calls Hooks::bus_sensor where the Python makes the MCU objects. The
//! I2C sensors sample on reactor timers with blocking reads, as in
//! klippy; DS18B20 reports from the MCU like a thermocouple. A reading
//! goes to the heater, temperature_sensor or temperature_fan that set the
//! sensor up (spi_temperature's Target).

use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::hw::BusSensor;
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;
use kiln_motion::py;
use kiln_reactor::{NEVER, NOW};
use kiln_serial::log;
use kiln_serial::mcu::Mcu;

use super::bus::McuI2c;
use super::pkg_h::SensorRef;
use super::spi_temperature::Target;
use crate::load;
use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::mcu_pins::{Extended, McuIo};
use crate::printer::Host;
use crate::pyval::PyVal;

type PyErr = (&'static str, String);

/// bme280.REPORT_TIME
const BME_REPORT_TIME: f64 = 0.8;
/// ds18b20.DS18_MAX_CONSECUTIVE_ERRORS
const DS18_MAX_CONSECUTIVE_ERRORS: i64 = 4;

/// A Python number kept as int or float (a status value's JSON form)
#[derive(Clone, Copy, Debug)]
enum Num {
    I(i64),
    F(f64),
}

impl Num {
    #[optimize(size)]
    fn f(self) -> f64 {
        match self {
            Num::I(i) => i as f64,
            Num::F(f) => f,
        }
    }
    #[optimize(size)]
    fn py(self) -> PyVal {
        match self {
            Num::I(i) => PyVal::Int(i as i128),
            Num::F(f) => PyVal::Float(f),
        }
    }
}

/// The sensor's mutable state (the Python object's attributes)
struct St {
    temp: f64,
    min_temp: f64,
    max_temp: f64,
    humidity: Num,
    pressure: Num,
    gas: f64,
    t_fine: f64,
    /// bme280: chip_type, max_sample_time, dig, last_gas_time
    chip_type: &'static str,
    max_sample_time: Option<f64>,
    dig: Dig,
    last_gas_time: f64,
    /// aht10: is_calibrated, init_sent
    is_calibrated: bool,
    init_sent: bool,
}

/// bme280's calibration (the dig dict: ints as f64, exact)
#[derive(Default, Clone, Copy)]
struct Dig {
    t: [f64; 4],
    p: [f64; 12],
    h: [f64; 8],
    g: [f64; 4],
    // BMP180
    ac: [f64; 7],
    b1: f64,
    b2: f64,
    mc: f64,
    md: f64,
}

/// An I2C sensor (or DS18B20) at runtime
pub struct BusRt {
    pub cfg: BusSensor,
    pub mcu: usize,
    pub i2c: Option<Rc<McuI2c>>,
    pub ds: Option<Rc<Ds18Obj>>,
    /// the status object's name ("htu21d NAME", ...; None: DS18B20)
    pub object: Option<String>,
    /// setup_callback's target
    pub target: Cell<Option<Target>>,
    st: RefCell<St>,
    timer: RefCell<Option<kiln_reactor::Timer<Host>>>,
}

impl BusRt {
    /// setup_minmax
    #[optimize(size)]
    pub fn setup_minmax(&self, min_temp: f64, max_temp: f64) {
        let mut st = self.st.borrow_mut();
        st.min_temp = min_temp;
        st.max_temp = max_temp;
        if let Some(d) = &self.ds {
            d.minmax.set((min_temp, max_temp));
        }
    }

    /// get_status of the sensor's own object
    #[optimize(size)]
    pub fn get_status(&self) -> PyVal {
        let st = self.st.borrow();
        let temp = ("temperature", PyVal::Float(py::round_ndigits(st.temp, 2)));
        match self.cfg.class {
            "HTU21D" | "AHT1X" | "AHT2X" | "AHT3X" => PyVal::dict(vec![temp, ("humidity", st.humidity.py())]),
            "SHT3X" => PyVal::dict(vec![temp, ("humidity", PyVal::Float(py::round_ndigits(st.humidity.f(), 1)))]),
            "BME280" => {
                let mut v = vec![temp, ("pressure", st.pressure.py())];
                if matches!(st.chip_type, "BME280" | "BME680") {
                    v.push(("humidity", st.humidity.py()));
                }
                if st.chip_type == "BME680" {
                    v.push(("gas", PyVal::Float(st.gas)));
                }
                PyVal::dict(v)
            }
            _ => PyVal::dict(vec![temp]),
        }
    }
}

#[optimize(size)]
fn byte(r: &[u8], i: usize) -> std::result::Result<u8, PyErr> {
    r.get(i).copied().ok_or(("IndexError", "bytearray index out of range".into()))
}

/// `params['response']` of a read that answered None (batch mode)
#[optimize(size)]
fn resp(r: Option<Vec<u8>>) -> std::result::Result<Vec<u8>, PyErr> {
    r.ok_or(("TypeError", "'NoneType' object is not subscriptable".into()))
}

/// htu21d.HTU21D._chekCRC8
#[optimize(size)]
fn htu21d_crc8(mut data: u32) -> u32 {
    for _ in 0..16 {
        if data & 0x8000 != 0 {
            data = (data << 1) ^ 0x13100;
        } else {
            data <<= 1;
        }
    }
    data >> 8
}

/// sht3x.SHT3X._crc8
#[optimize(size)]
fn sht3x_crc8(data: u32) -> u32 {
    let mut crc: u32 = 0xFF;
    for b in [(data >> 8) & 0xFF, data & 0xFF] {
        crc ^= b;
        for _ in 0..8 {
            if crc & 0x80 != 0 {
                crc = (crc << 1) ^ 0x31;
            } else {
                crc <<= 1;
            }
        }
    }
    crc & 0xFF
}

/// htu21d.HTU21D_DEVICES[device][resolution]: (temp, humidity) delays
#[optimize(size)]
fn htu21d_delays(device: &str, resolution: &str) -> (f64, f64) {
    let r = kiln_config::modules::hw::HTU21D_RESOLUTIONS.iter().position(|x| *x == resolution).unwrap_or(2);
    let t: [(f64, f64); 4] = match device {
        "SHT21" => [(0.85, 0.29), (0.43, 0.9), (0.22, 0.4), (0.11, 0.15)],
        "HTU21D" => [(0.50, 0.16), (0.25, 0.5), (0.13, 0.3), (0.12, 0.8)],
        _ => [(0.11, 0.12), (0.7, 0.5), (0.4, 0.4), (0.3, 0.7)],
    };
    t[r]
}

/// htu21d.HTU21D_RESOLUTIONS[resolution]
#[optimize(size)]
fn htu21d_resolution_bits(resolution: &str) -> u8 {
    match resolution {
        "TEMP13_HUM10" => 0b1000_0000,
        "TEMP12_HUM08" => 0b0000_0001,
        "TEMP11_HUM11" => 0b1000_0001,
        _ => 0,
    }
}

#[optimize(size)]
fn twos(val: i64, bits: u32) -> i64 {
    if val & (1 << (bits - 1)) != 0 { val - (1 << bits) } else { val }
}
#[optimize(size)]
fn u16le(b: &[u8], i: usize) -> f64 {
    ((b[i + 1] as i64) << 8 | b[i] as i64) as f64
}
#[optimize(size)]
fn s16le(b: &[u8], i: usize) -> f64 {
    twos((b[i + 1] as i64) << 8 | b[i] as i64, 16) as f64
}
#[optimize(size)]
fn s8(b: u8) -> f64 {
    twos(b as i64, 8) as f64
}
#[optimize(size)]
fn u16be(b: &[u8], i: usize) -> f64 {
    ((b[i] as i64) << 8 | b[i + 1] as i64) as f64
}
#[optimize(size)]
fn s16be(b: &[u8], i: usize) -> f64 {
    twos((b[i] as i64) << 8 | b[i + 1] as i64, 16) as f64
}

/// An I2C write's bytes (msgproto's bytearray(v): ValueError above 255)
#[optimize(size)]
fn bytes_of(v: &[i64]) -> std::result::Result<Vec<u8>, PyErr> {
    v.iter().map(|&x| u8::try_from(x).map_err(|_| ("ValueError", "byte must be in range(0, 256)".to_string()))).collect()
}

// ----------------------------------------------------------------------
// DS18B20 (ds18b20.py)
// ----------------------------------------------------------------------

const DS18_RESULT: &str = "ds18b20_result oid=%c next_clock=%u value=%i fault=%u";

/// DS18B20's MCU object: create_oid() at construction, _build_config's
/// config_ds18b20 and query_ds18b20
pub struct Ds18Obj {
    what: String,
    serial: Vec<u8>,
    report_time: f64,
    pub oid: Cell<Option<u32>>,
    /// setup_minmax's (min_temp, max_temp)
    pub minmax: Cell<(f64, f64)>,
    /// _report_clock
    pub report_clock: Cell<i64>,
}

impl McuObject for Ds18Obj {
    // DS18B20._build_config
    #[optimize(size)]
    fn gen_cmd(&self, mcu: &BuildCtx) -> Result<GenCmd> {
        let sid: String = self.serial.iter().map(|b| format!("{b:02x}")).collect();
        let config = format!("config_ds18b20 oid={{oid}} serial={sid} max_error_count={DS18_MAX_CONSECUTIVE_ERRORS}");
        let query_slot = mcu.query_slot()?;
        let report_clock = mcu.seconds_to_clock(self.report_time)?;
        self.report_clock.set(report_clock);
        let (min_t, max_t) = self.minmax.get();
        // "%d" of min_temp * 1000 (a float: truncated)
        let (min_v, max_v) = (crate::mcu_pins::py_int(min_t * 1000.)?, crate::mcu_pins::py_int(max_t * 1000.)?);
        let mut g = GenCmd::new(&self.what, config, String::new(), false, 0);
        g.restart = Vec::new();
        g.init = vec![format!("query_ds18b20 oid={{oid}} clock={{query_slot}} rest_ticks={report_clock} min_value={min_v} max_value={max_v}")];
        g.query_slot = Some(query_slot);
        Ok(g)
    }
    #[optimize(size)]
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    /// register_serial_response: the format must be in the dictionary
    #[optimize(size)]
    fn connect(&self, mcu: &Arc<Mcu>) -> std::result::Result<(), String> {
        mcu.serial.get_msgparser().lookup_command(DS18_RESULT).map(|_| ()).map_err(|e| e.0)
    }
}

/// DS18B20's ds18b20_result handler (live mode)
struct Ds18Result(usize, Rc<Ds18Obj>);

impl McuObject for Ds18Result {
    #[optimize(size)]
    fn gen_cmd(&self, _mcu: &BuildCtx) -> Result<GenCmd> {
        Ok(GenCmd::none("ds18b20_result"))
    }
    #[optimize(size)]
    fn set_oid(&self, _oid: u32) {}
    #[optimize(size)]
    fn live_responses(self: Rc<Self>, mcu: &Arc<Mcu>) -> Vec<crate::live::mcu::LiveResponse> {
        let Some(oid) = self.1.oid.get() else { return Vec::new() };
        let pre = super::live_m::clock_hook(mcu, "next_clock");
        let m = mcu.clone();
        let (i, obj) = (self.0, self.1.clone());
        let handler: crate::live::mcu::RespFn = Rc::new(move |h: &mut Host, p: &kiln_serial::serialhdl::Params| {
            // DS18B20._handle_ds18b20_response
            let temp = p.int("value").unwrap_or(0) as f64 / 1000.0;
            let fault = p.int("fault").unwrap_or(0);
            if fault != 0 {
                log::info(&format!("ds18b20 reports fault {fault} (temp={})", py::fmt_f(temp, 1)));
                return;
            }
            let next_clock32 = p.int("next_clock").unwrap_or(0) as u32;
            let clock64 = p.ext_clock.map(|c| c as i64).unwrap_or(next_clock32 as i64);
            let io = Extended { io: &*m, clock64 };
            let next_clock = io.clock32_to_clock64(next_clock32);
            let last_read_clock = next_clock - obj.report_clock.get();
            let last_read_time = io.clock_to_print_time(last_read_clock as f64);
            let s = h.pkg_hw.bus_sensors[i].clone();
            h.bus_sensor_callback(&s, last_read_time, temp);
        });
        vec![crate::live::mcu::LiveResponse { name: "ds18b20_result".into(), oid: Some(oid as i64), pre: Some(pre), handler }]
    }
}

// ----------------------------------------------------------------------
// The sensors' __init__ (Hooks::bus_sensor)
// ----------------------------------------------------------------------

/// Hooks::bus_sensor: the sensor class's __init__ after its config reads
#[optimize(size)]
pub fn hook_bus_sensor(p: &mut Printer, config: &ConfigWrapper, s: &BusSensor) -> Result<Option<Object>> {
    let _ = config;
    let i = load::build(p).borrow().x.pkg_hw.bus_sensors.len();
    let (mcu, i2c, ds) = match &s.bus {
        Some(bus) => {
            let mcu = load::mcu_index(p, &bus.chip_name)?;
            let i2c = Rc::new(McuI2c::new(mcu, bus));
            load::register_gen(p, mcu, i2c.clone());
            (mcu, Some(i2c), None)
        }
        None => {
            let mcu = load::mcu_index(p, &s.sensor_mcu)?;
            let ds = Rc::new(Ds18Obj {
                what: format!("{} config_ds18b20", s.name),
                serial: s.serial_no.clone(),
                report_time: s.report_time,
                oid: Cell::new(None),
                minmax: Cell::new((0., 0.)),
                report_clock: Cell::new(0),
            });
            load::register_gen(p, mcu, ds.clone());
            load::register_gen(p, mcu, Rc::new(Ds18Result(i, ds.clone())));
            (mcu, None, Some(ds))
        }
    };
    let object = match s.class {
        "HTU21D" => Some("htu21d"),
        "SHT3X" => Some("sht3x"),
        "AHT1X" | "AHT2X" | "AHT3X" => Some("aht10"),
        "LM75" => Some("lm75"),
        "BME280" => Some("bme280"),
        _ => None,
    }
    .map(|o| format!("{o} {}", s.name));
    let st = St {
        temp: 0.,
        min_temp: 0.,
        max_temp: 0.,
        humidity: Num::F(0.),
        pressure: Num::F(0.),
        gas: 0.,
        t_fine: 0.,
        chip_type: "BMP280",
        max_sample_time: None,
        dig: Dig::default(),
        last_gas_time: 0.,
        is_calibrated: false,
        init_sent: false,
    };
    let rt = Rc::new(BusRt { cfg: s.clone(), mcu, i2c, ds, object, target: Cell::new(None), st: RefCell::new(st), timer: RefCell::new(None) });
    let fileoutput = p.start_args.contains_key("debugoutput");
    if s.class == "BME280" {
        // the BMxx80 log lines of __init__
        let b = &s.bme;
        let p2 = |x: i64| 2f64.powi((x - 1) as i32) as i64;
        log::info(&format!("BMxx80: Oversampling: Temp {}x Humid {}x Pressure {}x", p2(b.os_temp), p2(b.os_hum), p2(b.os_pres)));
        log::info(&format!("BMxx80: IIR: {}x", 2f64.powi(b.iir_filter as i32) as i64 - 1));
    } else if s.bus.is_some() {
        // self.sample_timer = self.reactor.register_timer(self._sample_x)
        let name = match s.class {
            "HTU21D" => "_sample_htu21d",
            "SHT3X" => "_sample_sht3x",
            "LM75" => "_sample_lm75",
            _ => "_sample_aht",
        };
        let t = load::build(p).borrow().reactor.register_timer(&format!("{name} [{}]", s.name), Rc::new(move |h: &mut Host, et| h.bus_sample(i, et)), NEVER);
        *rt.timer.borrow_mut() = Some(t);
    }
    load::build(p).borrow_mut().x.pkg_hw.bus_sensors.push(rt.clone());
    // the class's handle_connect (bme280: not in batch mode)
    if rt.i2c.is_some() && !(s.class == "BME280" && fileoutput) {
        load::on_with(p, "klippy:connect", move |h, _| {
            let s = h.pkg_hw.bus_sensors[i].clone();
            h.bus_handle_connect(&s).map_err(|(ty, m)| kiln_config::Error::internal(ty, m))
        });
    }
    Ok(Some(rt as Object))
}

// ----------------------------------------------------------------------
// The runtime
// ----------------------------------------------------------------------

impl Host {
    #[optimize(size)]
    fn bus_pause(&mut self, delay: f64) {
        let t = self.monotonic() + delay;
        self.pause(t);
    }

    #[optimize(size)]
    fn i2c_write(&mut self, s: &BusRt, data: &[i64], minclock: u64) -> std::result::Result<(), PyErr> {
        let d = bytes_of(data)?;
        s.i2c.as_ref().expect("i2c").i2c_write(self, &d, minclock)
    }

    #[optimize(size)]
    fn i2c_read(&mut self, s: &BusRt, write: &[u8], read_len: u32, retry: bool) -> std::result::Result<Option<Vec<u8>>, PyErr> {
        s.i2c.as_ref().expect("i2c").i2c_read(self, write, read_len, retry)
    }

    /// The sensor's _callback(read_time, temp)
    #[optimize(size)]
    fn bus_sensor_callback(&mut self, s: &BusRt, read_time: f64, temp: f64) {
        match s.target.get() {
            Some(Target::Sensor(r)) => {
                self.pkg_h.sensor_temperature(r, read_time, temp);
                if let SensorRef::Heater(i) = r {
                    self.sync_can_extrude(i);
                }
            }
            Some(Target::Fan(i)) => self.sensor_temperature_callback(i, read_time, temp),
            None => {}
        }
    }

    /// The range check and the callback at the end of a sample; the
    /// next waketime
    #[optimize(size)]
    fn bus_report(&mut self, s: &BusRt, what: &str, report_time: f64) -> f64 {
        let (temp, min_t, max_t) = {
            let st = s.st.borrow();
            (st.temp, st.min_temp, st.max_temp)
        };
        if temp < min_t || temp > max_t {
            self.invoke_shutdown(&format!(
                "{what} temperature {} outside range of {}:{}",
                py::fmt_f(temp, 1),
                py::fmt_f(min_t, 1),
                py::fmt_f(max_t, 1)
            ));
        }
        let measured_time = self.monotonic();
        let print_time = self.pkg_h.estimated_print_time_of(s.mcu, measured_time);
        self.bus_sensor_callback(s, print_time, temp);
        measured_time + report_time
    }

    // the classes' handle_connect: the init, then update_timer(NOW)
    #[optimize(size)]
    fn bus_handle_connect(&mut self, s: &Rc<BusRt>) -> std::result::Result<(), PyErr> {
        match s.cfg.class {
            "HTU21D" => self.htu21d_init(s)?,
            "SHT3X" => self.sht3x_init(s)?,
            "LM75" => {
                // _init_lm75: any exception ignored
                if let Ok(r) = self.i2c_read(s, &[0x07], 1, true).and_then(resp).and_then(|r| byte(&r, 0)) {
                    log::info(&format!("lm75: Chip ID {r:#x}"));
                }
            }
            "BME280" => self.bmxx80_init(s)?,
            _ => self.aht_init(s)?,
        }
        if let Some(t) = s.timer.borrow().clone() {
            self.reactor.update_timer(&t, NOW);
        }
        Ok(())
    }

    /// The sample timer of bus sensor `i`
    #[optimize(size)]
    pub fn bus_sample(&mut self, i: usize, eventtime: f64) -> f64 {
        let s = self.pkg_hw.bus_sensors[i].clone();
        match s.cfg.class {
            "HTU21D" => self.htu21d_sample(&s),
            "SHT3X" => self.sht3x_sample(&s),
            "LM75" => self.lm75_sample(&s),
            "BME280" => {
                let chip = s.st.borrow().chip_type;
                match chip {
                    "BME680" => self.bme680_sample(&s),
                    "BMP180" => self.bmp180_sample(&s),
                    "BMP388" => self.bmp388_sample(&s),
                    _ => self.bme280_sample(&s),
                }
            }
            _ => self.aht_sample(&s),
        }
        .unwrap_or_else(|(ty, m)| {
            // an exception out of a timer (bmp388, bme680's gas read)
            log::exception("Unhandled exception in timer", ty, &m);
            let _ = eventtime;
            NEVER
        })
    }

    // ---- htu21d.py ----

    // HTU21D._init_htu21d
    #[optimize(size)]
    fn htu21d_init(&mut self, s: &BusRt) -> std::result::Result<(), PyErr> {
        self.i2c_write(s, &[0xFE], 0)?;
        self.bus_pause(0.15);
        let r = resp(self.i2c_read(s, &[0xFC, 0xC9], 3, true)?)?;
        let mut rdev = (byte(&r, 0)? as u32) << 8;
        rdev |= byte(&r, 1)? as u32;
        let checksum = byte(&r, 2)? as u32;
        if htu21d_crc8(rdev) != checksum {
            log::warning("htu21d: Reading deviceId !Checksum error!");
        }
        rdev >>= 8;
        let guess = match rdev {
            0x0D => "SI7013",
            0x14 => "SI7020",
            0x15 => "SI7021",
            0x31 | 0x01 => "SHT21",
            0x32 => "HTU21D",
            _ => "Unknown",
        };
        let dev = s.cfg.sensor_type.as_str();
        if guess == dev {
            log::info(&format!("htu21d: Found Device Type {guess}"));
        } else {
            log::warning(&format!("htu21d: Unknown Device ID {rdev:#x} "));
        }
        if dev != guess {
            log::warning(&format!("htu21d: Found device {guess}. Forcing to type {dev} as config."));
        }
        let r = resp(self.i2c_read(s, &[0xE7], 1, true)?)?;
        let mut reg = byte(&r, 0)? & 0x7E;
        reg |= htu21d_resolution_bits(&s.cfg.resolution);
        // i2c_write([WRITE], registerData): the value is the minclock
        self.i2c_write(s, &[0xE6], reg as u64)?;
        log::info(&format!("htu21d: Setting resolution to {} ", s.cfg.resolution));
        Ok(())
    }

    // HTU21D._sample_htu21d
    #[optimize(size)]
    fn htu21d_sample(&mut self, s: &BusRt) -> std::result::Result<f64, PyErr> {
        let dev = s.cfg.sensor_type.clone();
        let delays = htu21d_delays(&dev, &s.cfg.resolution);
        let r: std::result::Result<(), PyErr> = (|| {
            self.i2c_write(s, &[if s.cfg.hold_master { 0xE3 } else { 0xF3 }], 0)?;
            self.bus_pause(delays.0);
            let r = resp(self.i2c_read(s, &[], 3, true)?)?;
            let mut rtemp = (byte(&r, 0)? as u32) << 8;
            rtemp |= byte(&r, 1)? as u32;
            if htu21d_crc8(rtemp) != byte(&r, 2)? as u32 {
                log::warning("htu21d: Checksum error on Temperature reading!");
            } else {
                let t = 0.002681 * rtemp as f64 - 46.85;
                s.st.borrow_mut().temp = t;
                log::debug(&format!("htu21d: Temperature {} ", py::fmt_f(t, 2)));
            }
            self.i2c_write(s, &[if s.cfg.hold_master { 0xE5 } else { 0xF5 }], 0)?;
            self.bus_pause(delays.1);
            let r = resp(self.i2c_read(s, &[], 3, true)?)?;
            let mut rhumid = (byte(&r, 0)? as u32) << 8;
            rhumid |= byte(&r, 1)? as u32;
            if htu21d_crc8(rhumid) != byte(&r, 2)? as u32 {
                log::warning("htu21d: Checksum error on Humidity reading!");
            } else {
                rhumid ^= 0x02;
                let mut h = Num::F(0.001907 * rhumid as f64 - 6.);
                if h.f() < 0. {
                    h = Num::I(0);
                } else if h.f() > 100. {
                    h = Num::I(100);
                }
                let temp = s.st.borrow().temp;
                if (dev == "SHT21" || dev == "HTU21D") && temp > 0. && temp < 80. {
                    log::debug("htu21d: Do temp compensation..");
                }
                s.st.borrow_mut().humidity = h;
                log::debug(&format!("htu21d: Humidity {} ", py::fmt_f(h.f(), 2)));
            }
            Ok(())
        })();
        if let Err((ty, m)) = r {
            log::exception("htu21d: Error reading data", ty, &m);
            let mut st = s.st.borrow_mut();
            st.temp = 0.;
            st.humidity = Num::F(0.);
            return Ok(NEVER);
        }
        Ok(self.bus_report(s, "HTU21D", s.cfg.report_time))
    }

    // ---- sht3x.py ----

    // SHT3X._init_sht3x
    #[optimize(size)]
    fn sht3x_init(&mut self, s: &BusRt) -> std::result::Result<(), PyErr> {
        self.i2c_write(s, &[0x30, 0x93], 0)?;
        self.bus_pause(0.0015);
        self.i2c_write(s, &[0x30, 0xA2], 0)?;
        self.bus_pause(0.0015);
        let r = resp(self.i2c_read(s, &[0xF3, 0x2D], 3, true)?)?;
        let mut status = (byte(&r, 0)? as u32) << 8;
        status |= byte(&r, 1)? as u32;
        if sht3x_crc8(status) != byte(&r, 2)? as u32 {
            log::warning("sht3x: Reading status - checksum error!");
        }
        self.i2c_write(s, &[0x22, 0x36], 0)?;
        self.bus_pause(0.0155);
        Ok(())
    }

    // SHT3X._sample_sht3x
    #[optimize(size)]
    fn sht3x_sample(&mut self, s: &BusRt) -> std::result::Result<f64, PyErr> {
        let r: std::result::Result<(), PyErr> = (|| {
            // the retries on a command error (an I2C read's error is
            // serialhdl's, not caught there: the outer except)
            let r = loop {
                if let Some(r) = self.i2c_read(s, &[0xE0, 0x00], 6, false)? {
                    break r;
                }
            };
            let mut rtemp = (byte(&r, 0)? as u32) << 8;
            rtemp |= byte(&r, 1)? as u32;
            if sht3x_crc8(rtemp) != byte(&r, 2)? as u32 {
                log::warning("sht3x: Checksum error on Temperature reading!");
            } else {
                // -45 + (175 * rtemp / 65535)
                let t = -45. + (175 * rtemp) as f64 / 65535.;
                s.st.borrow_mut().temp = t;
                log::debug(&format!("sht3x: Temperature {} ", py::fmt_f(t, 2)));
            }
            let mut rhumid = (byte(&r, 3)? as u32) << 8;
            rhumid |= byte(&r, 4)? as u32;
            if sht3x_crc8(rhumid) != byte(&r, 5)? as u32 {
                log::warning("sht3x: Checksum error on Humidity reading!");
            } else {
                let h = (100 * rhumid) as f64 / 65535.;
                s.st.borrow_mut().humidity = Num::F(h);
                log::debug(&format!("sht3x: Humidity {} ", py::fmt_f(h, 2)));
            }
            Ok(())
        })();
        if let Err((ty, m)) = r {
            log::exception("sht3x: Error reading data", ty, &m);
            let mut st = s.st.borrow_mut();
            st.temp = 0.;
            st.humidity = Num::F(0.);
            return Ok(NEVER);
        }
        Ok(self.bus_report(s, "sht3x:", s.cfg.report_time))
    }

    // ---- aht10.py ----

    #[optimize(size)]
    fn aht_model(s: &BusRt) -> &'static str {
        match s.cfg.class {
            "AHT2X" => "aht2x",
            "AHT3X" => "aht3x",
            _ => "aht1x",
        }
    }

    // AHTBase._init_sensor (with the subclass's _send_init)
    #[optimize(size)]
    fn aht_init(&mut self, s: &BusRt) -> std::result::Result<(), PyErr> {
        match s.cfg.class {
            "AHT2X" => {
                self.i2c_write(s, &[0xBE, 0x08, 0x00], 0)?;
                self.bus_pause(0.100);
            }
            "AHT3X" => self.bus_pause(0.100),
            _ => {
                self.i2c_write(s, &[0xE1, 0x08, 0x00], 0)?;
                self.bus_pause(0.040);
            }
        }
        s.st.borrow_mut().init_sent = true;
        if self.aht_measure(s) {
            let model = Self::aht_model(s);
            let st = s.st.borrow();
            if !st.is_calibrated {
                log::warning(&format!("{model} {}: not calibrated, possible OTP fault", s.cfg.name));
            }
            log::info(&format!(
                "{model} {}: successfully initialized, initial temp: {}, humidity: {}",
                s.cfg.name,
                py::fmt_f(st.temp, 3),
                py::fmt_f(st.humidity.f(), 3)
            ));
        }
        Ok(())
    }

    // AHTBase._make_measurement
    #[optimize(size)]
    fn aht_measure(&mut self, s: &BusRt) -> bool {
        if !s.st.borrow().init_sent {
            return false;
        }
        let model = Self::aht_model(s);
        let name = s.cfg.name.clone();
        let mut data: Option<Vec<u8>> = None;
        let mut is_busy = true;
        let mut cycles = 0;
        let r: std::result::Result<(), PyErr> = (|| {
            while is_busy {
                if is_busy && cycles > 5 {
                    log::warning(&format!("{model} {name}: device reported busy after 5 cycles, resetting device"));
                    // _soft_reset
                    log::info(&format!("{model} {name}: performing soft reset"));
                    self.i2c_write(s, &[0xBA], 0)?;
                    self.bus_pause(0.020);
                    data = None;
                    break;
                }
                cycles += 1;
                self.i2c_write(s, &[0xAC, 0x33, 0x00], 0)?;
                self.bus_pause(0.110);
                let Some(read) = self.i2c_read(s, &[], 6, true)? else {
                    log::warning(&format!("{model} {name}: received data from i2c_read is None"));
                    continue;
                };
                if read.len() < 6 {
                    log::warning(&format!("{model} {name}: received bytes less than expected: got {}, need 6", read.len()));
                    data = Some(read);
                    continue;
                }
                s.st.borrow_mut().is_calibrated = read[0] & 0x08 != 0;
                is_busy = read[0] & 0x80 != 0;
                data = Some(read);
            }
            Ok(())
        })();
        if let Err((ty, m)) = r {
            log::exception(&format!("{model} {name}: exception encountered reading data: {m}"), ty, &m);
            return false;
        }
        if is_busy {
            return false;
        }
        let d = data.expect("data");
        let temp_raw = ((d[3] as u32 & 0x0F) << 16) | ((d[4] as u32) << 8) | d[5] as u32;
        let temp = ((temp_raw as f64 * 200.0) / 1048576.0) - 50.0;
        let hum_raw = (((d[1] as u64) << 16) | ((d[2] as u64) << 8) | d[3] as u64) >> 4;
        // int(hum_raw * 100 / 1048576)
        let mut hum = ((hum_raw * 100) as f64 / 1048576.) as i64;
        hum = hum.clamp(0, 100);
        let mut st = s.st.borrow_mut();
        st.temp = temp;
        st.humidity = Num::I(hum);
        true
    }

    // AHTBase._sample_aht
    #[optimize(size)]
    fn aht_sample(&mut self, s: &BusRt) -> std::result::Result<f64, PyErr> {
        if !self.aht_measure(s) {
            let mut st = s.st.borrow_mut();
            st.temp = 0.;
            st.humidity = Num::F(0.);
            return Ok(NEVER);
        }
        let model = Self::aht_model(s).to_uppercase();
        Ok(self.bus_report(s, &model, s.cfg.report_time))
    }

    // ---- lm75.py ----

    // LM75._sample_lm75
    #[optimize(size)]
    fn lm75_sample(&mut self, s: &BusRt) -> std::result::Result<f64, PyErr> {
        let r = self.i2c_read(s, &[0x00], 2, true).and_then(resp).and_then(|x| Ok(byte(&x, 0)? as f64 + (byte(&x, 1)? >> 7) as f64 * 0.5));
        match r {
            Ok(t) => s.st.borrow_mut().temp = t,
            Err((ty, m)) => {
                log::exception("lm75: Error reading data", ty, &m);
                s.st.borrow_mut().temp = 0.0;
                return Ok(NEVER);
            }
        }
        Ok(self.bus_report(s, "LM75", s.cfg.report_time))
    }

    // ---- bme280.py ----

    /// read_register(reg, read_len) with the register's address
    #[optimize(size)]
    fn bme_read(&mut self, s: &BusRt, reg: u8, len: u32) -> std::result::Result<Vec<u8>, PyErr> {
        resp(self.i2c_read(s, &[reg], len, true)?)
    }

    /// write_register(reg, data)
    #[optimize(size)]
    fn bme_write(&mut self, s: &BusRt, reg: u8, data: &[i64]) -> std::result::Result<(), PyErr> {
        let mut v = vec![reg as i64];
        v.extend_from_slice(data);
        self.i2c_write(s, &v, 0)
    }

    // BME280._init_bmxx80
    #[optimize(size)]
    fn bmxx80_init(&mut self, s: &Rc<BusRt>) -> std::result::Result<(), PyErr> {
        let b = s.cfg.bme.clone();
        let (os_temp, os_hum, os_pres, iir) = (b.os_temp, b.os_hum, b.os_pres, b.iir_filter & 0x07);
        // read_id() or read_bmp3_id()
        let mut chip_id = byte(&self.bme_read(s, 0xD0, 1)?, 0)?;
        if chip_id == 0 {
            chip_id = byte(&self.bme_read(s, 0x00, 1)?, 0)?;
        }
        let chip = match chip_id {
            0x58 => Some("BMP280"),
            0x60 => Some("BME280"),
            0x61 => Some("BME680"),
            0x55 => Some("BMP180"),
            0x50 => Some("BMP388"),
            _ => None,
        };
        match chip {
            None => log::info(&format!("bme280: Unknown Chip ID received {chip_id:#x}")),
            Some(c) => {
                s.st.borrow_mut().chip_type = c;
                log::info(&format!("bme280: Found Chip {c} at {:#x}", s.i2c.as_ref().unwrap().addr));
            }
        }
        let chip = s.st.borrow().chip_type;
        // Reset chip (BME280_REGS' RESET)
        self.bme_write(s, 0xE0, &[0xB6])?;
        self.bus_pause(0.5);
        // Make sure non-volatile memory has been copied to registers
        if chip != "BMP180" {
            let mut status = byte(&self.bme_read(s, 0xF3, 1)?, 0)?;
            while status & 1 != 0 {
                self.bus_pause(0.01);
                status = byte(&self.bme_read(s, 0xF3, 1)?, 0)?;
            }
        }
        let i = self.pkg_hw.bus_sensors.iter().position(|x| Rc::ptr_eq(x, s)).expect("sensor");
        let timer_name = match chip {
            "BME680" => {
                let m = (1.25 + (2.3 * os_temp as f64) + ((2.3 * os_pres as f64) + 0.575) + ((2.3 * os_hum as f64) + 0.575)) / 1000.;
                s.st.borrow_mut().max_sample_time = Some(m);
                "_sample_bme680"
            }
            "BMP180" => "_sample_bmp180",
            "BMP388" => {
                self.bme_write(s, 0x1B, &[0x01 | 0x02 | 0x30])?;
                self.bme_write(s, 0x1C, &[0])?;
                self.bme_write(s, 0x1D, &[0x02])?;
                self.bme_write(s, 0x19, &[0b100000])?;
                "_sample_bmp388"
            }
            "BME280" => {
                let m = (1.25 + (2.3 * os_temp as f64) + ((2.3 * os_pres as f64) + 0.575) + ((2.3 * os_hum as f64) + 0.575)) / 1000.;
                s.st.borrow_mut().max_sample_time = Some(m);
                "_sample_bme280"
            }
            _ => {
                let m = (1.25 + (2.3 * os_temp as f64) + ((2.3 * os_pres as f64) + 0.575)) / 1000.;
                s.st.borrow_mut().max_sample_time = Some(m);
                "_sample_bme280"
            }
        };
        let t = self.reactor.register_timer(&format!("{timer_name} [{}]", s.cfg.name), Rc::new(move |h: &mut Host, et| h.bus_sample(i, et)), NEVER);
        *s.timer.borrow_mut() = Some(t);
        // Read out and calculate the trimming parameters
        let mut dig = Dig::default();
        match chip {
            "BMP180" => {
                let c = self.bme_read(s, 0xAA, 22)?;
                if c.len() < 22 {
                    return Err(("IndexError", "index out of range".into()));
                }
                for k in 0..3 {
                    dig.ac[k] = s16be(&c, 2 * k);
                }
                for k in 3..6 {
                    dig.ac[k] = u16be(&c, 2 * k);
                }
                dig.b1 = s16be(&c, 12);
                dig.b2 = s16be(&c, 14);
                // MB (unused)
                dig.mc = s16be(&c, 18);
                dig.md = s16be(&c, 20);
            }
            "BMP388" => {
                let c = self.bme_read(s, 0x31, 21)?;
                if c.len() < 21 {
                    return Err(("IndexError", "index out of range".into()));
                }
                dig.t[1] = u16le(&c, 0) / 0.00390625;
                dig.t[2] = u16le(&c, 2) / 1073741824.0;
                dig.t[3] = s8(c[4]) / 281474976710656.0;
                dig.p[1] = (s16le(&c, 5) - 16384.) / 1048576.0;
                dig.p[2] = (s16le(&c, 7) - 16384.) / 536870912.0;
                dig.p[3] = s8(c[9]) / 4294967296.0;
                dig.p[4] = s8(c[10]) / 137438953472.0;
                dig.p[5] = u16le(&c, 11) / 0.125;
                dig.p[6] = u16le(&c, 13) / 64.0;
                dig.p[7] = s8(c[15]) / 256.0;
                dig.p[8] = s8(c[16]) / 32768.0;
                dig.p[9] = s16le(&c, 17) / 281474976710656.0;
                dig.p[10] = s8(c[19]) / 281474976710656.0;
                dig.p[11] = s8(c[20]) / 36893488147419103232.0;
            }
            _ => {
                let c1 = self.bme_read(s, 0x88, 26)?;
                let c2 = self.bme_read(s, 0xE1, 16)?;
                if c1.len() < 26 || c2.len() < 16 {
                    return Err(("IndexError", "index out of range".into()));
                }
                if chip == "BME680" {
                    dig.t[1] = u16le(&c2, 8);
                    dig.t[2] = s16le(&c1, 2);
                    dig.t[3] = s8(c1[4]);
                    dig.p[1] = u16le(&c1, 6);
                    dig.p[2] = s16le(&c1, 8);
                    dig.p[3] = c1[10] as f64;
                    dig.p[4] = s16le(&c1, 12);
                    dig.p[5] = s16le(&c1, 14);
                    dig.p[6] = s8(c1[17]);
                    dig.p[7] = s8(c1[16]);
                    dig.p[8] = s16le(&c1, 20);
                    dig.p[9] = s16le(&c1, 22);
                    dig.p[10] = c1[24] as f64;
                    dig.h[1] = twos(((c2[2] as i64) << 4) | (c2[1] as i64 & 0x0F), 12) as f64;
                    dig.h[2] = twos(((c2[0] as i64) << 4) | ((c2[1] as i64 & 0xF0) >> 4), 12) as f64;
                    dig.h[3] = s8(c2[3]);
                    dig.h[4] = s8(c2[4]);
                    dig.h[5] = s8(c2[5]);
                    dig.h[6] = c2[6] as f64;
                    dig.h[7] = s8(c2[7]);
                    dig.g[1] = s8(c2[12]);
                    dig.g[2] = s16le(&c2, 10);
                    dig.g[3] = s8(c2[13]);
                } else {
                    // read_calibration_data_bmp280
                    dig.t[1] = u16le(&c1, 0);
                    dig.t[2] = s16le(&c1, 2);
                    dig.t[3] = s16le(&c1, 4);
                    dig.p[1] = u16le(&c1, 6);
                    for k in 2..10 {
                        dig.p[k] = s16le(&c1, 2 * (k + 2));
                    }
                    if chip == "BME280" {
                        dig.h[1] = (c1[25] & 0xFF) as f64;
                        dig.h[2] = s16le(&c2, 0);
                        dig.h[3] = (c2[2] & 0xFF) as f64;
                        dig.h[4] = twos(((c2[3] as i64) << 4) | (c2[4] as i64 & 0x0F), 12) as f64;
                        dig.h[5] = twos(((c2[5] as i64) << 4) | ((c2[4] as i64 & 0xF0) >> 4), 12) as f64;
                        dig.h[6] = twos(c2[6] as i64, 8) as f64;
                    }
                }
            }
        }
        s.st.borrow_mut().dig = dig;
        if chip == "BME280" || chip == "BMP280" {
            let max_standby_time = BME_REPORT_TIME - s.st.borrow().max_sample_time.unwrap_or(0.);
            let m = max_standby_time;
            let t_sb: i64 = if chip == "BME280" {
                if m > 1. {
                    5
                } else if m > 0.5 {
                    4
                } else if m > 0.25 {
                    3
                } else if m > 0.125 {
                    2
                } else if m > 0.0625 {
                    1
                } else if m > 0.020 {
                    7
                } else if m > 0.010 {
                    6
                } else {
                    0
                }
            } else if m > 4. {
                7
            } else if m > 2. {
                6
            } else if m > 1. {
                5
            } else if m > 0.5 {
                4
            } else if m > 0.25 {
                3
            } else if m > 0.125 {
                2
            } else if m > 0.0625 {
                1
            } else {
                0
            };
            self.bme_write(s, 0xF5, &[t_sb << 5 | iir << 2])?;
            if chip == "BME280" {
                self.bme_write(s, 0xF2, &[os_hum])?;
            }
            self.bme_write(s, 0xF4, &[os_temp << 5 | os_pres << 2 | 3])?;
        }
        if chip == "BME680" {
            self.bme_write(s, 0x75, &[iir << 2])?;
            self.bme_write(s, 0x72, &[os_hum & 0x07])?;
            let gas_wait_0 = calc_gas_heater_duration(b.gas_heat_duration);
            self.bme_write(s, 0x64, &[gas_wait_0])?;
            let res_heat_0 = self.bme680_heater_resistance(s, b.gas_heat_temp as f64)?;
            self.bme_write(s, 0x5A, &[res_heat_0])?;
            self.bme_write(s, 0x50, &[96])?;
        }
        Ok(())
    }

    // BME280._calc_gas_heater_resistance
    #[optimize(size)]
    fn bme680_heater_resistance(&mut self, s: &BusRt, target_temp: f64) -> std::result::Result<i64, PyErr> {
        let amb_temp = s.st.borrow().temp;
        let h = self.bme_read(s, 0x00, 3)?;
        let res_heat_val = s8(byte(&h, 0)?);
        let res_heat_range = ((byte(&h, 2)? & 0x30) >> 4) as f64;
        let dig = s.st.borrow().dig;
        let var1 = (dig.g[1] / 16.) + 49.;
        let var2 = ((dig.g[2] / 32768.) * 0.0005) + 0.00235;
        let var3 = dig.g[3] / 1024.;
        let var4 = var1 * (1. + (var2 * target_temp));
        let var5 = var4 + (var3 * amb_temp);
        let res_heat = 3.4 * (((var5 * (4. / (4. + res_heat_range))) * (1. / (1. + (res_heat_val * 0.002)))) - 25.);
        Ok(res_heat as i64)
    }

    // BME280._compensate_temp
    #[optimize(size)]
    fn bme_compensate_temp(s: &BusRt, raw: f64) -> f64 {
        let mut st = s.st.borrow_mut();
        let d = st.dig;
        let var1 = (raw / 16384. - (d.t[1] / 1024.)) * d.t[2];
        let var2 = (((raw / 131072.) - (d.t[1] / 8192.)) * ((raw / 131072.) - (d.t[1] / 8192.))) * d.t[3];
        st.t_fine = var1 + var2;
        st.t_fine / 5120.0
    }

    // BME280._compensate_pressure_bme280
    #[optimize(size)]
    fn bme280_compensate_pressure(s: &BusRt, raw: f64) -> f64 {
        let st = s.st.borrow();
        let (d, t_fine) = (st.dig, st.t_fine);
        let mut var1 = t_fine / 2. - 64000.;
        let mut var2 = ((var1 * var1) * d.p[6]) / 32768.;
        var2 += (var1 * d.p[5]) * 2.;
        var2 = var2 / 4. + (d.p[4] * 65536.);
        var1 = (((d.p[3] * var1) * var1) / 524288. + d.p[2] * var1) / 524288.;
        var1 = (1. + var1 / 32768.) * d.p[1];
        if var1 == 0. {
            return 0.;
        }
        let mut pressure = 1048576.0 - raw;
        pressure = ((pressure - var2 / 4096.) * 6250.) / var1;
        var1 = ((d.p[9] * pressure) * pressure) / 2147483648.;
        var2 = (pressure * d.p[8]) / 32768.;
        pressure + ((var1 + var2) + d.p[7]) / 16.
    }

    // BME280._compensate_pressure_bme680
    #[optimize(size)]
    fn bme680_compensate_pressure(s: &BusRt, raw: f64) -> f64 {
        let st = s.st.borrow();
        let (d, t_fine) = (st.dig, st.t_fine);
        let mut var1 = t_fine / 2. - 64000.;
        let mut var2 = ((var1 * var1) * d.p[6]) / 131072.;
        var2 += (var1 * d.p[5]) * 2.;
        var2 = var2 / 4. + (d.p[4] * 65536.);
        var1 = (((d.p[3] * var1) * var1) / 16384. + d.p[2] * var1) / 524288.;
        var1 = (1. + var1 / 32768.) * d.p[1];
        if var1 == 0. {
            return 0.;
        }
        let mut pressure = 1048576.0 - raw;
        pressure = ((pressure - var2 / 4096.) * 6250.) / var1;
        var1 = ((d.p[9] * pressure) * pressure) / 2147483648.;
        var2 = (pressure * d.p[8]) / 32768.;
        let var3 = (((pressure / 256.) * (pressure / 256.)) * (pressure / 256.)) * (d.p[10] / 131072.);
        pressure + (((var1 + var2) + var3) + (d.p[7] * 128.)) / 16.
    }

    // BME280._compensate_humidity_bme280
    #[optimize(size)]
    fn bme280_compensate_humidity(s: &BusRt, raw: f64) -> f64 {
        let st = s.st.borrow();
        let (d, t_fine) = (st.dig, st.t_fine);
        let mut humidity = t_fine - 76800.;
        let h1 = raw - ((d.h[4] * 64.) + ((d.h[5] / 16384.) * humidity));
        let h2 = (d.h[2] / 65536.) * (1. + (((d.h[6] / 67108864.) * humidity) * (1. + ((d.h[3] / 67108864.) * humidity))));
        humidity = h1 * h2;
        humidity *= 1. - ((d.h[1] * humidity) / 524288.);
        py::min2(100., py::max2(0., humidity))
    }

    // BME280._compensate_humidity_bme680
    #[optimize(size)]
    fn bme680_compensate_humidity(s: &BusRt, raw: f64) -> f64 {
        let st = s.st.borrow();
        let (d, tc) = (st.dig, st.temp);
        let var1 = raw - ((d.h[1] * 16.) + ((d.h[3] / 2.) * tc));
        let var2 = var1 * ((d.h[2] / 262144.) * ((1. + ((d.h[4] / 16384.) * tc)) + (((d.h[5] / 1048576.) * tc) * tc)));
        let var3 = d.h[6] / 16384.;
        let var4 = d.h[7] / 2097152.;
        let humidity = var2 + (((var3 + (var4 * tc)) * var2) * var2);
        py::min2(100., py::max2(0., humidity))
    }

    // BME280._sample_bme280
    #[optimize(size)]
    fn bme280_sample(&mut self, s: &BusRt) -> std::result::Result<f64, PyErr> {
        let chip = s.st.borrow().chip_type;
        let len = match chip {
            "BME280" => 8,
            "BMP280" => 6,
            _ => return Ok(NEVER),
        };
        let data = match self.bme_read(s, 0xF7, len) {
            Ok(d) if d.len() >= len as usize => d,
            Ok(_) => return Err(("IndexError", "bytearray index out of range".into())),
            Err((ty, m)) => {
                log::exception("BME280: Error reading data", ty, &m);
                let mut st = s.st.borrow_mut();
                st.temp = 0.;
                st.pressure = Num::F(0.);
                st.humidity = Num::F(0.);
                return Ok(NEVER);
            }
        };
        let temp_raw = ((data[3] as u32) << 12) | ((data[4] as u32) << 4) | (data[5] as u32 >> 4);
        let t = Self::bme_compensate_temp(s, temp_raw as f64);
        s.st.borrow_mut().temp = t;
        let pressure_raw = ((data[0] as u32) << 12) | ((data[1] as u32) << 4) | (data[2] as u32 >> 4);
        let p = Self::bme280_compensate_pressure(s, pressure_raw as f64) / 100.;
        s.st.borrow_mut().pressure = Num::F(p);
        if chip == "BME280" {
            let humid_raw = ((data[6] as u32) << 8) | data[7] as u32;
            let h = Self::bme280_compensate_humidity(s, humid_raw as f64);
            s.st.borrow_mut().humidity = Num::F(h);
        }
        Ok(self.bus_report(s, "BME280", BME_REPORT_TIME))
    }

    // BME280._sample_bme680
    #[optimize(size)]
    fn bme680_sample(&mut self, s: &BusRt) -> std::result::Result<f64, PyErr> {
        let b = s.cfg.bme.clone();
        let mut run_gas = false;
        // Check VOC once a while
        if self.monotonic() - s.st.borrow().last_gas_time > 3. {
            self.bme_write(s, 0x71, &[1 << 4])?;
            run_gas = true;
        }
        // Enable forced measurement
        self.bme_write(s, 0x74, &[b.os_temp << 5 | b.os_pres << 2 | 1])?;
        let max_sample_time = s.st.borrow().max_sample_time.unwrap_or(0.);
        let mut wait = max_sample_time;
        if run_gas {
            wait += b.gas_heat_duration as f64 / 1000.;
        }
        self.bus_pause(wait);
        let r: std::result::Result<Option<(Vec<u8>, [u8; 2])>, PyErr> = (|| {
            let mut status = byte(&self.bme_read(s, 0x1D, 1)?, 0)?;
            while status & (1 << 5) != 0 {
                self.bus_pause(max_sample_time);
                status = byte(&self.bme_read(s, 0x1D, 1)?, 0)?;
            }
            if status & (1 << 7) == 0 {
                return Ok(None);
            }
            let data = self.bme_read(s, 0x1F, 8)?;
            let mut gas = [0u8, 0u8];
            if run_gas {
                let g = self.bme_read(s, 0x2A, 2)?;
                gas = [byte(&g, 0)?, byte(&g, 1)?];
            }
            if data.len() < 8 {
                return Err(("IndexError", "bytearray index out of range".into()));
            }
            Ok(Some((data, gas)))
        })();
        let (data, gas_data) = match r {
            Ok(Some(x)) => x,
            // no new data: monotonic() + REPORT_TIME
            Ok(None) => return Ok(self.monotonic() + BME_REPORT_TIME),
            Err((ty, m)) => {
                log::exception("BME680: Error reading data", ty, &m);
                let mut st = s.st.borrow_mut();
                st.temp = 0.;
                st.pressure = Num::F(0.);
                st.humidity = Num::F(0.);
                st.gas = 0.;
                return Ok(NEVER);
            }
        };
        let temp_raw = ((data[3] as u32) << 12) | ((data[4] as u32) << 4) | (data[5] as u32 >> 4);
        if temp_raw != 0x80000 {
            let t = Self::bme_compensate_temp(s, temp_raw as f64);
            s.st.borrow_mut().temp = t;
        }
        let pressure_raw = ((data[0] as u32) << 12) | ((data[1] as u32) << 4) | (data[2] as u32 >> 4);
        if pressure_raw != 0x80000 {
            let p = Self::bme680_compensate_pressure(s, pressure_raw as f64) / 100.;
            s.st.borrow_mut().pressure = Num::F(p);
        }
        let humid_raw = ((data[6] as u32) << 8) | data[7] as u32;
        let h = Self::bme680_compensate_humidity(s, humid_raw as f64);
        s.st.borrow_mut().humidity = Num::F(h);
        if gas_data[1] & 0x20 == 0x20 {
            if gas_data[1] & 0x10 != 0x10 {
                log::warning("BME680: Gas heater didn't reach target");
            }
            let gas_raw = ((gas_data[0] as u32) << 2) | ((gas_data[1] as u32 & 0xC0) >> 6);
            let gas_range = (gas_data[1] & 0x0F) as usize;
            // _compensate_gas
            let gse = byte(&self.bme_read(s, 0x04, 1)?, 0)? as f64;
            let (c0, c1) = BME680_GAS_CONSTANTS[gas_range];
            let var1 = (1340. + 5. * gse) * c0;
            let gas = (var1 * c1) / ((gas_raw as f64 - 512.) + var1);
            s.st.borrow_mut().gas = gas;
            self.bme_write(s, 0x71, &[0])?;
            let now = self.monotonic();
            s.st.borrow_mut().last_gas_time = now;
        }
        Ok(self.bus_report(s, "BME680", BME_REPORT_TIME))
    }

    // BME280._sample_bmp180
    #[optimize(size)]
    fn bmp180_sample(&mut self, s: &BusRt) -> std::result::Result<f64, PyErr> {
        let os_pres = s.cfg.bme.os_pres;
        self.bme_write(s, 0xF4, &[0x2E])?;
        self.bus_pause(0.01);
        let temp_raw = match self.bme_read(s, 0xF6, 2).and_then(|d| Ok(((byte(&d, 0)? as i64) << 8) | byte(&d, 1)? as i64)) {
            Ok(v) => v,
            Err((ty, m)) => {
                log::exception("BMP180: Error reading temperature", ty, &m);
                let mut st = s.st.borrow_mut();
                st.temp = 0.;
                st.pressure = Num::F(0.);
                return Ok(NEVER);
            }
        };
        self.bme_write(s, 0xF4, &[0x34 | (os_pres << 6)])?;
        self.bus_pause(0.01);
        let pr = self.bme_read(s, 0xF6, 3).and_then(|d| {
            let v = ((byte(&d, 0)? as i64) << 16) | ((byte(&d, 1)? as i64) << 8) | byte(&d, 2)? as i64;
            if !(0..=8).contains(&os_pres) {
                return Err(("ValueError", "negative shift count".into()));
            }
            Ok(v >> (8 - os_pres))
        });
        let pressure_raw = match pr {
            Ok(v) => v,
            Err((ty, m)) => {
                log::exception("BMP180: Error reading pressure", ty, &m);
                let mut st = s.st.borrow_mut();
                st.temp = 0.;
                st.pressure = Num::F(0.);
                return Ok(NEVER);
            }
        };
        // _compensate_temp_bmp180
        let d = s.st.borrow().dig;
        let x1 = ((temp_raw as f64 - d.ac[5]) * d.ac[4]) / 32768.;
        let x2 = (d.mc * 2048.) / (x1 + d.md);
        let b5 = x1 + x2;
        s.st.borrow_mut().t_fine = b5;
        let temp = ((b5 + 8.) / 16.) / 10.;
        s.st.borrow_mut().temp = temp;
        // _compensate_pressure_bmp180
        let b6 = b5 - 4000.;
        let x1 = (d.b2 * ((b6 * b6) / 4096.)) / 2048.;
        let x2 = (d.ac[1] * b6) / 2048.;
        let x3 = x1 + x2;
        let b3 = ((((d.ac[0] * 4. + x3) as i64) << os_pres) + 2) as f64 / 4.;
        let x1 = (d.ac[2] * b6) / 8192.;
        let x2 = (d.b1 * ((b6 * b6) / 4096.)) / 65536.;
        let x3 = ((x1 + x2) + 2.) / 4.;
        let b4 = (d.ac[3] * (x3 + 32768.)) / 32768.;
        let b7 = (pressure_raw as f64 - b3) * (50000i64 >> os_pres) as f64;
        let p = if b7 < 2147483648. { (b7 * 2.) / b4 } else { (b7 / b4) * 2. };
        let x1 = (p / 256.) * (p / 256.);
        let x1 = (x1 * 3038.) / 65536.;
        let x2 = (-7357. * p) / 65536.;
        let p = p + ((x1 + x2) + 3791.) / 16.;
        s.st.borrow_mut().pressure = Num::F(p / 100.);
        Ok(self.bus_report(s, "BMP180", BME_REPORT_TIME))
    }

    // BME280._sample_bmp388 (and _sample_bmp388_temp / _press)
    #[optimize(size)]
    fn bmp388_sample(&mut self, s: &BusRt) -> std::result::Result<f64, PyErr> {
        let status = byte(&self.bme_read(s, 0x03, 1)?, 0)?;
        if status & 0b100000 != 0 {
            let xlsb = byte(&self.bme_read(s, 0x07, 1)?, 0)? as i64;
            let lsb = byte(&self.bme_read(s, 0x08, 1)?, 0)? as i64;
            let msb = byte(&self.bme_read(s, 0x09, 1)?, 0)? as i64;
            let adc_t = ((msb << 16) + (lsb << 8) + xlsb) as f64;
            let d = s.st.borrow().dig;
            let pd1 = adc_t - d.t[1];
            let pd2 = d.t[2] * pd1;
            let mut t_fine = pd2;
            t_fine += (pd1 * pd1) * d.t[3];
            if t_fine < -40.0 {
                t_fine = -40.0;
            }
            if t_fine > 85.0 {
                t_fine = 85.0;
            }
            {
                let mut st = s.st.borrow_mut();
                st.t_fine = t_fine;
                st.temp = t_fine;
            }
            let (temp, min_t, max_t) = {
                let st = s.st.borrow();
                (st.temp, st.min_temp, st.max_temp)
            };
            if temp < min_t || temp > max_t {
                self.invoke_shutdown(&format!(
                    "BME280 temperature {} outside range of {}:{}",
                    py::fmt_f(temp, 1),
                    py::fmt_f(min_t, 1),
                    py::fmt_f(max_t, 1)
                ));
            }
        }
        if status & 0b010000 != 0 {
            let xlsb = byte(&self.bme_read(s, 0x04, 1)?, 0)? as i64;
            let lsb = byte(&self.bme_read(s, 0x05, 1)?, 0)? as i64;
            let msb = byte(&self.bme_read(s, 0x06, 1)?, 0)? as i64;
            let adc_p_int = (msb << 16) + (lsb << 8) + xlsb;
            let adc_p = adc_p_int as f64;
            let (d, t) = {
                let st = s.st.borrow();
                (st.dig, st.t_fine)
            };
            let pd1 = d.p[6] * t;
            let pd2 = d.p[7] * (t * t);
            let pd3 = d.p[8] * ((t * t) * t);
            let po1 = d.p[5] + ((pd1 + pd2) + pd3);
            let pd1 = d.p[2] * t;
            let pd2 = d.p[3] * (t * t);
            let pd3 = d.p[4] * ((t * t) * t);
            let po2 = adc_p * (((d.p[1] + pd1) + pd2) + pd3);
            // adc_P * adc_P (an int: exact), adc_P ** 3 (up to 72 bits,
            // rounded once to a float as Python's int * float)
            let pd1 = (adc_p_int * adc_p_int) as f64;
            let pd2 = d.p[9] + (d.p[10] * t);
            let pd3 = pd1 * pd2;
            let cube = (adc_p_int as i128 * adc_p_int as i128 * adc_p_int as i128) as f64;
            let pd4 = pd3 + cube * d.p[11];
            let comp = (po1 + po2) + pd4;
            let comp = if comp < 30000. {
                30000.
            } else if comp > 125000. {
                125000.
            } else {
                comp
            };
            s.st.borrow_mut().pressure = Num::F(comp / 100.0);
        }
        let measured_time = self.monotonic();
        let print_time = self.pkg_h.estimated_print_time_of(s.mcu, measured_time);
        let temp = s.st.borrow().temp;
        self.bus_sensor_callback(s, print_time, temp);
        Ok(measured_time + BME_REPORT_TIME)
    }
}

/// bme280.BME680_GAS_CONSTANTS
const BME680_GAS_CONSTANTS: [(f64, f64); 16] = [
    (1., 8000000.),
    (1., 4000000.),
    (1., 2000000.),
    (1., 1000000.),
    (1., 499500.4995),
    (0.99, 248262.1648),
    (1., 125000.),
    (0.992, 63004.03226),
    (1., 31281.28128),
    (1., 15625.),
    (0.998, 7812.5),
    (0.995, 3906.25),
    (1., 1953.125),
    (0.99, 976.5625),
    (1., 488.28125),
    (1., 244.140625),
];

// BME280._calc_gas_heater_duration
#[optimize(size)]
fn calc_gas_heater_duration(mut duration_ms: i64) -> i64 {
    if duration_ms >= 4032 {
        return 0xff;
    }
    let mut factor = 0;
    while duration_ms > 0x3F {
        duration_ms = duration_ms.div_euclid(4);
        factor += 1;
    }
    duration_ms + factor * 64
}

#[cfg(test)]
mod tests {
    use super::*;

    // CRCs and the heater duration against the Python functions
    #[test]
    #[optimize(size)]
    fn crcs_like_python() {
        // htu21d._chekCRC8(0x6E2C) and sht3x._crc8(0xBEEF) (the
        // datasheet's example: 0x92)
        assert_eq!(sht3x_crc8(0xBEEF), 0x92);
        assert_eq!(htu21d_crc8(0x683A), 0x7C);
        assert_eq!(calc_gas_heater_duration(150), 101);
        assert_eq!(calc_gas_heater_duration(4032), 0xff);
        assert_eq!(calc_gas_heater_duration(63), 63);
    }
}
