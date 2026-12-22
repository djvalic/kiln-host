//! spi_temperature.py at runtime (stage 17): SensorBase's MCU objects
//! (bus.py's MCU_SPI with the chip's config_cmd, the thermocouple oid with
//! config_thermocouple and query_thermocouple), its thermocouple_result
//! handler, and the chips' calc_temp and handle_fault: MAX6675, MAX31855,
//! MAX31856, MAX31865 (the RTD's Callendar-Van Dusen solve).
//!
//! The config reads and calc_adc are the shape's (kiln-config
//! modules/heaters.rs `spi_temperature`, `SpiParams`), which calls
//! Hooks::spi_sensor where SensorBase.__init__ makes the MCU objects.
//! Batch mode: no report arrives. Live mode: each report goes to the
//! heater's or the sensor's temperature callback (SensorRef, set by the
//! heater or temperature_sensor that set the sensor up).

use std::cell::Cell;
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::heaters::{SpiParams, CVD_A, CVD_B};
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;
use kiln_serial::mcu::Mcu;

use super::bus::McuSpi;
use super::pkg_h::SensorRef;
use crate::load;
use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::mcu_pins::{Extended, McuIo};
use crate::printer::Host;

/// spi_temperature.REPORT_TIME, MAX_INVALID_COUNT
pub const REPORT_TIME: f64 = 0.300;
pub const MAX_INVALID_COUNT: i64 = 3;

const RESULT_FMT: &str = "thermocouple_result oid=%c next_clock=%u value=%u fault=%c";

/// Where a sensor's readings go (SensorBase._callback)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Target {
    /// a heater, or a temperature_sensor (package H's SensorRef)
    Sensor(SensorRef),
    /// a temperature_fan's sensor (package H's sensors index): the fan's
    /// control runs
    Fan(usize),
}

/// The thermocouple's own MCU object: create_oid() at construction, its
/// _build_config's config_thermocouple and query_thermocouple
pub struct ThermoObj {
    what: String,
    chip: &'static str,
    pub oid: Cell<Option<u32>>,
    /// setup_minmax's min_sample_value, max_sample_value
    pub minmax: Cell<(i64, i64)>,
    /// _report_clock (set at _build_config)
    pub report_clock: Cell<i64>,
}

impl McuObject for ThermoObj {
    // SensorBase._build_config
    fn gen_cmd(&self, mcu: &BuildCtx) -> Result<GenCmd> {
        let config = format!("config_thermocouple oid={{oid}} spi_oid={{prev_oid}} thermocouple_type={}", self.chip);
        let query_slot = mcu.query_slot()?;
        let report_clock = mcu.seconds_to_clock(REPORT_TIME)?;
        self.report_clock.set(report_clock);
        let (min_v, max_v) = self.minmax.get();
        let mut g = GenCmd::new(&self.what, config, String::new(), false, 0);
        g.restart = Vec::new();
        g.init = vec![format!(
            "query_thermocouple oid={{oid}} clock={{query_slot}} rest_ticks={report_clock} min_value={min_v} max_value={max_v} max_invalid_count={MAX_INVALID_COUNT}"
        )];
        g.query_slot = Some(query_slot);
        Ok(g)
    }
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    /// mcu.register_serial_response: the format must be in the dictionary
    fn connect(&self, mcu: &Arc<Mcu>) -> std::result::Result<(), String> {
        mcu.serial.get_msgparser().lookup_command(RESULT_FMT).map(|_| ()).map_err(|e| e.0)
    }
}

/// A SensorBase subclass: the chip, its bus and its thermocouple object
pub struct SpiSensor {
    pub params: SpiParams,
    pub mcu: usize,
    pub spi: Rc<McuSpi>,
    pub obj: Rc<ThermoObj>,
    /// SensorBase._callback
    pub target: Cell<Option<Target>>,
}

/// A thermocouple_result response's handler (live mode)
struct ResultObj(Rc<SpiSensor>);

impl McuObject for ResultObj {
    fn gen_cmd(&self, _mcu: &BuildCtx) -> Result<GenCmd> {
        Ok(GenCmd::none("thermocouple_result"))
    }
    fn set_oid(&self, _oid: u32) {}
    /// Live mode: thermocouple_result (oid) to the reactor, next_clock
    /// extended at receive time (as the ADC's)
    fn live_responses(self: Rc<Self>, mcu: &Arc<Mcu>) -> Vec<crate::live::mcu::LiveResponse> {
        let Some(oid) = self.0.obj.oid.get() else { return Vec::new() };
        let cs = Arc::downgrade(&mcu.clocksync);
        let pre: kiln_serial::serialhdl::PreHook = Arc::new(move |p: &mut kiln_serial::serialhdl::Params| {
            if let Some(cs) = cs.upgrade() {
                p.ext_clock = p.int("next_clock").map(|c| cs.clock32_to_clock64(c as u32));
            }
        });
        let m = mcu.clone();
        let me = self.0.clone();
        let handler: crate::live::mcu::RespFn = Rc::new(move |h: &mut Host, p: &kiln_serial::serialhdl::Params| {
            me.handle_spi_response(h, &m, p);
        });
        vec![crate::live::mcu::LiveResponse { name: "thermocouple_result".into(), oid: Some(oid as i64), pre: Some(pre), handler }]
    }
}

impl SpiSensor {
    // SensorBase.setup_minmax
    pub fn setup_minmax(&self, min_temp: f64, max_temp: f64) -> Result<()> {
        let a = self.params.calc_adc(min_temp)?;
        let b = self.params.calc_adc(max_temp)?;
        self.obj.minmax.set((a.min(b), a.max(b)));
        Ok(())
    }

    /// The chip's calc_temp(adc); Err: Python's exception text
    pub fn calc_temp(&self, adc: i64) -> std::result::Result<f64, (&'static str, String)> {
        // the thermocouples' sign fix: (scale, sign bit, mask, mult)
        let tc = |scale: u32, sign: i64, mask: i64, mult: f64| {
            let mut adc = adc >> scale;
            // Fix sign bit:
            if adc & sign != 0 {
                adc = ((adc & mask) + 1) * -1;
            }
            mult * adc as f64
        };
        Ok(match self.params.chip {
            // MAX31856.calc_temp
            "MAX31856" => tc(5, 0x40000, 0x3FFFF, 0.0078125),
            // MAX31855.calc_temp
            "MAX31855" => tc(18, 0x2000, 0x1FFF, 0.25),
            // MAX6675.calc_temp
            "MAX6675" => tc(3, 0x2000, 0x1FFF, 0.25),
            // MAX31865.calc_temp
            _ => {
                let adc = adc >> 1; // remove fault bit
                let r_div_nominal = adc as f64 * self.params.adc_to_resist_div_nominal;
                // CVD_A**2 (float ** 2: the same bits as CVD_A * CVD_A)
                let x = CVD_A * CVD_A - 4. * CVD_B * (1. - r_div_nominal);
                if x < 0. {
                    return Err(("ValueError", format!("expected a nonnegative input, got {}", kiln_motion::py::repr(x))));
                }
                let discriminant = x.sqrt();
                (-CVD_A + discriminant) / (2. * CVD_B)
            }
        })
    }

    /// The chip's handle_fault: its report_fault texts (logging.warning)
    pub fn fault_texts(&self, fault: i64) -> Vec<&'static str> {
        let mut out = Vec::new();
        let mut f = |bit: i64, msg: &'static str| {
            if fault & bit != 0 {
                out.push(msg);
            }
        };
        match self.params.chip {
            // MAX31856.handle_fault
            "MAX31856" => {
                f(0x80, "Max31856: Cold Junction Range Fault");
                f(0x40, "Max31856: Thermocouple Range Fault");
                f(0x20, "Max31856: Cold Junction High Fault");
                f(0x10, "Max31856: Cold Junction Low Fault");
                f(0x08, "Max31856: Thermocouple High Fault");
                f(0x04, "Max31856: Thermocouple Low Fault");
                f(0x02, "Max31856: Over/Under Voltage Fault");
                f(0x01, "Max31856: Thermocouple Open Fault");
            }
            // MAX31855.handle_fault
            "MAX31855" => {
                f(0x1, "MAX31855 : Open Circuit");
                f(0x2, "MAX31855 : Short to GND");
                f(0x4, "MAX31855 : Short to Vcc");
            }
            // MAX6675.handle_fault
            "MAX6675" => {
                f(0x02, "Max6675 : Device ID error");
                f(0x04, "Max6675 : Thermocouple Open Fault");
            }
            // MAX31865.handle_fault
            _ => {
                f(0x80, "Max31865 RTD input is disconnected");
                f(0x40, "Max31865 RTD input is shorted");
                f(0x20, "Max31865 VREF- is greater than 0.85 * VBIAS, FORCE- open");
                f(0x10, "Max31865 VREF- is less than 0.85 * VBIAS, FORCE- open");
                f(0x08, "Max31865 VRTD- is less than 0.85 * VBIAS, FORCE- open");
                f(0x04, "Max31865 Overvoltage or undervoltage fault");
                if fault & 0xfc == 0 {
                    out.push("Max31865 Unspecified error");
                }
            }
        }
        out
    }

    // SensorBase._handle_spi_response
    fn handle_spi_response(&self, h: &mut Host, m: &Arc<Mcu>, p: &kiln_serial::serialhdl::Params) {
        let fault = p.int("fault").unwrap_or(0);
        let value = p.int("value").unwrap_or(0);
        if fault != 0 {
            // self.handle_fault(params['value'], params['fault'])
            for msg in self.fault_texts(fault) {
                h.pkg_h.log("WARNING", msg);
            }
            if self.params.chip == "MAX31865"
                && let Some(c) = &self.params.config_cmd
            {
                // Attempt to clear the fault: self.spi.spi_send(self.config_reg)
                self.spi.spi_send(m, c, 0, 0);
            }
            return;
        }
        let temp = match self.calc_temp(value) {
            Ok(t) => t,
            Err((pytype, msg)) => {
                kiln_serial::log::exception(&format!("{}Exception in serial callback", m.serial.warn_prefix), pytype, &msg);
                return;
            }
        };
        let next_clock32 = p.int("next_clock").unwrap_or(0) as u32;
        let clock64 = p.ext_clock.map(|c| c as i64).unwrap_or(next_clock32 as i64);
        let io = Extended { io: &**m, clock64 };
        let next_clock = io.clock32_to_clock64(next_clock32);
        let last_read_clock = next_clock - self.obj.report_clock.get();
        let last_read_time = io.clock_to_print_time(last_read_clock as f64);
        // self._callback(last_read_time, temp)
        match self.target.get() {
            Some(Target::Sensor(s)) => {
                h.pkg_h.sensor_temperature(s, last_read_time, temp);
                if let SensorRef::Heater(i) = s {
                    h.sync_can_extrude(i);
                }
            }
            Some(Target::Fan(i)) => h.sensor_temperature_callback(i, last_read_time, temp),
            None => {}
        }
    }
}

/// Hooks::spi_sensor: SensorBase.__init__'s MCU objects, made where the
/// Python makes them (after MCU_SPI_from_config: the MCU_SPI's oid and
/// config_spi, the config_cmd as an init command, then the thermocouple's
/// oid and config callback)
pub fn hook_spi_sensor(p: &mut Printer, config: &ConfigWrapper, sp: &SpiParams) -> Result<Option<Object>> {
    let mcu = load::mcu_index(p, &sp.bus.chip_name)?;
    let spi = Rc::new(McuSpi::new(mcu, &sp.bus, sp.spi_mode, false));
    if let Some(c) = &sp.config_cmd {
        // self.spi.spi_send(config_cmd) before the MCU's config: an init
        // command (bus.py MCU_SPI.spi_send)
        spi.init_sends.borrow_mut().push(c.clone());
    }
    load::register_gen(p, mcu, spi.clone());
    let obj = Rc::new(ThermoObj {
        what: format!("{} config_thermocouple", config.get_name()),
        chip: sp.chip,
        oid: Cell::new(None),
        minmax: Cell::new((0, 0)),
        report_clock: Cell::new(0),
    });
    load::register_gen(p, mcu, obj.clone());
    let s = Rc::new(SpiSensor { params: sp.clone(), mcu, spi, obj, target: Cell::new(None) });
    // the response handler (no config command of its own)
    load::register_gen(p, mcu, Rc::new(ResultObj(s.clone())));
    Ok(Some(s as Object))
}

impl super::pkg_h::State {
    /// A temperature for a heater's or a temperature_sensor's callback
    /// (an exception is logged, as a serial callback's)
    pub fn sensor_temperature(&mut self, s: SensorRef, read_time: f64, temp: f64) {
        let r = match s {
            SensorRef::Heater(i) => (|| {
                let mcu = self.heaters[i].out.mcu_pwm.mcu;
                let io = self.ios.get(mcu).cloned().flatten().ok_or("kiln-host: the heater's MCU is not connected")?;
                let trace = self.trace.clone();
                self.heaters[i].temperature_callback(&*io, trace.as_deref(), read_time, temp).map_err(super::heaters::callback_error)
            })(),
            SensorRef::Generic(i) => {
                if let Some(n) = self.sensors[i].temperature_callback(read_time, temp)
                    && let Some(r) = &self.live_reactor
                {
                    super::pkg_h::kick_next(r, i, n);
                }
                Ok(())
            }
        };
        if let Err(e) = r {
            self.log("ERROR", &format!("Exception in serial callback: {e}"));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kiln_config::modules::probe::BusConfig;

    fn sensor(chip: &'static str, nominal: f64, reference: f64) -> SpiSensor {
        let bus = BusConfig { chip_name: "EBB42".into(), pin: Some("PA4".into()), speed: 4000000, bus: Some("spi1".into()), sw_pins: None, addr: None };
        let params = SpiParams {
            chip,
            spi_mode: 1,
            bus: bus.clone(),
            config_cmd: None,
            adc_to_resist_div_nominal: reference / 32768. / nominal,
        };
        let obj = Rc::new(ThermoObj { what: String::new(), chip, oid: Cell::new(None), minmax: Cell::new((0, 0)), report_clock: Cell::new(0) });
        SpiSensor { params, mcu: 0, spi: Rc::new(McuSpi::new(0, &bus, 1, false)), obj, target: Cell::new(None) }
    }

    fn f(hex: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(hex, 16).unwrap())
    }

    // values printed by CPython 3.14 with the pinned spi_temperature.py
    // (float.hex of calc_temp, setup_minmax's ints)
    #[test]
    fn calc_like_python() {
        // issue #109: PT1000 on a 4300 ohm reference
        let s = sensor("MAX31865", 1000., 4300.);
        s.setup_minmax(0., 80.).unwrap();
        assert_eq!(s.obj.minmax.get(), (15240, 19950));
        assert_eq!(s.calc_temp(16000).unwrap().to_bits(), f(PY_31865_16000).to_bits());
        assert_eq!(s.calc_temp(19000).unwrap().to_bits(), f(PY_31865_19000).to_bits());
        let s = sensor("MAX31855", 0., 0.);
        s.setup_minmax(-10., 90.).unwrap();
        assert_eq!(s.obj.minmax.get(), (0, 94371840));
        assert_eq!(s.calc_temp(0x0190_0000).unwrap(), 25.);
        // negative: sign bit 0x2000 after the shift
        assert_eq!(s.calc_temp(0xFFFC_0000u32 as i64).unwrap(), -2048.);
        let s = sensor("MAX6675", 0., 0.);
        assert_eq!(s.calc_temp(0x0320).unwrap(), 25.);
        let s = sensor("MAX31856", 0., 0.);
        s.setup_minmax(0., 70.).unwrap();
        assert_eq!(s.obj.minmax.get(), (0, 286720));
        assert_eq!(s.calc_temp(0x0001_9000).unwrap(), 25.);
        assert_eq!(s.calc_temp(0x0080_0020).unwrap(), -0.015625);
    }

    // MAX31865 calc_temp and calc_adc against CPython 3.14 with the pinned
    // spi_temperature.py (the RTD's sqrt solve, bit for bit: the live
    // replay's trace shows temperatures to 0.01 and PWM in ticks only)
    #[test]
    fn rtd_table_like_python() {
        const TEMPS: &[(f64, f64, i64, &str)] = &[
            (1000.0, 4300.0, 2, "c06eda8d26dfaf6d"),
            (1000.0, 4300.0, 15240, "bf8ffbaf27b8084b"),
            (1000.0, 4300.0, 16000, "402988e8764c91ec"),
            (1000.0, 4300.0, 16731, "4039177503576572"),
            (1000.0, 4300.0, 17777, "40456a3c81690300"),
            (1000.0, 4300.0, 19000, "404fda8610098e7d"),
            (1000.0, 4300.0, 19950, "4054001effac6d32"),
            (1000.0, 4300.0, 23456, "40619b15a0ef0b15"),
            (1000.0, 4300.0, 30000, "4070194725ebc87a"),
            (1000.0, 4300.0, 65534, "408ee6563e14aef1"),
            (100.0, 430.0, 2, "c06eda8d26dfaf6d"),
            (100.0, 430.0, 15240, "bf8ffbaf27b8084b"),
            (100.0, 430.0, 16000, "402988e8764c91ec"),
            (100.0, 430.0, 16731, "4039177503576572"),
            (100.0, 430.0, 17777, "40456a3c81690300"),
            (100.0, 430.0, 19000, "404fda8610098e7d"),
            (100.0, 430.0, 19950, "4054001effac6d32"),
            (100.0, 430.0, 23456, "40619b15a0ef0b15"),
            (100.0, 430.0, 30000, "4070194725ebc87a"),
            (100.0, 430.0, 65534, "408ee6563e14aef1"),
            (100.0, 400.0, 2, "c06eda9f098238a2"),
            (100.0, 400.0, 15240, "c031d196e301ff51"),
            (100.0, 400.0, 16000, "c017f758754bbbcf"),
            (100.0, 400.0, 16731, "4015a1856324e57a"),
            (100.0, 400.0, 17777, "4035cf1231df9c53"),
            (100.0, 400.0, 19000, "40448d35ae987567"),
            (100.0, 400.0, 19950, "404c13e6e5c0602d"),
            (100.0, 400.0, 23456, "405c1390a99d78f9"),
            (100.0, 400.0, 30000, "406b78d115deebfa"),
            (100.0, 400.0, 65534, "408b958fae7b3a1e"),
        ];
        for &(nom, refr, adc, bits) in TEMPS {
            let s = sensor("MAX31865", nom, refr);
            assert_eq!(s.calc_temp(adc).unwrap().to_bits(), f(bits).to_bits(), "{nom} {refr} {adc}");
        }
        const ADCS: &[(f64, f64, f64, i64)] = &[
            (1000.0, 4300.0, -273.15, 0),
            (1000.0, 4300.0, -20.0, 14046),
            (1000.0, 4300.0, 0.0, 15240),
            (1000.0, 4300.0, 25.5, 16754),
            (1000.0, 4300.0, 80.0, 19950),
            (1000.0, 4300.0, 300.0, 32318),
            (1000.0, 4300.0, 1768.3, 65534),
            (1000.0, 4300.0, 2000.0, 65534),
            (100.0, 430.0, -273.15, 0),
            (100.0, 430.0, -20.0, 14046),
            (100.0, 430.0, 0.0, 15240),
            (100.0, 430.0, 25.5, 16754),
            (100.0, 430.0, 80.0, 19950),
            (100.0, 430.0, 300.0, 32318),
            (100.0, 430.0, 1768.3, 65534),
            (100.0, 430.0, 2000.0, 65534),
            (100.0, 400.0, -273.15, 0),
            (100.0, 400.0, -20.0, 15100),
            (100.0, 400.0, 0.0, 16384),
            (100.0, 400.0, 25.5, 18010),
            (100.0, 400.0, 80.0, 21446),
            (100.0, 400.0, 300.0, 34742),
            (100.0, 400.0, 1768.3, 65534),
            (100.0, 400.0, 2000.0, 65534),
        ];
        for &(nom, refr, t, adc) in ADCS {
            let s = sensor("MAX31865", nom, refr);
            assert_eq!(s.params.calc_adc(t).unwrap(), adc, "{nom} {refr} {t}");
        }
    }

    #[test]
    fn faults() {
        let s = sensor("MAX31865", 1000., 4300.);
        assert_eq!(s.fault_texts(0x01), vec!["Max31865 Unspecified error"]);
        assert_eq!(s.fault_texts(0x84), vec!["Max31865 RTD input is disconnected", "Max31865 Overvoltage or undervoltage fault"]);
        let s = sensor("MAX6675", 0., 0.);
        assert_eq!(s.fault_texts(0x06), vec!["Max6675 : Device ID error", "Max6675 : Thermocouple Open Fault"]);
        assert!(s.fault_texts(0x01).is_empty());
    }

    const PY_31865_16000: &str = "402988e8764c91ec";
    const PY_31865_19000: &str = "404fda8610098e7d";
}
