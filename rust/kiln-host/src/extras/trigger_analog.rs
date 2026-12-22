//! Batch hw: extras/trigger_analog.py, MCU_trigger_analog and
//! MCU_SosFilter with the filter helpers they use (to_fixed_32,
//! calc_frac_bits, the pre-generated 'lowpass' 400/25 order 4 sections).
//! The sensor is probe_eddy_current's ldc1612 (eddy.rs). MCU_trigger_analog
//! is a homing endstop (`Endstop::Analog`): home_start sends the filter
//! and trigger set-up and trigger_analog_home, home_wait clears it and
//! reads the trigger time from trigger_analog_state. Live mode only: in
//! batch mode the probe refuses before a homing move.

use std::cell::{Cell, OnceCell, RefCell};
use std::rc::Rc;
use std::sync::Arc;

use kiln_proto::message::{MessageFormat, Value};
use kiln_serial::mcu::Mcu;

use crate::endstop::{Completion, TriggerDispatch, REASON_COMMS_TIMEOUT, REASON_ENDSTOP_HIT};
use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::printer::Host;

/// MCU_trigger_analog.MONITOR_MAX, REASON_TRIGGER_ANALOG
const MONITOR_MAX: i64 = 3;
const REASON_TRIGGER_ANALOG: i64 = REASON_COMMS_TIMEOUT + 1;

/// trigger_analog.MAX_INT32, MIN_INT32
const MAX_INT32: i64 = (1 << 31) - 1;
const MIN_INT32: i64 = -(1 << 31);

// trigger_analog.to_fixed_32: Err on OverflowError
#[optimize(size)]
pub fn to_fixed_32(value: f64, frac_bits: i64) -> Result<i64, String> {
    // round(): half to even
    let fixed_val = (value * (1i64 << frac_bits) as f64).round_ties_even() as i64;
    if !(MIN_INT32..=MAX_INT32).contains(&fixed_val) {
        return Err(format!("Fixed point Q{}.{} overflow", 31 - frac_bits, frac_bits));
    }
    Ok(fixed_val)
}

/// int.bit_length()
#[optimize(size)]
fn bit_length(v: i64) -> i64 {
    64 - v.unsigned_abs().leading_zeros() as i64
}

// trigger_analog.calc_frac_bits
#[optimize(size)]
pub fn calc_frac_bits(values: &[f64]) -> i64 {
    if values.iter().all(|&v| v == v.trunc()) {
        return 0;
    }
    let mv = kiln_motion::py::max_of(&values.iter().map(|v| v.abs()).collect::<Vec<_>>());
    let frac_bits = 31 - bit_length(mv.trunc() as i64);
    if frac_bits <= 0 {
        return 0;
    }
    if values.iter().any(|&v| to_fixed_32(v, frac_bits).is_err()) {
        // Handle rare case where rounding causes an overflow
        return frac_bits - 1;
    }
    frac_bits
}

/// trigger_analog.GeneratedSOS[('lowpass', 400.0/25.0, 4)]
pub const LOWPASS_400_25_4: [[f64; 6]; 2] = [
    [0.0009334986129548442, 0.0018669972259096883, 0.0009334986129548442, 1.0, -1.3651172372392975, 0.4775922500725171],
    [1.0, 2.0, 1.0, 1.0, -1.6117270964574348, 0.7445208382054344],
];

/// DigitalFilter: the sections of the design (probe_eddy_current's tap:
/// add_lowpass(25.0, 4) at 400 sps, add_derivative)
#[optimize(size)]
pub fn eddy_tap_design() -> Vec<[f64; 6]> {
    let mut d = LOWPASS_400_25_4.to_vec();
    d.push([1., -1., 0., 1., 0., 0.]);
    d
}

/// MCU_SosFilter's state
pub struct SosFilter {
    pub max_sections: i64,
    pub oid: Cell<Option<u32>>,
    /// set_filter_design (None: no design)
    pub design: RefCell<Option<Vec<[f64; 6]>>>,
    coeff_frac_bits: Cell<i64>,
    last_calc_frac_bits: RefCell<Option<Vec<f64>>>,
    start_value: Cell<f64>,
    offset: Cell<i64>,
    scale: Cell<f64>,
    auto_offset: Cell<bool>,
    last_sent_coeffs: RefCell<Vec<Option<[i64; 7]>>>,
    last_sent_offset_scale: RefCell<Option<[i64; 5]>>,
}

impl SosFilter {
    // MCU_SosFilter.__init__
    #[optimize(size)]
    pub fn new(max_sections: i64) -> SosFilter {
        SosFilter {
            max_sections,
            oid: Cell::new(None),
            design: RefCell::new(None),
            coeff_frac_bits: Cell::new(0),
            last_calc_frac_bits: RefCell::new(None),
            start_value: Cell::new(0.),
            offset: Cell::new(0),
            scale: Cell::new(1.),
            auto_offset: Cell::new(false),
            last_sent_coeffs: RefCell::new(vec![None; max_sections as usize]),
            last_sent_offset_scale: RefCell::new(None),
        }
    }

    // MCU_SosFilter.set_offset_scale
    #[optimize(size)]
    pub fn set_offset_scale(&self, offset: i64, scale: f64, auto_offset: bool) {
        self.offset.set(offset);
        self.scale.set(scale);
        self.auto_offset.set(auto_offset);
    }

    // MCU_SosFilter._calc_coeff_frac_bits
    #[optimize(size)]
    fn calc_coeff_frac_bits(&self, filter_sections: &[[f64; 6]]) {
        let coeffs: Vec<f64> = filter_sections.iter().flatten().copied().collect();
        if filter_sections.is_empty() || self.last_calc_frac_bits.borrow().as_ref() == Some(&coeffs) {
            return;
        }
        self.coeff_frac_bits.set(calc_frac_bits(&coeffs));
        *self.last_calc_frac_bits.borrow_mut() = Some(coeffs);
    }

    // MCU_SosFilter._convert_filter
    #[optimize(size)]
    fn convert_filter(&self) -> Result<Vec<[i64; 5]>, String> {
        let Some(sections) = self.design.borrow().clone() else { return Ok(Vec::new()) };
        self.calc_coeff_frac_bits(&sections);
        let fb = self.coeff_frac_bits.get();
        let mut sos_fixed = Vec::new();
        for section in &sections {
            let mut fixed = [0; 5];
            let mut k = 0;
            for (col, &coeff) in section.iter().enumerate() {
                if col != 3 {
                    fixed[k] = to_fixed_32(coeff, fb)?;
                    k += 1;
                }
            }
            sos_fixed.push(fixed);
        }
        Ok(sos_fixed)
    }

    // MCU_SosFilter._convert_state: get_initial_state() is zeros (no
    // setup_initial_state), times the start value
    #[optimize(size)]
    fn convert_state(&self) -> Result<Vec<[i64; 2]>, String> {
        let Some(sections) = self.design.borrow().clone() else { return Ok(Vec::new()) };
        let adj = 0. * self.start_value.get();
        Ok(sections.iter().map(|_| Ok([to_fixed_32(adj, 0)?, to_fixed_32(adj, 0)?])).collect::<Result<Vec<_>, String>>()?)
    }
}

/// MCU_SosFilter as an MCU object: config_sos_filter at construction
pub struct SosObj(pub Rc<SosFilter>);

impl McuObject for SosObj {
    #[optimize(size)]
    fn gen_cmd(&self, _mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        Ok(GenCmd::early("sos_filter", format!("config_sos_filter oid={{oid}} max_sections={}", self.0.max_sections)))
    }
    #[optimize(size)]
    fn set_oid(&self, oid: u32) {
        self.0.oid.set(Some(oid));
    }
    // MCU_SosFilter._build_config: its lookups
    #[optimize(size)]
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        let mp = mcu.serial.get_msgparser();
        for f in [SOS_SET_SECTION, SOS_SET_STATE, SOS_SET_OFFSET_SCALE, SOS_SET_ACTIVE] {
            mp.lookup_command(f).map_err(|e| e.0)?;
        }
        Ok(())
    }
}

const SOS_SET_SECTION: &str = "sos_filter_set_section oid=%c section_idx=%c sos0=%i sos1=%i sos2=%i sos3=%i sos4=%i";
const SOS_SET_STATE: &str = "sos_filter_set_state oid=%c section_idx=%c state0=%i state1=%i";
const SOS_SET_OFFSET_SCALE: &str = "sos_filter_set_offset_scale oid=%c offset=%i scale=%i scale_frac_bits=%c auto_offset=%c";
const SOS_SET_ACTIVE: &str = "sos_filter_set_active oid=%c n_sections=%c coeff_frac_bits=%c";
const TA_QUERY_STATE: &str = "trigger_analog_query_state oid=%c";
const TA_STATE: &str = "trigger_analog_state oid=%c homing=%c homing_clock=%u";
const TA_SET_RAW_RANGE: &str = "trigger_analog_set_raw_range oid=%c raw_min=%i raw_max=%i";
const TA_SET_TRIGGER: &str = "trigger_analog_set_trigger oid=%c trigger_analog_type=%c trigger_value=%i";
const TA_HOME: &str = "trigger_analog_home oid=%c trsync_oid=%c trigger_reason=%c error_reason=%c clock=%u monitor_ticks=%u monitor_max=%u";

/// trigger_analog.MCU_trigger_analog
pub struct TriggerAnalog {
    pub mcu: usize,
    pub oid: Cell<Option<u32>>,
    pub dispatch: TriggerDispatch,
    pub sos: Rc<SosFilter>,
    /// the sensor's attach command ("ldc1612_attach_trigger_analog")
    pub attach_cmd: String,
    /// the sensor's samples per second
    pub sps: f64,
    last_trigger_time: Cell<f64>,
    raw_range: Cell<(i64, i64)>,
    last_range_args: Cell<Option<(i64, i64)>>,
    trigger: RefCell<(String, i64)>,
    last_trigger_args: RefCell<Option<(String, i64)>>,
    error_map: RefCell<Vec<(i64, String)>>,
    sensor_specific_error: Cell<i64>,
    /// the sensor's lookup_sensor_error map ("ldc1612_error:")
    pub sensor_errors_enum: &'static str,
    pub sensor_unknown_error: &'static str,
    sensor_errors: RefCell<Vec<(i64, String)>>,
    fmts: OnceCell<()>,
}

impl TriggerAnalog {
    // MCU_trigger_analog.__init__ (TriggerDispatch first, then its oid)
    #[optimize(size)]
    pub fn new(mcu: usize, sos: Rc<SosFilter>, attach_cmd: &str, sps: f64, sensor_errors_enum: &'static str, sensor_unknown_error: &'static str) -> TriggerAnalog {
        TriggerAnalog {
            mcu,
            oid: Cell::new(None),
            dispatch: TriggerDispatch::new(mcu),
            sos,
            attach_cmd: attach_cmd.to_string(),
            sps,
            last_trigger_time: Cell::new(0.),
            raw_range: Cell::new((0, 0)),
            last_range_args: Cell::new(None),
            trigger: RefCell::new(("unspecified".to_string(), 0)),
            last_trigger_args: RefCell::new(None),
            error_map: RefCell::new(Vec::new()),
            sensor_specific_error: Cell::new(0),
            sensor_errors_enum,
            sensor_unknown_error,
            sensor_errors: RefCell::new(Vec::new()),
            fmts: OnceCell::new(),
        }
    }

    #[optimize(size)]
    pub fn get_last_trigger_time(&self) -> f64 {
        self.last_trigger_time.get()
    }

    #[optimize(size)]
    pub fn set_trigger(&self, trigger_type: &str, trigger_value: i64) {
        *self.trigger.borrow_mut() = (trigger_type.to_string(), trigger_value);
    }

    #[optimize(size)]
    pub fn set_raw_range(&self, raw_min: i64, raw_max: i64) {
        self.raw_range.set((raw_min, raw_max));
    }

    #[optimize(size)]
    fn lookup_sensor_error(&self, error: i64) -> String {
        self.sensor_errors.borrow().iter().find(|(v, _)| *v == error).map(|(_, k)| k.clone()).unwrap_or_else(|| self.sensor_unknown_error.to_string())
    }
}

/// The trigger_analog object as an MCU object: config_trigger_analog and
/// the sensor's attach command from its _build_config
pub struct TaObj(pub Rc<TriggerAnalog>);

impl McuObject for TaObj {
    #[optimize(size)]
    fn gen_cmd(&self, _mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        // the sos filter's oid is the next one, the sensor's the one before
        // the dispatch's trsync (consecutive create_oid calls)
        let mut g = GenCmd::new("trigger_analog", "config_trigger_analog oid={oid} sos_filter_oid={oid+1}".to_string(), String::new(), false, 0);
        g.restart = Vec::new();
        g.init = vec![format!("{} oid={{oid-2}} trigger_analog_oid={{oid}}", self.0.attach_cmd)];
        Ok(g)
    }
    #[optimize(size)]
    fn set_oid(&self, oid: u32) {
        self.0.oid.set(Some(oid));
    }
    // MCU_trigger_analog._build_config's lookups and enumerations
    #[optimize(size)]
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        let mp = mcu.serial.get_msgparser();
        for f in [TA_QUERY_STATE, TA_STATE, TA_SET_RAW_RANGE, TA_SET_TRIGGER, TA_HOME] {
            mp.lookup_command(f).map_err(|e| e.0)?;
        }
        let ta = &self.0;
        if let Some(e) = mp.enumeration("trigger_analog_error:") {
            *ta.error_map.borrow_mut() = e.enums.iter().map(|(k, &v)| (v, k.clone())).collect();
            ta.sensor_specific_error.set(e.enums.get("SENSOR_SPECIFIC").copied().unwrap_or(0));
        }
        if let Some(e) = mp.enumeration(ta.sensor_errors_enum) {
            *ta.sensor_errors.borrow_mut() = e.enums.iter().map(|(k, &v)| (v, k.clone())).collect();
        }
        let _ = ta.fmts.set(());
        Ok(())
    }
}

#[optimize(size)]
fn encode_v(m: &Mcu, fmt: &str, v: &[Value]) -> Result<Vec<u8>, String> {
    let f: Arc<MessageFormat> = m.serial.get_msgparser().lookup_command(fmt).map_err(|e| e.0)?;
    f.encode(v).map_err(|e| e.0)
}

#[optimize(size)]
fn ints(a: &[i64]) -> Vec<Value> {
    a.iter().map(|&x| Value::Int(x)).collect()
}

impl Host {
    /// A command on the trigger dispatch's queue (its first trsync's)
    #[optimize(size)]
    fn ta_send(&mut self, ta: &TriggerAnalog, fmt: &str, v: &[Value], reqclock: u64) -> Result<(), String> {
        let m = super::live_m::mcu_of(self, ta.mcu);
        let cmd = encode_v(&m, fmt, v)?;
        let cq = ta.dispatch.trsyncs.borrow()[0].cq.clone();
        m.serial.raw_send(&cmd, 0, reqclock, &cq);
        Ok(())
    }

    // MCU_SosFilter.reset_filter
    #[optimize(size)]
    fn sos_reset_filter(&mut self, ta: &TriggerAnalog) -> Result<(), String> {
        let sos = ta.sos.clone();
        let oid = sos.oid.get().expect("sos oid") as i64;
        // Generate filter parameters
        let sos_fixed = sos.convert_filter()?;
        let sos_state = sos.convert_state()?;
        let num_sections = sos_fixed.len() as i64;
        if num_sections > sos.max_sections {
            return Err(format!("Too many filter sections: {num_sections}, The max is {}", sos.max_sections));
        }
        // Send section coefficients (if they have changed)
        for (i, section) in sos_fixed.iter().enumerate() {
            let args = [oid, i as i64, section[0], section[1], section[2], section[3], section[4]];
            if sos.last_sent_coeffs.borrow()[i] == Some(args) {
                continue;
            }
            self.ta_send(ta, SOS_SET_SECTION, &ints(&args), 0)?;
            sos.last_sent_coeffs.borrow_mut()[i] = Some(args);
        }
        // Send section initial states
        for (i, state) in sos_state.iter().enumerate() {
            self.ta_send(ta, SOS_SET_STATE, &ints(&[oid, i as i64, state[0], state[1]]), 0)?;
        }
        // Send offset/scale (if they have changed)
        let scale_frac_bits = calc_frac_bits(&[sos.scale.get()]);
        let su = to_fixed_32(sos.scale.get(), scale_frac_bits)?;
        let args = [oid, sos.offset.get(), su, scale_frac_bits, sos.auto_offset.get() as i64];
        if *sos.last_sent_offset_scale.borrow() != Some(args) || sos.auto_offset.get() {
            self.ta_send(ta, SOS_SET_OFFSET_SCALE, &ints(&args), 0)?;
            *sos.last_sent_offset_scale.borrow_mut() = Some(args);
        }
        // Activate filter
        if sos.max_sections != 0 {
            self.ta_send(ta, SOS_SET_ACTIVE, &ints(&[oid, num_sections, sos.coeff_frac_bits.get()]), 0)?;
        }
        Ok(())
    }

    // MCU_trigger_analog._reset_filter
    #[optimize(size)]
    fn ta_reset_filter(&mut self, ta: &TriggerAnalog) -> Result<(), String> {
        let oid = ta.oid.get().expect("trigger_analog oid") as i64;
        // Update raw range parameters in mcu (if they have changed)
        let range = ta.raw_range.get();
        if ta.last_range_args.get() != Some(range) {
            self.ta_send(ta, TA_SET_RAW_RANGE, &ints(&[oid, range.0, range.1]), 0)?;
            ta.last_range_args.set(Some(range));
        }
        // Update trigger in mcu (if it has changed)
        let trig = ta.trigger.borrow().clone();
        if ta.last_trigger_args.borrow().as_ref() != Some(&trig) {
            self.ta_send(ta, TA_SET_TRIGGER, &[Value::Int(oid), Value::Enum(trig.0.clone()), Value::Int(trig.1)], 0)?;
            *ta.last_trigger_args.borrow_mut() = Some(trig);
        }
        // Update sos filter in mcu
        self.sos_reset_filter(ta)
    }

    // MCU_trigger_analog.home_start
    #[optimize(size)]
    pub fn ta_home_start(&mut self, ta: &Rc<TriggerAnalog>, print_time: f64) -> Result<Completion, String> {
        if !super::live_m::is_live(self) {
            return Err("kiln-host: trigger_analog homing in batch mode is not ported yet".to_string());
        }
        ta.last_trigger_time.set(0.);
        self.ta_reset_filter(ta)?;
        let trigger_completion = self.dispatch_start(&ta.dispatch, print_time)?;
        let m = super::live_m::mcu_of(self, ta.mcu);
        let clock = m.clocksync.print_time_to_clock(print_time);
        let sensor_update = 1. / ta.sps;
        let sm_ticks = m.seconds_to_clock(sensor_update);
        let oid = ta.oid.get().expect("trigger_analog oid") as i64;
        let trsync_oid = ta.dispatch.trsyncs.borrow()[0].oid.get().expect("trsync oid") as i64;
        let args = [oid, trsync_oid, REASON_ENDSTOP_HIT, REASON_TRIGGER_ANALOG, clock, sm_ticks, MONITOR_MAX];
        self.ta_send(ta, TA_HOME, &ints(&args), clock as u64)?;
        Ok(trigger_completion)
    }

    // MCU_trigger_analog._clear_home: the trigger's print time
    #[optimize(size)]
    fn ta_clear_home(&mut self, ta: &TriggerAnalog) -> Result<f64, String> {
        let oid = ta.oid.get().expect("trigger_analog oid") as i64;
        self.ta_send(ta, TA_HOME, &ints(&[oid, 0, 0, 0, 0, 0, 0]), 0)?;
        let m = super::live_m::mcu_of(self, ta.mcu);
        let cmd = encode_v(&m, TA_QUERY_STATE, &ints(&[oid]))?;
        let cq = ta.dispatch.trsyncs.borrow()[0].cq.clone();
        let params = super::live_m::query(self, ta.mcu, vec![cmd], "trigger_analog_state", Some(oid), Some(&cq), 0, 0)?;
        let trigger_ticks = m.clocksync.clock32_to_clock64(params.int("homing_clock").unwrap_or(0) as u32);
        Ok(m.clocksync.clock_to_print_time(trigger_ticks as f64))
    }

    // MCU_trigger_analog.home_wait
    #[optimize(size)]
    pub fn ta_home_wait(&mut self, ta: &Rc<TriggerAnalog>, home_end_time: f64) -> Result<f64, String> {
        self.dispatch_wait_end(&ta.dispatch, home_end_time);
        // trigger has happened, now to find out why...
        let res = self.dispatch_stop(&ta.dispatch)?;
        // clear the homing state so it stops processing samples
        let trigger_time = self.ta_clear_home(ta)?;
        if res >= REASON_COMMS_TIMEOUT {
            if res == REASON_COMMS_TIMEOUT {
                return Err("Communication timeout during homing".to_string());
            }
            let error_code = res - REASON_TRIGGER_ANALOG;
            let error_msg = if error_code >= ta.sensor_specific_error.get() {
                ta.lookup_sensor_error(error_code - ta.sensor_specific_error.get())
            } else {
                let defmsg = format!("Unknown code {error_code}");
                ta.error_map.borrow().iter().find(|(v, _)| *v == error_code).map(|(_, k)| k.clone()).unwrap_or(defmsg)
            };
            return Err(format!("Trigger analog error: {error_msg}"));
        }
        if res != REASON_ENDSTOP_HIT {
            return Ok(0.);
        }
        ta.last_trigger_time.set(trigger_time);
        Ok(trigger_time)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // CPython: trigger_analog.calc_frac_bits / to_fixed_32 on the tap
    // design's coefficients and the eddy scales
    #[test]
    #[optimize(size)]
    fn fixed_point() {
        let coeffs: Vec<f64> = eddy_tap_design().iter().flatten().copied().collect();
        assert_eq!(calc_frac_bits(&coeffs), 29);
        assert_eq!(to_fixed_32(0.0009334986129548442, 29).unwrap(), 501168);
        assert_eq!(to_fixed_32(-1.6117270964574348, 29).unwrap(), -865289396);
        assert_eq!(calc_frac_bits(&[1.]), 0);
        // round(): half to even
        assert_eq!(to_fixed_32(2.5, 0).unwrap(), 2);
        assert_eq!(to_fixed_32(-0.5, 0).unwrap(), 0);
        assert_eq!(to_fixed_32(0.75, 1).unwrap(), 2);
        assert_eq!(to_fixed_32(4.0, 29), Err("Fixed point Q2.29 overflow".to_string()));
        // the tap's offset/scale: 1000 * freq_conv of the default ldc1612
        let s = 1000. * (12000000 * 2) as f64 / (1i64 << 28) as f64;
        assert_eq!((s, calc_frac_bits(&[s])), (89.40696716308594, 24));
        assert_eq!(to_fixed_32(s, 24).unwrap(), 1500000000);
    }
}
