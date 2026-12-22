//! Batch hw: extras/probe_eddy_current.py with ldc1612.py (the LDC1612 on
//! an MCU's I2C bus) and trigger_analog.py's MCU objects
//! (trigger_analog.rs). kiln-config's hw_eddy.rs reads the config; this is
//! the runtime: the sensor's bulk reads (bulk_sensor.rs's BatchBulkHelper
//! and FixedFreqReader), EddyCalibration, EddyGatherSamples, the three
//! probe sessions (EddyDescend: PROBE and G28 Z through
//! probe:z_virtual_endstop; EddyTap: METHOD=tap; EddyScanningProbe:
//! METHOD=scan and bed_mesh's rapid_scan), TapBestFit, the commands
//! (PROBE_EDDY_CURRENT_CALIBRATE, Z_OFFSET_APPLY_PROBE,
//! PROBE_EDDY_CURRENT_TAP_CALIBRATE, LDC_CALIBRATE_DRIVE_CURRENT), the
//! ldc1612/dump_ldc1612 endpoint and manual_probe's "tap" method.
//!
//! The probe is pkg_m2.probe with `eddy` set: probe.rs's session and
//! command functions branch here. Live mode only: in batch mode (klippy's
//! fileoutput, DummyResponse answers) a measurement start is refused.
//! A [temperature_probe] of the probe's name is its drift compensation
//! (hw2_tprobe.rs); without one, DummyDriftCompensation.

use std::cell::{Cell, RefCell};
use std::collections::VecDeque;
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::hw_eddy as shape;
use kiln_config::printer::{Object, Printer};
use kiln_config::PyVal as CPyVal;
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::{py, toolhead, CommandError};
use kiln_serial::log;
use kiln_serial::mcu::Mcu;

use super::bulk_sensor::{self, Batch, BatchBulk, BulkQueue, Client, FixedFreqReader, Owner, Status};
use super::bus::McuI2c;
use super::live_m;
use super::probe::{create_probe_result, ProbeParams, ProbeResult};
use super::trigger_analog::{eddy_tap_design, SosFilter, SosObj, TaObj, TriggerAnalog};
use crate::endstop::Endstop;
use crate::gcode::{cerr, internal, is_internal, CResult};
use crate::load;
use crate::mcu::{BuildCtx, GenCmd, McuObject};
use crate::printer::Host;
use crate::pyval::PyVal;

/// probe_eddy_current.OUT_OF_RANGE, MAX_VALID_RAW_VALUE
const OUT_OF_RANGE: f64 = 99.9;
const MAX_VALID_RAW_VALUE: i64 = 0x03ffffff;

/// ldc1612.py: BATCH_UPDATES, the data rate, SETTLETIME, DEGLITCH, ids
/// and registers
const BATCH_UPDATES: f64 = 0.100;
const DATA_RATE: f64 = 400.;
const SETTLETIME: f64 = 0.005;
const DEGLITCH: i64 = 0x05;
const LDC1612_MANUF_ID: i64 = 0x5449;
const LDC1612_DEV_ID: i64 = 0x3055;
const REG_RCOUNT0: u8 = 0x08;
const REG_OFFSET0: u8 = 0x0c;
const REG_SETTLECOUNT0: u8 = 0x10;
const REG_CLOCK_DIVIDERS0: u8 = 0x14;
const REG_ERROR_CONFIG: u8 = 0x19;
const REG_CONFIG: u8 = 0x1a;
const REG_MUX_CONFIG: u8 = 0x1b;
const REG_DRIVE_CURRENT0: u8 = 0x1e;
const REG_MANUFACTURER_ID: u8 = 0x7e;
const REG_DEVICE_ID: u8 = 0x7f;

const QUERY_LDC1612: &str = "query_ldc1612 oid=%c rest_ticks=%u";
const QUERY_STATUS_LDC1612: &str = "query_status_ldc1612 oid=%c";

/// The text of a measurement in batch mode
#[optimize(size)]
fn batch_not_ported() -> CommandError {
    cerr("kiln-host: probe_eddy_current measurements in batch mode are not ported yet")
}

/// The ldc1612's MCU object: create_oid() and the add_config_cmd calls of
/// LDC1612.__init__ (construction time); its _build_config's lookups
pub struct LdcObj {
    what: String,
    intb_pin: Option<String>,
    pub oid: Cell<Option<u32>>,
    queue: BulkQueue,
    /// the "ldc1612_error:" enumeration (value -> name)
    sensor_errors: RefCell<Vec<(i64, String)>>,
}

impl McuObject for LdcObj {
    #[optimize(size)]
    fn gen_cmd(&self, _mcu: &BuildCtx) -> kiln_config::Result<GenCmd> {
        let config = match &self.intb_pin {
            Some(pin) => format!("config_ldc1612_with_intb oid={{oid}} i2c_oid={{prev_oid}} intb_pin={pin}"),
            None => "config_ldc1612 oid={oid} i2c_oid={prev_oid}".to_string(),
        };
        let mut g = GenCmd::early(&self.what, config);
        g.restart = vec!["query_ldc1612 oid={oid} rest_ticks=0".into()];
        Ok(g)
    }
    #[optimize(size)]
    fn set_oid(&self, oid: u32) {
        self.oid.set(Some(oid));
    }
    // LDC1612._build_config
    #[optimize(size)]
    fn connect(&self, mcu: &Arc<Mcu>) -> Result<(), String> {
        let mp = mcu.serial.get_msgparser();
        for f in [
            QUERY_LDC1612,
            QUERY_STATUS_LDC1612,
            "sensor_bulk_status oid=%c clock=%u query_ticks=%u next_sequence=%hu buffered=%u possible_overflows=%hu",
            "sensor_bulk_data oid=%c sequence=%hu data=%*s",
        ] {
            mp.lookup_command(f).map_err(|e| e.0)?;
        }
        if let Some(e) = mp.enumeration("ldc1612_error:") {
            *self.sensor_errors.borrow_mut() = e.enums.iter().map(|(k, &v)| (v, k.clone())).collect();
        }
        let oid = self.oid.get().map(|o| o as i64);
        mcu.serial.register_response(Some(bulk_sensor::bulk_handler(&self.queue)), "sensor_bulk_data", oid);
        Ok(())
    }
}

/// ldc1612.LDC1612 (with DriveCurrentCalibrate's drive_cur)
pub struct Ldc {
    /// config.get_name().split()[-1]
    pub name: String,
    pub mcu: usize,
    pub i2c: Rc<McuI2c>,
    pub chip: Rc<LdcObj>,
    pub clock_freq: i64,
    pub sensor_div: i64,
    pub freq_conv: f64,
    pub drive_cur: i64,
    pub ffreader: FixedFreqReader,
    pub bulk: BatchBulk,
    pub last_error_count: i64,
}

/// A BatchBulkHelper client of the eddy sensor that keeps its batches
/// (do_calibration_moves' handle_batch) or only answers while a command
/// runs (LDC_CALIBRATE_DRIVE_CURRENT's)
pub struct Collect {
    pub msgs: Vec<Rc<Batch>>,
    pub finished: bool,
    pub keep: bool,
}

impl Collect {
    #[optimize(size)]
    pub fn handle_batch(&mut self, msg: &Rc<Batch>) -> bool {
        if self.finished {
            return false;
        }
        if self.keep {
            self.msgs.push(msg.clone());
        }
        true
    }
}

/// An EddyGatherSamples probe request's analysis callback and its args
#[derive(Clone, Copy)]
enum ReqKind {
    /// probe_results_from_avg(measures, toolhead_pos, calibration, offsets)
    Avg { toolhead_pos: [f64; 3], offsets: (f64, f64) },
    /// EddyTap._analyze_pullback(measures, start_time, end_time)
    Pullback,
    /// EddyScanningProbe._analyze_scan(measures, pos_time)
    Scan { pos_time: f64 },
}

struct Req {
    kind: ReqKind,
    start: f64,
    end: f64,
}

/// probe_eddy_current.EddyGatherSamples
#[derive(Default)]
pub struct Gather {
    msgs: Vec<Rc<Batch>>,
    need_stop: bool,
    requests: VecDeque<Req>,
    /// (res, errmsg)
    results: Vec<Result<ProbeResult, String>>,
}

impl Gather {
    // EddyGatherSamples._pull_measurements
    #[optimize(size)]
    fn pull_measurements(&mut self, start_time: f64, end_time: f64) -> Vec<[f64; 4]> {
        let mut measures = Vec::new();
        let (mut msg_num, mut discard_msgs) = (0, 0);
        while msg_num < self.msgs.len() {
            let msg = self.msgs[msg_num].clone();
            msg_num += 1;
            let data = &msg.data;
            if data[0][0] > end_time {
                break;
            }
            if data[data.len() - 1][0] < start_time {
                discard_msgs = msg_num;
                continue;
            }
            for m in data {
                let time = m[0];
                if time < start_time {
                    continue;
                }
                if time > end_time {
                    break;
                }
                measures.push(*m);
            }
        }
        self.msgs.drain(..discard_msgs);
        measures
    }
}

/// The session the probe's start_probe_session returned
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Method {
    /// eddy_descend_session (SampleAveragingHelper)
    Descend,
    /// eddy_tap_session (SampleAveragingHelper, nozzle_probe)
    Tap,
    /// EddyScanningProbe
    Scan,
}

/// EddyTap's last tap (status "success", depress distance, coefficients)
type LastTap = (bool, f64, [f64; 5]);

/// probe_eddy_current.PrinterEddyProbe and its helpers
pub struct Eddy {
    /// config.get_name()
    pub name: String,
    pub cal_freqs: Vec<f64>,
    pub cal_zpos: Vec<f64>,
    pub ldc: Ldc,
    pub ta: Rc<TriggerAnalog>,
    pub x_offset: f64,
    pub y_offset: f64,
    pub descend_z: f64,
    pub z_min_position: f64,
    pub tap_z_offset: f64,
    pub tap_threshold: f64,
    current_tap_threshold: f64,
    last_tap: Option<LastTap>,
    refine_tap_threshold: Option<f64>,
    /// EddyCalibrationTool.probe_speed
    cal_probe_speed: f64,
    /// the session start_probe_session returned last
    pub cur: Option<Method>,
    /// EddyDescend's, EddyTap's and EddyScanningProbe's _gather
    gathers: [Option<Rc<RefCell<Gather>>>; 3],
    /// EddyScanningProbe: _sample_time, _is_rapid and the rapid lookahead
    /// callbacks' ids (the hook: rapid_hook)
    sample_time: f64,
    is_rapid: bool,
    rapid: Rc<RefCell<Rapid>>,
}

/// The rapid scan's lookahead callbacks (the toolhead hook has no Host)
#[derive(Default)]
pub struct Rapid {
    hooked: bool,
    ids: Vec<u64>,
    gather: Option<Rc<RefCell<Gather>>>,
    sample_time: f64,
}

impl Method {
    #[optimize(size)]
    fn idx(self) -> usize {
        self as usize
    }
}

// probe_eddy_current.load_config_prefix (PrinterEddyProbe.__init__)
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("probe_eddy_current").load_config_prefix.unwrap())(p, config)?;
    let c = o.downcast_ref::<shape::EddyProbe>().expect("probe_eddy_current's shape");
    let s = &c.sensor;
    let mcu = load::mcu_index(p, &s.bus.chip_name)?;
    // bus.MCU_I2C_from_config, then the LDC1612's oid
    let i2c = Rc::new(McuI2c::new(mcu, &s.bus));
    load::register_gen(p, mcu, i2c.clone());
    let ffreader = FixedFreqReader::new(DATA_RATE * BATCH_UPDATES * 2., 4);
    let chip = Rc::new(LdcObj {
        what: format!("{} config_ldc1612", config.get_name()),
        intb_pin: s.intb_pin.clone(),
        oid: Cell::new(None),
        queue: ffreader.queue.clone(),
        sensor_errors: RefCell::new(Vec::new()),
    });
    load::register_gen(p, mcu, chip.clone());
    for (cmd, name) in [("LDC_CALIBRATE_DRIVE_CURRENT", s.name.clone()), ("PROBE_EDDY_CURRENT_CALIBRATE", py::split(config.get_name()).last().unwrap().to_string())] {
        p.gcode.set_mux_handler(cmd, &CPyVal::Str(name), Cmd::Ported(cmd))?;
    }
    // MCU_trigger_analog: its TriggerDispatch's MCU_trsync, then its oid;
    // EddyTap's MCU_SosFilter (the design's 3 sections)
    let sos = Rc::new(SosFilter::new(eddy_tap_design().len() as i64));
    let ta = Rc::new(TriggerAnalog::new(mcu, sos.clone(), "ldc1612_attach_trigger_analog", DATA_RATE, "ldc1612_error:", "Unknown ldc1612 error"));
    let first = ta.dispatch.trsyncs.borrow()[0].clone();
    load::register_gen(p, mcu, first.clone());
    load::trsync_shutdown_handler(p, first);
    load::register_gen(p, mcu, Rc::new(TaObj(ta.clone())));
    load::register_gen(p, mcu, Rc::new(SosObj(sos)));
    // ProbeCommandHelper(can_set_z_offset=False): no PROBE_CALIBRATE
    load::ported(p, &["QUERY_PROBE", "PROBE", "PROBE_ACCURACY", "Z_OFFSET_APPLY_PROBE", "PROBE_EDDY_CURRENT_TAP_CALIBRATE"])?;
    let ldc = Ldc {
        name: s.name.clone(),
        mcu,
        i2c,
        chip,
        clock_freq: s.clock_freq,
        sensor_div: s.sensor_div,
        freq_conv: s.freq_conv,
        drive_cur: s.drive_cur,
        ffreader,
        bulk: BatchBulk::new(BATCH_UPDATES, PyVal::dict(vec![("header", PyVal::Tuple(["time", "frequency", "z"].iter().map(|s| PyVal::str(s)).collect()))])),
        last_error_count: 0,
    };
    let eddy = Eddy {
        name: config.get_name().to_string(),
        cal_freqs: c.cal_freqs.clone(),
        cal_zpos: c.cal_zpos.clone(),
        ldc,
        ta: ta.clone(),
        x_offset: c.x_offset,
        y_offset: c.y_offset,
        descend_z: c.descend_z,
        z_min_position: c.z_min_position,
        tap_z_offset: c.tap_z_offset,
        tap_threshold: c.tap_threshold,
        current_tap_threshold: 0.,
        last_tap: None,
        refine_tap_threshold: None,
        cal_probe_speed: 0.,
        cur: None,
        gathers: [None, None, None],
        sample_time: 0.,
        is_rapid: false,
        rapid: Rc::new(RefCell::new(Rapid::default())),
    };
    let offsets = kiln_config::modules::probe::ProbeOffsets { x_offset: c.x_offset, y_offset: c.y_offset, z_offset: 0. };
    super::probe::load_eddy_probe(p, config, Endstop::Analog(ta), &offsets, &c.params, c.z_min_position, Box::new(eddy))?;
    Ok(o)
}

impl Host {
    #[optimize(size)]
    pub fn is_eddy(&self) -> bool {
        self.pkg_m2.probe.as_ref().is_some_and(|p| p.eddy.is_some())
    }

    #[optimize(size)]
    pub fn eddy(&mut self) -> &mut Eddy {
        self.pkg_m2.probe.as_mut().and_then(|p| p.eddy.as_deref_mut()).expect("probe_eddy_current")
    }

    #[optimize(size)]
    fn ldc(&mut self) -> &mut Ldc {
        &mut self.eddy().ldc
    }

    // ---- EddyCalibration ----

    // EddyCalibration.verify_calibrated
    #[optimize(size)]
    fn eddy_verify_calibrated(&mut self) -> CResult {
        if self.eddy().cal_freqs.len() <= 2 {
            return Err(cerr("Must calibrate probe_eddy_current first"));
        }
        Ok(())
    }

    // EddyCalibration.freq_to_height (apply_calibration of one sample)
    #[optimize(size)]
    fn eddy_freq_to_height(&mut self, freq: f64) -> f64 {
        let adj_freq = self.eddy_adjust(freq);
        let e = self.eddy();
        apply_calibration(&e.cal_freqs, &e.cal_zpos, adj_freq)
    }

    /// apply_calibration's drift_comp.adjust_freq(freq, cur_temp)
    #[optimize(size)]
    fn eddy_adjust(&self, freq: f64) -> f64 {
        match self.drift_view() {
            Some(v) => v.adjust_freq(freq, v.cur_temp),
            None => freq,
        }
    }

    /// LDC1612.add_client as the probe object's (collect_sample)
    #[optimize(size)]
    pub fn eddy_add_client(&mut self, client: Client) -> CResult {
        self.ldc_add_client(client)
    }

    // EddyCalibration.height_to_freq
    #[optimize(size)]
    fn eddy_height_to_freq(&mut self, height: f64) -> Result<f64, CommandError> {
        let e = self.eddy();
        let rev_zpos: Vec<f64> = e.cal_zpos.iter().rev().copied().collect();
        let rev_freqs: Vec<f64> = e.cal_freqs.iter().rev().copied().collect();
        let pos = bisect_right(&rev_zpos, height);
        if pos == 0 || pos >= rev_zpos.len() {
            return Err(cerr("Invalid probe_eddy_current height"));
        }
        let (this_freq, prev_freq) = (rev_freqs[pos], rev_freqs[pos - 1]);
        let (this_zpos, prev_zpos) = (rev_zpos[pos], rev_zpos[pos - 1]);
        let gain = (this_freq - prev_freq) / (this_zpos - prev_zpos);
        let offset = prev_freq - prev_zpos * gain;
        let freq = height * gain + offset;
        // drift_comp.unadjust_freq(freq)
        Ok(match self.drift_view() {
            Some(v) => v.unadjust_freq(freq),
            None => freq,
        })
    }

    // ---- LDC1612 ----

    /// The sensor's board (live mode)
    #[optimize(size)]
    fn ldc_mcu(&mut self) -> Result<Arc<Mcu>, CommandError> {
        if !live_m::is_live(self) {
            return Err(batch_not_ported());
        }
        let m = self.ldc().mcu;
        Ok(live_m::mcu_of(self, m))
    }

    // LDC1612.read_reg
    #[optimize(size)]
    fn ldc_read_reg(&mut self, reg: u8) -> Result<i64, CommandError> {
        if !live_m::is_live(self) {
            return Err(batch_not_ported());
        }
        let i2c = self.ldc().i2c.clone();
        match i2c.i2c_read(self, &[reg], 2, true) {
            Ok(Some(r)) if r.len() >= 2 => Ok(((r[0] as i64) << 8) | r[1] as i64),
            Ok(Some(_)) => Err(internal("IndexError: bytearray index out of range")),
            // the shutdown of a bus error: params is None
            Ok(None) => Err(internal("TypeError: 'NoneType' object is not subscriptable")),
            Err((_, m)) => Err(internal(m)),
        }
    }

    // LDC1612.set_reg
    #[optimize(size)]
    fn ldc_set_reg(&mut self, reg: u8, val: i64, minclock: u64) -> CResult {
        let i2c = self.ldc().i2c.clone();
        i2c.i2c_write(self, &[reg, ((val >> 8) & 0xff) as u8, (val & 0xff) as u8], minclock).map_err(|(_, m)| internal(m))
    }

    /// query_ldc1612_cmd.send / send_wait_ack (the I2C's command queue)
    #[optimize(size)]
    fn ldc_query_cmd(&mut self, rest_ticks: i64, wait_ack: bool) -> CResult {
        let m = self.ldc_mcu()?;
        let oid = self.ldc().chip.oid.get().expect("ldc1612 oid") as i64;
        let cmd = live_m::encode(&m, QUERY_LDC1612, &[oid, rest_ticks]).map_err(internal)?;
        let cq = self.ldc().i2c.cq.clone();
        if !wait_ack {
            m.serial.raw_send(&cmd, 0, 0, &cq);
            return Ok(());
        }
        m.serial.raw_send_wait_ack_w(self, &cmd, 0, 0, &cq).map(|_| ()).map_err(|e| internal(format!("error: {}", e.0)))
    }

    // LDC1612._start_measurements
    #[optimize(size)]
    pub fn ldc_start_measurements(&mut self) -> CResult {
        // In case of miswiring, testing LDC1612 device ID prevents treating
        // noise or wrong signal as a correctly initialized device
        let manuf_id = self.ldc_read_reg(REG_MANUFACTURER_ID)?;
        let dev_id = self.ldc_read_reg(REG_DEVICE_ID)?;
        if manuf_id != LDC1612_MANUF_ID || dev_id != LDC1612_DEV_ID {
            return Err(cerr(format!(
                "Invalid ldc1612 id (got {manuf_id:x},{dev_id:x} vs {LDC1612_MANUF_ID:x},{LDC1612_DEV_ID:x}).\nThis is generally indicative of connection problems\n(e.g. faulty wiring) or a faulty ldc1612 chip."
            )));
        }
        // Setup chip in requested query rate
        let (clock_freq, sensor_div, drive_cur) = {
            let l = self.ldc();
            (l.clock_freq as f64, l.sensor_div, l.drive_cur)
        };
        let rcount0 = clock_freq / (16. * DATA_RATE);
        self.ldc_set_reg(REG_RCOUNT0, (rcount0 + 0.5) as i64, 0)?;
        self.ldc_set_reg(REG_OFFSET0, 0, 0)?;
        self.ldc_set_reg(REG_SETTLECOUNT0, (SETTLETIME * clock_freq / 16. + 0.5) as i64, 0)?;
        self.ldc_set_reg(REG_CLOCK_DIVIDERS0, (sensor_div << 12) | 1, 0)?;
        self.ldc_set_reg(REG_ERROR_CONFIG, (0x1f << 11) | 1, 0)?;
        self.ldc_set_reg(REG_MUX_CONFIG, 0x0208 | DEGLITCH, 0)?;
        self.ldc_set_reg(REG_CONFIG, 0x001 | (1 << 12) | (1 << 10) | (1 << 9), 0)?;
        self.ldc_set_reg(REG_DRIVE_CURRENT0, drive_cur << 11, 0)?;
        // Start bulk reading
        let m = self.ldc_mcu()?;
        let rest_ticks = m.seconds_to_clock(0.5 / DATA_RATE);
        self.ldc_query_cmd(rest_ticks, false)?;
        log::info(&format!("LDC1612 starting '{}' measurements", self.ldc().name));
        // Initialize clock tracking (FixedFreqReader.note_start)
        let f = &mut self.ldc().ffreader;
        f.last_sequence = 0;
        f.last_overflows = 0;
        f.clear_queue();
        f.clear_duration_filter();
        self.ldc_update_clock(true)?;
        self.ldc().ffreader.clear_duration_filter();
        self.ldc().last_error_count = 0;
        Ok(())
    }

    // LDC1612._finish_measurements
    #[optimize(size)]
    pub fn ldc_finish_measurements(&mut self) -> CResult {
        // Halt bulk reading
        self.ldc_query_cmd(0, true)?;
        self.ldc().ffreader.clear_queue();
        log::info(&format!("LDC1612 finished '{}' measurements", self.ldc().name));
        Ok(())
    }

    // FixedFreqReader._update_clock (query_status_ldc1612)
    #[optimize(size)]
    fn ldc_update_clock(&mut self, is_reset: bool) -> CResult {
        let m = self.ldc_mcu()?;
        let oid = self.ldc().chip.oid.get().expect("ldc1612 oid") as i64;
        let cmd = live_m::encode(&m, QUERY_STATUS_LDC1612, &[oid]).map_err(internal)?;
        let cq = self.ldc().i2c.cq.clone();
        let mi = self.ldc().mcu;
        let params = live_m::query(self, mi, vec![cmd], "sensor_bulk_status", Some(oid), Some(&cq), 0, 0).map_err(cerr)?;
        let f = |k: &str| params.int(k).unwrap_or(0);
        let st = Status {
            mcu_clock: m.clocksync.clock32_to_clock64(f("clock") as u32) as i64,
            query_ticks: f("query_ticks"),
            next_sequence: f("next_sequence"),
            buffered: f("buffered"),
            possible_overflows: f("possible_overflows"),
        };
        let ticks_5us = m.seconds_to_clock(0.000005);
        self.ldc().ffreader.update_clock(st, ticks_5us, is_reset);
        Ok(())
    }

    // LDC1612._process_batch (FixedFreqReader.pull_samples,
    // _convert_samples, EddyCalibration.apply_calibration)
    #[optimize(size)]
    pub fn ldc_process_batch(&mut self) -> Result<Option<Rc<Batch>>, CommandError> {
        self.ldc_update_clock(false)?;
        let m = self.ldc_mcu()?;
        let raw_samples = self.ldc().ffreader.pull_queue();
        let samples = self.ldc().ffreader.samples_of(&raw_samples, |c| m.clocksync.clock_to_print_time(c), |d| u32::from_be_bytes([d[0], d[1], d[2], d[3]]))?;
        let samples = self.ldc_convert_samples(&samples);
        if samples.is_empty() {
            return Ok(None);
        }
        // EddyCalibration.apply_calibration: get_temperature() once, each
        // frequency adjusted to the calibration's temperature
        let drift = self.drift_view();
        let e = self.eddy();
        let adj = |f: f64| drift.as_ref().map_or(f, |v| v.adjust_freq(f, v.cur_temp));
        let data: Vec<[f64; 4]> = samples.iter().map(|&(t, f)| [t, f, apply_calibration(&e.cal_freqs, &e.cal_zpos, adj(f)), 0.]).collect();
        // the dict as the API sends it: (time, frequency, z) tuples
        let raw = e.ldc.bulk.client_cbs.iter().any(|c| matches!(c, Client::Web(_))).then(|| {
            let rows = data.iter().map(|d| PyVal::Tuple(vec![PyVal::Float(d[0]), PyVal::Float(d[1]), PyVal::Float(d[2])])).collect();
            PyVal::dict(vec![
                ("data", PyVal::List(rows)),
                ("errors", PyVal::Int(e.ldc.last_error_count as i128)),
                ("overflows", PyVal::Int(e.ldc.ffreader.last_overflows as i128)),
            ])
        });
        let (errors, overflows) = (e.ldc.last_error_count, e.ldc.ffreader.last_overflows);
        Ok(Some(Rc::new(Batch { data, errors, overflows, raw })))
    }

    // LDC1612._convert_samples: (round(ptime, 6), round(freq_conv*mv, 3))
    #[optimize(size)]
    fn ldc_convert_samples(&mut self, samples: &[(f64, u32)]) -> Vec<(f64, f64)> {
        let freq_conv = self.ldc().freq_conv;
        let mut errors: Vec<(String, i64)> = Vec::new();
        let mut log_once = |msg: String| match errors.iter_mut().find(|(m, _)| *m == msg) {
            Some(e) => e.1 += 1,
            None => errors.push((msg, 1)),
        };
        let mut out = Vec::with_capacity(samples.len());
        for &(ptime, val) in samples {
            let mv = val & 0x0fffffff;
            if val > 0x03ffffff || val == 0 {
                self.ldc().last_error_count += 1;
                if (val >> 16) & 0xffff == 0xffff {
                    // Encoded error from sensor_ldc1612.c
                    let code = (val & 0xffff) as i64;
                    let msg = self.ldc().chip.sensor_errors.borrow().iter().find(|(v, _)| *v == code).map(|(_, k)| k.clone());
                    log_once(msg.unwrap_or_else(|| "Unknown ldc1612 error".to_string()));
                    continue;
                }
                let error_bits = (val >> 28) & 0x0f;
                if error_bits & 0x8 != 0 || mv == 0 {
                    log_once("Frequency under valid range".to_string());
                }
                if error_bits & 0x4 != 0 || mv > 0x3ffffff {
                    let ty = if error_bits & 0x4 != 0 { "hard" } else { "soft" };
                    log_once(format!("Frequency over valid {ty} range"));
                }
                if error_bits & 0x2 != 0 {
                    log_once("Conversion Watchdog timeout".to_string());
                }
                if error_bits & 0x1 != 0 {
                    log_once("Amplitude Low/High warning".to_string());
                }
            }
            out.push((py::round_ndigits(ptime, 6), py::round_ndigits(freq_conv * mv as f64, 3)));
        }
        let name = self.ldc().name.clone();
        for (msg, n) in errors {
            log::error(&format!("{name}: {msg} ({n})"));
        }
        out
    }

    /// LDC1612.add_client (BatchBulkHelper.add_client)
    #[optimize(size)]
    fn ldc_add_client(&mut self, client: Client) -> CResult {
        self.bulk_add_client(Owner::Ldc, client)
    }

    /// The ldc1612/dump_ldc1612 endpoint
    #[optimize(size)]
    pub fn ldc_dump_endpoint(&mut self, req: &mut crate::webhooks::request::WebRequest) -> Result<(), crate::webhooks::WebErr> {
        let sensor = req.get("sensor", None, None)?;
        let ok = self.is_eddy() && matches!(&sensor, PyVal::Str(s) if *s == self.ldc().name);
        if !ok {
            return Err(crate::webhooks::WebErr::Command("kiln-host: no ldc1612 for this sensor".into()));
        }
        self.bulk_add_api_client(Owner::Ldc, req)
    }

    // DriveCurrentCalibrate.cmd_LDC_CALIBRATE
    #[optimize(size)]
    fn cmd_ldc_calibrate(&mut self) -> CResult {
        let client = Rc::new(RefCell::new(Collect { msgs: Vec::new(), finished: false, keep: false }));
        self.ldc_add_client(Client::Collect(client.clone()))?;
        toolhead::dwell(self, 0.100);
        toolhead::wait_moves(self);
        let old_config = self.ldc_read_reg(REG_CONFIG)?;
        self.ldc_set_reg(REG_CONFIG, 0x001 | (1 << 9), 0)?;
        toolhead::wait_moves(self);
        toolhead::dwell(self, 0.100);
        toolhead::wait_moves(self);
        let reg_drive_current0 = self.ldc_read_reg(REG_DRIVE_CURRENT0)?;
        self.ldc_set_reg(REG_CONFIG, old_config, 0)?;
        client.borrow_mut().finished = true;
        // Report found value to user
        let drive_cur = (reg_drive_current0 >> 6) & 0x1f;
        let name = self.eddy().name.clone();
        self.respond_info(
            &format!("{name}: reg_drive_current: {drive_cur}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer."),
            true,
        );
        self.configfile_set(&name, "reg_drive_current", &drive_cur.to_string());
        Ok(())
    }

    // ---- EddyGatherSamples ----

    /// EddyGatherSamples.__init__ (the sensor's client)
    #[optimize(size)]
    fn eddy_new_gather(&mut self) -> Result<Rc<RefCell<Gather>>, CommandError> {
        let g = Rc::new(RefCell::new(Gather::default()));
        self.ldc_add_client(Client::Gather(g.clone()))?;
        Ok(g)
    }

    // EddyGatherSamples._add_sensor_message
    #[optimize(size)]
    pub fn eddy_gather_message(&mut self, g: &Rc<RefCell<Gather>>, msg: &Rc<Batch>) -> Result<bool, CommandError> {
        {
            let mut gb = g.borrow_mut();
            if gb.need_stop {
                gb.msgs.clear();
                return Ok(false);
            }
            gb.msgs.push(msg.clone());
        }
        self.eddy_check_sensor_messages(g)?;
        Ok(true)
    }

    // EddyGatherSamples._check_sensor_messages
    #[optimize(size)]
    fn eddy_check_sensor_messages(&mut self, g: &Rc<RefCell<Gather>>) -> CResult {
        loop {
            let (kind, start, end) = {
                let gb = g.borrow();
                let (Some(last), Some(r)) = (gb.msgs.last(), gb.requests.front()) else { break };
                if last.data[last.data.len() - 1][0] < r.end {
                    break;
                }
                (r.kind, r.start, r.end)
            };
            let measures = g.borrow_mut().pull_measurements(start, end);
            // Call analysis callback to process measurements (errors are
            // deferred to pull_probed)
            let res = match self.eddy_analyze(kind, &measures, start, end) {
                Ok(r) => Ok(r),
                Err(e) if !is_internal(&e) => Err(e.0),
                Err(e) => return Err(e),
            };
            let mut gb = g.borrow_mut();
            gb.results.push(res);
            gb.requests.pop_front();
        }
        Ok(())
    }

    #[optimize(size)]
    fn eddy_analyze(&mut self, kind: ReqKind, measures: &[[f64; 4]], start: f64, end: f64) -> Result<ProbeResult, CommandError> {
        match kind {
            ReqKind::Avg { toolhead_pos, offsets } => self.eddy_results_from_avg(measures, &toolhead_pos, offsets),
            ReqKind::Pullback => self.eddy_analyze_pullback(measures, start, end),
            ReqKind::Scan { pos_time } => {
                // EddyScanningProbe._analyze_scan
                let toolhead_pos = self.eddy_lookup_toolhead_pos(pos_time);
                let offsets = (self.eddy().x_offset, self.eddy().y_offset);
                self.eddy_results_from_avg(measures, &toolhead_pos, offsets)
            }
        }
    }

    // EddyGatherSamples.add_probe_request
    #[optimize(size)]
    fn eddy_add_probe_request(&mut self, g: &Rc<RefCell<Gather>>, kind: ReqKind, start: f64, end: f64) -> CResult {
        g.borrow_mut().requests.push_back(Req { kind, start, end });
        self.eddy_check_sensor_messages(g)
    }

    // EddyGatherSamples.pull_probed (_await_sensor_messages)
    #[optimize(size)]
    fn eddy_pull_probed(&mut self, g: &Rc<RefCell<Gather>>) -> Result<Vec<ProbeResult>, CommandError> {
        let m = self.ldc_mcu()?;
        loop {
            let Some(end_time) = g.borrow().requests.front().map(|r| r.end) else { break };
            let systime = self.monotonic();
            let est_print_time = m.estimated_print_time(systime);
            if est_print_time > end_time + 1.0 {
                return Err(cerr("probe_eddy_current sensor outage"));
            }
            self.pause(systime + 0.010);
        }
        let mut gb = g.borrow_mut();
        let mut results = Vec::new();
        for r in &gb.results {
            match r {
                Ok(p) => results.push(*p),
                Err(m) => return Err(cerr(m.clone())),
            }
        }
        gb.results.clear();
        Ok(results)
    }

    // probe_eddy_current.probe_results_from_avg
    #[optimize(size)]
    fn eddy_results_from_avg(&mut self, measures: &[[f64; 4]], toolhead_pos: &[f64], offsets: (f64, f64)) -> Result<ProbeResult, CommandError> {
        if measures.is_empty() {
            return Err(cerr("Unable to obtain probe_eddy_current sensor readings"));
        }
        // Determine average of measurements
        let freqs: Vec<f64> = measures.iter().map(|m| m[1]).collect();
        let freq_avg = py::sum(&freqs) / measures.len() as f64;
        // Determine height associated with frequency
        let sensor_z = self.eddy_freq_to_height(freq_avg);
        if sensor_z <= -OUT_OF_RANGE || sensor_z >= OUT_OF_RANGE {
            return Err(cerr("probe_eddy_current sensor not in valid range"));
        }
        Ok(create_probe_result(toolhead_pos, (offsets.0, offsets.1, sensor_z)))
    }

    // EddyTap._lookup_toolhead_pos / EddyScanningProbe._lookup_toolhead_pos
    #[optimize(size)]
    fn eddy_lookup_toolhead_pos(&self, pos_time: f64) -> [f64; 3] {
        let w = self.w.borrow();
        let mut rail_pos = [0.; 3];
        for (i, r) in self.rails.iter().enumerate().take(3) {
            let s = w.stepper_by_name(&r.name).expect("a rail's stepper has its name");
            let st = &w.steppers[s];
            let mcu = w.mcus[st.mcu].mcu.as_ref().expect("MCU connected");
            let clock = mcu.clocksync.print_time_to_clock(pos_time);
            rail_pos[i] = st.mcu_to_commanded_position(st.sc.find_past_position(clock as u64));
        }
        self.mh.th.kin.calc_position(rail_pos)
    }

    // ---- sessions ----

    // EddyParameterHelper.get_probe_params
    #[optimize(size)]
    pub fn eddy_probe_params(&mut self, gcmd: &GCodeCommand) -> Result<Option<ProbeParams>, CommandError> {
        let method = kiln_config::py::lower(&gcmd.get("METHOD", Some(""))?.unwrap());
        if !["scan", "rapid_scan", "tap"].contains(&method.as_str()) {
            return Ok(None);
        }
        let probe_speed = gcmd.get_float("PROBE_SPEED", Some(Some(5.0)), Check::above(0.))?.unwrap();
        let lift_speed = gcmd.get_float("LIFT_SPEED", Some(Some(5.0)), Check::above(0.))?.unwrap();
        let samples = gcmd.get_int("SAMPLES", Some(Some(1)), Check { minval: Some(Num::I(1)), ..Check::NONE })?.unwrap();
        let samples_tolerance = gcmd.get_float("SAMPLES_TOLERANCE", Some(Some(0.100)), Check::minval(0.))?.unwrap();
        let retries = gcmd.get_int("SAMPLES_TOLERANCE_RETRIES", Some(Some(0)), Check { minval: Some(Num::I(0)), ..Check::NONE })?.unwrap();
        let samples_result = gcmd.get("SAMPLES_RESULT", Some("average"))?.unwrap();
        Ok(Some(ProbeParams {
            probe_speed,
            lift_speed,
            samples: py::int_to_i64(samples),
            sample_retract_dist: 0.,
            samples_tolerance,
            samples_tolerance_retries: py::int_to_i64(retries),
            samples_result,
        }))
    }

    /// PrinterEddyProbe.get_offsets(gcmd)
    #[optimize(size)]
    pub fn eddy_offsets(&mut self, gcmd: Option<&GCodeCommand>) -> Result<(f64, f64, f64), CommandError> {
        if let Some(g) = gcmd
            && kiln_config::py::lower(&g.get("METHOD", Some(""))?.unwrap()) == "tap"
        {
            return Ok((0., 0., 0.));
        }
        Ok((self.eddy().x_offset, self.eddy().y_offset, 0.))
    }

    /// PrinterEddyProbe.start_probe_session's choice (METHOD)
    #[optimize(size)]
    pub fn eddy_method(gcmd: &GCodeCommand) -> Result<Method, CommandError> {
        let method = kiln_config::py::lower(&gcmd.get("METHOD", Some("automatic"))?.unwrap());
        Ok(match method.as_str() {
            "scan" | "rapid_scan" => Method::Scan,
            "tap" => Method::Tap,
            _ => Method::Descend,
        })
    }

    /// The start_session_cb of eddy_descend_session / eddy_tap_session
    #[optimize(size)]
    pub fn eddy_hw_start(&mut self, m: Method, gcmd: &GCodeCommand) -> CResult {
        match m {
            Method::Descend => {
                // EddyDescend.start_probe_session
                self.eddy_verify_calibrated()?;
                self.eddy_prep_trigger_analog()?;
            }
            Method::Tap => self.eddy_prep_trigger_analog_tap(gcmd)?,
            Method::Scan => unreachable!(),
        }
        let g = self.eddy_new_gather()?;
        self.eddy().gathers[m.idx()] = Some(g);
        Ok(())
    }

    /// EddyDescend / EddyTap.end_probe_session
    #[optimize(size)]
    pub fn eddy_hw_end(&mut self, m: Method) {
        if let Some(g) = self.eddy().gathers[m.idx()].take() {
            g.borrow_mut().need_stop = true;
        }
    }

    // EddyDescend._prep_trigger_analog
    #[optimize(size)]
    fn eddy_prep_trigger_analog(&mut self) -> CResult {
        let ta = self.eddy().ta.clone();
        *ta.sos.design.borrow_mut() = None;
        ta.sos.set_offset_scale(0, 1., false);
        ta.set_raw_range(0, MAX_VALID_RAW_VALUE);
        let descend_z = self.eddy().descend_z;
        let trigger_freq = self.eddy_height_to_freq(descend_z)?;
        // LDC1612.convert_frequency_to_raw
        let conv_freq = (trigger_freq / self.ldc().freq_conv + 0.5) as i64;
        ta.set_trigger("gt", conv_freq);
        Ok(())
    }

    // EddyTap._prep_trigger_analog_tap
    #[optimize(size)]
    fn eddy_prep_trigger_analog_tap(&mut self, gcmd: &GCodeCommand) -> CResult {
        let def = self.eddy().tap_threshold;
        let tap_threshold = gcmd.get_float("TAP_THRESHOLD", Some(Some(def)), Check::above(0.))?.unwrap();
        if tap_threshold == 0. {
            return Err(cerr("Tap not configured"));
        }
        let params = self.probe_params(gcmd)?;
        // Setup mcu filter (scale internal values to milli-hz)
        let ta = self.eddy().ta.clone();
        *ta.sos.design.borrow_mut() = Some(eddy_tap_design());
        const FRAC_HZ: f64 = 1000.;
        let s = FRAC_HZ * (1. * self.ldc().freq_conv);
        ta.sos.set_offset_scale(0, s, true);
        ta.set_raw_range(0, MAX_VALID_RAW_VALUE);
        // Set mcu trigger to tap_threshold
        let adj_thresh = tap_threshold * params.probe_speed / DATA_RATE;
        let samp_thresh = (FRAC_HZ * adj_thresh + 0.5) as i64;
        ta.set_trigger("diff_peak_gt", samp_thresh);
        self.eddy().current_tap_threshold = tap_threshold;
        Ok(())
    }

    /// run_probe and pull_probed_results()[0] of the descend or tap
    /// session (SampleAveragingHelper._probe's hw part)
    #[optimize(size)]
    pub fn eddy_hw_run(&mut self, m: Method, gcmd: &GCodeCommand) -> Result<ProbeResult, CommandError> {
        match m {
            Method::Descend => self.eddy_descend_run(gcmd)?,
            Method::Tap => self.eddy_tap_run(gcmd)?,
            Method::Scan => unreachable!(),
        }
        let g = self.eddy().gathers[m.idx()].clone().expect("a probe session");
        let r = self.eddy_pull_probed(&g)?;
        r.first().copied().ok_or_else(|| internal("IndexError: list index out of range"))
    }

    // EddyDescend.run_probe
    #[optimize(size)]
    fn eddy_descend_run(&mut self, gcmd: &GCodeCommand) -> CResult {
        let mut pos = self.mh.th.get_position();
        pos[2] = self.eddy().z_min_position;
        let speed = self.probe_params(gcmd)?.probe_speed;
        // Perform probing move
        let first_home = gcmd.command == "G28" && gcmd.get_command_parameters().get("HOME_ATTEMPT_NUM").map(String::as_str) == Some("1");
        let e = self.probe_endstop();
        self.probing_move(e, &pos, speed, !first_home)?;
        // Extract samples
        let start_time = self.eddy().ta.get_last_trigger_time() + 0.050;
        let end_time = start_time + 0.100;
        let tp = self.mh.th.get_position();
        let offsets = (self.eddy().x_offset, self.eddy().y_offset);
        let g = self.eddy().gathers[Method::Descend.idx()].clone().expect("a descend session");
        self.eddy_add_probe_request(&g, ReqKind::Avg { toolhead_pos: [tp[0], tp[1], tp[2]], offsets }, start_time, end_time)
    }

    // EddyTap.run_probe
    #[optimize(size)]
    fn eddy_tap_run(&mut self, gcmd: &GCodeCommand) -> CResult {
        let mut pos = self.mh.th.get_position();
        pos[2] = self.eddy().z_min_position;
        let params = self.probe_params(gcmd)?;
        let lift_dist = gcmd.get_float("SAMPLE_RETRACT_DIST", Some(Some(4.)), Check::above(0.))?.unwrap();
        // Perform probing move
        let e = self.probe_endstop();
        self.probing_move(e, &pos, params.probe_speed, true)?;
        // Perform lifting move
        let mut haltpos = self.mh.th.get_position();
        haltpos[2] += lift_dist;
        let retract_start_time = self.mh.th.get_last_move_time();
        let coord: Vec<Option<f64>> = haltpos.iter().map(|&v| Some(v)).collect();
        self.toolhead_manual_move(&coord, params.lift_speed)?;
        // Extract retract samples
        let start_time = retract_start_time - 0.010;
        let end_time = retract_start_time + 0.150;
        let g = self.eddy().gathers[Method::Tap.idx()].clone().expect("a tap session");
        self.eddy_add_probe_request(&g, ReqKind::Pullback, start_time, end_time)
    }

    // EddyTap._validate_samples_time
    #[optimize(size)]
    fn eddy_validate_samples_time(&mut self, measures: &[[f64; 4]], start_time: f64, end_time: f64) -> CResult {
        if measures.len() < 2 {
            return Err(cerr("Unable to obtain probe_eddy_current sensor readings"));
        }
        let mut ts = vec![start_time];
        ts.extend(measures.iter().map(|m| m[0]));
        ts.push(end_time);
        let tdiffs: Vec<f64> = (1..ts.len()).map(|i| ts[i] - ts[i - 1]).collect();
        let tmax = py::max_of(&tdiffs);
        let tmin = py::min_of(&tdiffs[1..tdiffs.len() - 1]);
        let cycle_time = 1.0 / DATA_RATE;
        if tmax > cycle_time * 1.25 {
            return Err(cerr(format!("Eddy: Gaps in the data: {} > {}", py::fmt_f(tmax, 3), py::fmt_f(cycle_time * 1.25, 3))));
        }
        if tmin < cycle_time * 0.75 {
            return Err(cerr(format!("Eddy: CLKIN frequency too low: {} < {}", py::fmt_f(tmin, 3), py::fmt_f(cycle_time * 0.75, 3))));
        }
        Ok(())
    }

    // EddyTap._analyze_pullback
    #[optimize(size)]
    fn eddy_analyze_pullback(&mut self, measures: &[[f64; 4]], start_time: f64, end_time: f64) -> Result<ProbeResult, CommandError> {
        let detect = |msg: String| cerr(format!("Unable to detect tap: {msg}"));
        self.eddy().last_tap = None;
        self.eddy_validate_samples_time(measures, start_time, end_time)?;
        // Correlate measurements to toolhead position at time of measurement
        let data: Vec<(f64, [f64; 3])> = measures.iter().map(|m| (m[1], self.eddy_lookup_toolhead_pos(m[0]))).collect();
        self.pause(0.);
        let min_z = data[0].1[2];
        let max_z = data[data.len() - 1].1[2];
        if max_z - min_z < 0.350 {
            return Err(detect(format!("insufficient lift ({} vs {})", py::fmt_f(max_z - min_z, 6), py::fmt_f(0.350, 6))));
        }
        // Find best fit for extracted measurements
        let coeffs = find_best_fit(&data)?;
        let [z_contact, _freq_contact, depress_slope, slope, slope2] = coeffs;
        self.eddy().last_tap = Some((false, z_contact - min_z, coeffs));
        self.pause(0.);
        let contact_slope_delta = depress_slope - slope;
        let cur = self.eddy().current_tap_threshold;
        if contact_slope_delta < cur {
            return Err(detect(format!(
                "no contact found at z={} (slope delta {} vs {})",
                py::fmt_f(min_z, 3),
                py::fmt_f(contact_slope_delta, 6),
                py::fmt_f(cur, 6)
            )));
        }
        if slope >= 0. || slope2 < 0. {
            return Err(detect(format!("invalid free air slope (s={} s2={})", py::fmt_f(slope, 6), py::fmt_f(slope2, 6))));
        }
        if z_contact - min_z < 0.030 || z_contact - min_z > 0.250 {
            return Err(detect(format!(
                "invalid depress distance ({} vs {}:{})",
                py::fmt_f(z_contact - min_z, 6),
                py::fmt_f(0.030, 6),
                py::fmt_f(0.250, 6)
            )));
        }
        self.eddy().last_tap = Some((true, z_contact - min_z, coeffs));
        // Report probe position
        let mut trig_idx = data.len() - 1;
        while trig_idx > 0 && data[trig_idx - 1].1[2] > z_contact {
            trig_idx -= 1;
        }
        let trig_pos = data[trig_idx].1;
        let adj_z_contact = z_contact - self.eddy().tap_z_offset;
        Ok(ProbeResult { bed_x: trig_pos[0], bed_y: trig_pos[1], bed_z: adj_z_contact, test_x: trig_pos[0], test_y: trig_pos[1], test_z: trig_pos[2] })
    }

    // EddyScanningProbe.start_probe_session
    #[optimize(size)]
    pub fn eddy_scan_start(&mut self, gcmd: &GCodeCommand) -> CResult {
        self.eddy_verify_calibrated()?;
        let g = self.eddy_new_gather()?;
        self.eddy().gathers[Method::Scan.idx()] = Some(g);
        let sample_time = gcmd.get_float("SAMPLE_TIME", Some(Some(0.100)), Check::above(0.0))?.unwrap();
        self.eddy().sample_time = sample_time;
        self.eddy().is_rapid = kiln_config::py::lower(&gcmd.get("METHOD", Some("scan"))?.unwrap()) == "rapid_scan";
        Ok(())
    }

    // EddyScanningProbe.run_probe
    #[optimize(size)]
    pub fn eddy_scan_run(&mut self) -> CResult {
        if self.eddy().is_rapid {
            // toolhead.register_lookahead_callback(self._rapid_lookahead_cb)
            let rapid = self.eddy().rapid.clone();
            if !rapid.borrow().hooked {
                rapid.borrow_mut().hooked = true;
                let r2 = rapid.clone();
                self.mh.th.lookahead_hooks.push(Box::new(move |id, print_time| r2.borrow_mut().lookahead_cb(id, print_time)));
            }
            {
                let mut r = rapid.borrow_mut();
                r.gather = self.eddy().gathers[Method::Scan.idx()].clone();
                r.sample_time = self.eddy().sample_time;
            }
            let id = super::pkg_o::next_cb_id(self);
            rapid.borrow_mut().ids.push(id);
            self.mh.th.register_lookahead_callback(id);
            return Ok(());
        }
        let printtime = self.mh.th.get_last_move_time();
        let sample_time = self.eddy().sample_time;
        toolhead::dwell(self, 0.050 + sample_time);
        let start_time = printtime + 0.050;
        let end_time = start_time + sample_time;
        let g = self.eddy().gathers[Method::Scan.idx()].clone().expect("a scan session");
        self.eddy_add_probe_request(&g, ReqKind::Scan { pos_time: start_time }, start_time, end_time)
    }

    // EddyScanningProbe.pull_probed_results
    #[optimize(size)]
    pub fn eddy_scan_pull(&mut self) -> Result<Vec<ProbeResult>, CommandError> {
        if self.eddy().is_rapid {
            // Flush lookahead (so all lookahead callbacks are invoked)
            self.mh.th.get_last_move_time();
        }
        let g = self.eddy().gathers[Method::Scan.idx()].clone().expect("a scan session");
        let results = self.eddy_pull_probed(&g)?;
        // Allow axis_twist_compensation to update results
        results.into_iter().map(|r| self.axis_twist_update(r)).collect()
    }

    /// EddyScanningProbe.end_probe_session
    #[optimize(size)]
    pub fn eddy_scan_end(&mut self) -> CResult {
        match self.eddy().gathers[Method::Scan.idx()].take() {
            Some(g) => {
                g.borrow_mut().need_stop = true;
                self.eddy().rapid.borrow_mut().gather = None;
                Ok(())
            }
            None => Err(internal("AttributeError: 'NoneType' object has no attribute 'finish'")),
        }
    }

    /// EddyScanningProbe._handle_command_error
    #[optimize(size)]
    pub fn eddy_scan_handle_command_error(&mut self) {
        if self.eddy().gathers[Method::Scan.idx()].is_some() {
            let _ = self.eddy_scan_end();
            if self.eddy().cur == Some(Method::Scan) {
                self.eddy().cur = None;
            }
        }
    }

    // ---- commands ----

    /// The probe_eddy_current commands (probe.rs's command)
    #[optimize(size)]
    pub fn eddy_command(&mut self, name: &str, gcmd: &GCodeCommand) -> Option<CResult> {
        Some(match name {
            "PROBE_EDDY_CURRENT_CALIBRATE" => self.cmd_eddy_calibrate(gcmd),
            "PROBE_EDDY_CURRENT_TAP_CALIBRATE" => self.cmd_tap_calibrate(gcmd),
            "LDC_CALIBRATE_DRIVE_CURRENT" => self.cmd_ldc_calibrate(),
            "Z_OFFSET_APPLY_PROBE" => self.cmd_eddy_z_offset_apply_probe(gcmd),
            "QUERY_PROBE" => Err(cerr("Probe does not support QUERY_PROBE")),
            _ => return None,
        })
    }

    // EddyCalibrationTool._save_calibration
    #[optimize(size)]
    fn eddy_save_calibration(&mut self, z_freq_pairs: &[(f64, f64)]) {
        self.respond_info("The SAVE_CONFIG command will update the printer config file\nand restart the printer.", true);
        let mut cal_contents: Vec<String> = Vec::new();
        for (i, (pos, freq)) in z_freq_pairs.iter().enumerate() {
            if i % 3 == 0 {
                cal_contents.push("\n".into());
            }
            cal_contents.push(format!("{}:{}", py::fmt_f(*pos, 6), py::fmt_f(*freq, 3)));
            cal_contents.push(",".into());
        }
        cal_contents.pop();
        let name = self.eddy().name.clone();
        self.configfile_set(&name, "calibrate", &cal_contents.concat());
    }

    // EddyCalibrationTool.cmd_EDDY_CALIBRATE
    #[optimize(size)]
    fn cmd_eddy_calibrate(&mut self, gcmd: &GCodeCommand) -> CResult {
        let probe_speed = gcmd.get_float("PROBE_SPEED", Some(Some(5.)), Check::above(0.))?.unwrap();
        self.eddy().cal_probe_speed = probe_speed;
        // Start manual probe
        self.manual_probe_helper(gcmd, super::manual_probe::Finalize::EddyCalibrate)
    }

    // EddyCalibrationTool.post_manual_probe
    #[optimize(size)]
    pub fn eddy_post_manual_probe(&mut self, mpresult: Option<ProbeResult>) -> CResult {
        let Some(mp) = mpresult else {
            // Manual Probe was aborted
            return Ok(());
        };
        let speed = self.eddy().cal_probe_speed;
        let mut curpos = [mp.bed_x, mp.bed_y, mp.bed_z];
        let mv = |h: &mut Host, c: &[f64; 3]| h.toolhead_manual_move(&[Some(c[0]), Some(c[1]), Some(c[2])], speed);
        // Move away from the bed
        let probe_calibrate_z = curpos[2];
        curpos[2] += 5.;
        mv(self, &curpos)?;
        // Move sensor over nozzle position
        let (x_offset, y_offset, _) = self.eddy_offsets(None)?;
        curpos[0] -= x_offset;
        curpos[1] -= y_offset;
        mv(self, &curpos)?;
        // Descend back to bed
        curpos[2] -= 5. - 0.050;
        mv(self, &curpos)?;
        // Perform calibration movement and capture
        let cal = self.eddy_do_calibration_moves(speed)?;
        // Calculate each sample position average and variance
        let positions_raw = calc_freqs(&cal);
        // Fix Z position offset
        let mut positions: Vec<(f64, (f64, f64, usize))> = Vec::new();
        for (k, v) in positions_raw {
            let k = k - probe_calibrate_z;
            match positions.iter_mut().find(|(p, _)| *p == k) {
                Some(e) => e.1 = v,
                None => positions.push((k, v)),
            }
        }
        let filtered = self.eddy_validate_calibration_data(positions)?;
        if filtered.len() <= 8 {
            return Err(cerr("Failed calibration - No usable data"));
        }
        let z_freq_pairs: Vec<(f64, f64)> = filtered.iter().map(|f| (f.0, f.1)).collect();
        self.eddy_save_calibration(&z_freq_pairs);
        Ok(())
    }

    // EddyCalibrationTool.do_calibration_moves: {kin z: [freq, ...]} in
    // insertion order
    #[optimize(size)]
    fn eddy_do_calibration_moves(&mut self, move_speed: f64) -> Result<Vec<(f64, Vec<f64>)>, CommandError> {
        // Start data collection
        let client = Rc::new(RefCell::new(Collect { msgs: Vec::new(), finished: false, keep: true }));
        self.ldc_add_client(Client::Collect(client.clone()))?;
        toolhead::dwell(self, 1.);
        self.drift_note_z_calibration_start();
        // Move to each 40um position
        let max_z = 4.0;
        let samp_dist = 0.040;
        let n = (max_z / samp_dist) as i64 + 1;
        let start_pos = self.mh.th.get_position();
        let mut times: Vec<(f64, f64, f64)> = Vec::new();
        for i in 0..n {
            let zpos = i as f64 * samp_dist;
            // Move to next position (always descending to reduce backlash)
            let mut hop_pos = start_pos.clone();
            hop_pos[2] += zpos + 0.500;
            let c: Vec<Option<f64>> = hop_pos.iter().map(|&v| Some(v)).collect();
            self.toolhead_manual_move(&c, move_speed)?;
            let mut next_pos = start_pos.clone();
            next_pos[2] += zpos;
            let c: Vec<Option<f64>> = next_pos.iter().map(|&v| Some(v)).collect();
            self.toolhead_manual_move(&c, move_speed)?;
            // Note sample timing
            let start_query_time = self.mh.th.get_last_move_time() + 0.050;
            let end_query_time = start_query_time + 0.100;
            toolhead::dwell(self, 0.200);
            // Find Z position based on actual commanded stepper position
            toolhead::flush_step_generation(self)?;
            let kin_pos = {
                let w = self.w.borrow();
                let mut rail_pos = [0.; 3];
                for (k, r) in self.rails.iter().enumerate().take(3) {
                    let s = w.stepper_by_name(&r.name).expect("a rail's stepper has its name");
                    rail_pos[k] = w.steppers[s].get_commanded_position();
                }
                self.mh.th.kin.calc_position(rail_pos)
            };
            times.push((start_query_time, end_query_time, kin_pos[2]));
        }
        toolhead::dwell(self, 1.0);
        toolhead::wait_moves(self);
        self.drift_note_z_calibration_finish();
        // Finish data collection
        client.borrow_mut().finished = true;
        // Correlate query responses
        let mut cal: Vec<(f64, Vec<f64>)> = Vec::new();
        let mut step = 0;
        for msg in &client.borrow().msgs {
            for d in &msg.data {
                let (query_time, freq) = (d[0], d[1]);
                // Add to step tracking
                while step < times.len() && query_time > times[step].1 {
                    step += 1;
                }
                if step < times.len() && query_time >= times[step].0 {
                    let z = times[step].2;
                    match cal.iter_mut().find(|(k, _)| *k == z) {
                        Some(e) => e.1.push(freq),
                        None => cal.push((z, vec![freq])),
                    }
                }
            }
        }
        if cal.len() != times.len() {
            return Err(cerr("Failed calibration - incomplete sensor data"));
        }
        Ok(cal)
    }

    // EddyCalibrationTool.validate_calibration_data: (pos, freq_avg,
    // mad_hz, mad_mm) per position kept
    #[optimize(size)]
    fn eddy_validate_calibration_data(&mut self, positions: Vec<(f64, (f64, f64, usize))>) -> Result<Vec<(f64, f64, f64, f64)>, CommandError> {
        let mut last_freq = 40000000.;
        let (mut last_pos, mut last_mad) = (0., 0.);
        let mut filtered = Vec::new();
        let (mut mad_hz_total, mut mad_mm_total) = (0., 0.);
        let mut samples_count = 0;
        // sorted(positions.items()): the positions are dict keys (unique),
        // so the order is the positions' (sorted through (pos, index))
        let mut order: Vec<(f64, f64)> = positions.iter().enumerate().map(|(i, p)| (p.0, i as f64)).collect();
        py::sort_float_pairs(&mut order);
        for (pos, (freq_avg, mad_hz, count)) in order.iter().map(|o| positions[o.1 as usize]) {
            if freq_avg > last_freq {
                self.respond_info(&format!("Frequency stops decreasing at step {}", py::fmt_f(pos, 3)), true);
                break;
            }
            let diff_mad = (super::probe::py_pow(last_mad, 2.)? + super::probe::py_pow(mad_hz, 2.)?).sqrt();
            // Calculate if samples have a significant difference
            let freq_diff = last_freq - freq_avg;
            last_freq = freq_avg;
            if freq_diff < 2.5 * diff_mad {
                self.respond_info(&format!("Frequency too noisy at step {} -> {}", py::fmt_f(last_pos, 3), py::fmt_f(pos, 3)), true);
                self.respond_info(
                    &format!("Frequency diff: {}, MAD_Hz: {} -> MAD_Hz: {}", py::fmt_f(freq_diff, 3), py::fmt_f(last_mad, 3), py::fmt_f(mad_hz, 3)),
                    true,
                );
                break;
            }
            last_mad = mad_hz;
            let delta_dist = pos - last_pos;
            last_pos = pos;
            let mad_mm = mad_hz * delta_dist / freq_diff;
            filtered.push((pos, freq_avg, mad_hz, mad_mm));
            mad_hz_total += mad_hz;
            mad_mm_total += mad_mm;
            samples_count += count;
        }
        if filtered.is_empty() {
            return Err(internal("ZeroDivisionError: float division by zero"));
        }
        let avg_mad = mad_hz_total / filtered.len() as f64;
        let avg_mad_mm = mad_mm_total / filtered.len() as f64;
        self.respond_info(
            &format!("probe_eddy_current: noise {}mm, MAD_Hz={} in {} queries\n", py::fmt_f(avg_mad_mm, 6), py::fmt_f(avg_mad, 3), samples_count),
            true,
        );
        let freq_list: Vec<f64> = filtered.iter().map(|f| f.1).collect();
        let freq_diff = py::max_of(&freq_list) - py::min_of(&freq_list);
        self.respond_info(&format!("Total frequency range: {} Hz\n", py::fmt_f(freq_diff, 3)), true);
        let mut points: VecDeque<f64> = [0.25, 0.5, 1.0, 2.0, 3.0].into_iter().collect();
        for &(pos, _, mad_hz, mad_mm) in &filtered {
            if let Some(&p0) = points.front()
                && p0 <= pos
            {
                points.pop_front();
                self.respond_info(&format!("z: {} # noise {}mm, MAD_Hz={}\n", py::fmt_f(pos, 3), py::fmt_f(mad_mm, 6), py::fmt_f(mad_hz, 3)), true);
            }
        }
        Ok(filtered)
    }

    // EddyCalibrationTool.cmd_Z_OFFSET_APPLY_PROBE
    #[optimize(size)]
    fn cmd_eddy_z_offset_apply_probe(&mut self, gcmd: &GCodeCommand) -> CResult {
        let offset = self.mh.gm.homing_position[2];
        if offset == 0. {
            self.respond_info("Nothing to do: Z Offset is 0", true);
            return Ok(());
        }
        let name = self.eddy().name.clone();
        if kiln_config::py::lower(&gcmd.get("METHOD", Some(""))?.unwrap()) == "tap" {
            // _save_tap_z_offset (configfile's settings: the value read)
            let tap_z_offset = self.eddy().tap_z_offset;
            let new_calibrate = tap_z_offset - offset;
            self.respond_info(
                &format!(
                    "{name}: tap_z_offset: {}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer.",
                    py::fmt_f(new_calibrate, 3)
                ),
                true,
            );
            self.configfile_set(&name, "tap_z_offset", &py::fmt_f(new_calibrate, 3));
            return Ok(());
        }
        let e = self.eddy();
        let mut pairs: Vec<(f64, f64)> = e.cal_zpos.iter().map(|z| z - offset).zip(e.cal_freqs.iter().copied()).collect();
        py::sort_float_pairs(&mut pairs);
        self.eddy_save_calibration(&pairs);
        Ok(())
    }

    // EddyTapCalibration._analyze_main_calibration
    #[optimize(size)]
    fn eddy_analyze_main_calibration(&mut self) -> Result<Option<Vec<Vec<f64>>>, CommandError> {
        let e = self.eddy();
        if e.cal_freqs.len() < 2 {
            return Ok(None);
        }
        // Find best fit for: freq = c0 + c1*z + c2*z*z
        let (mut eqs, mut ans) = (Vec::new(), Vec::new());
        for (&freq, &z) in e.cal_freqs.iter().zip(&e.cal_zpos) {
            if z <= 0.750 {
                ans.push(vec![freq]);
                eqs.push(vec![1., z, z * z]);
            }
        }
        if eqs.is_empty() {
            return Err(internal("IndexError: list index out of range"));
        }
        Ok(crate::shaper::solve_linear_equations(&eqs, &ans, false))
    }

    // EddyTapCalibration._try_tap
    #[optimize(size)]
    fn eddy_try_tap(&mut self, gcmd: &GCodeCommand, tap_threshold: f64, samples: i64) -> CResult {
        // Create dummy gcmd with SAMPLES=1
        let mut fo = Host::create_gcode_command("", "", Vec::new());
        for (k, v) in gcmd.get_command_parameters().iter() {
            fo.params.insert(k.clone(), v.clone());
        }
        let thr = py::fmt_f(tap_threshold, 3);
        fo.params.insert("METHOD".into(), "tap".into());
        fo.params.insert("TAP_THRESHOLD".into(), thr.clone());
        fo.params.insert("SAMPLES".into(), samples.to_string());
        self.respond_info(&format!("Tap probing with TAP_THRESHOLD={thr} SAMPLES={samples}"), true);
        // Run "tap" probe
        self.probe_start_session(&fo)?;
        self.probe_run(&fo)?;
        let positions = self.probe_pull_results()?;
        self.probe_end_session()?;
        self.respond_info(&format!("Tap probing reports z={}", py::fmt_f(positions[0].bed_z, 6)), true);
        Ok(())
    }

    // EddyTapCalibration.cmd_TAP_CALIBRATE
    #[optimize(size)]
    fn cmd_tap_calibrate(&mut self, gcmd: &GCodeCommand) -> CResult {
        let mc_coeffs = self.eddy_analyze_main_calibration()?;
        let last_tap = self.eddy().last_tap;
        let tap_test = gcmd.get_command_parameters().get("TAP").cloned();
        match tap_test.as_deref() {
            None => {
                // Provide technical information
                let mut msgs = match &mc_coeffs {
                    None => vec!["Main calibration data not available.".to_string(), String::new()],
                    Some(c) => vec![
                        format!("Calibration: f={} s={} q={}", py::fmt_f(c[0][0], 3), py::fmt_f(c[1][0], 3), py::fmt_f(c[2][0], 3)),
                        String::new(),
                    ],
                };
                match last_tap {
                    None => msgs.push("Run tap probe for last tap analysis.".into()),
                    Some((ok, depress_dist, [z_contact, freq_contact, depress_slope, slope, slope2])) => {
                        let contact_slope_delta = depress_slope - slope;
                        msgs.push(format!(
                            "Last tap: z={} f={} s={} q={}",
                            py::fmt_f(z_contact, 6),
                            py::fmt_f(freq_contact, 3),
                            py::fmt_f(slope, 3),
                            py::fmt_f(slope2, 3)
                        ));
                        msgs.push(format!("  depress_dist={} depress_slope={}", py::fmt_f(depress_dist, 6), py::fmt_f(depress_slope, 3)));
                        msgs.push(format!("  contact_slope_delta={}", py::fmt_f(contact_slope_delta, 3)));
                        if !ok {
                            msgs.push(String::new());
                            msgs.push("Warning! Last tap did not succeed.".into());
                        }
                    }
                }
                self.respond_info(&msgs.join("\n"), true);
                Ok(())
            }
            Some("guess") => {
                // Attempt tap based on main calibration
                self.eddy().refine_tap_threshold = None;
                let Some(c) = mc_coeffs else {
                    return Err(cerr("Must complete PROBE_EDDY_CURRENT_CALIBRATE first"));
                };
                self.eddy_try_tap(gcmd, c[1][0] * -0.15, 1)
            }
            Some("refine") => {
                // Attempt tap based on change in slope observed during last tap
                self.eddy().refine_tap_threshold = None;
                let Some((true, _, [_, _, depress_slope, slope, _])) = last_tap else {
                    return Err(cerr("Must complete valid 'tap' probe first"));
                };
                let contact_slope_delta = depress_slope - slope;
                let try_tap_threshold = contact_slope_delta * 0.20;
                let max_safe_threshold = contact_slope_delta * 0.90;
                self.respond_info(&format!("TAP_THRESHOLD tests should remain below {}", py::fmt_f(max_safe_threshold, 3)), true);
                self.eddy_try_tap(gcmd, try_tap_threshold, 1)?;
                self.eddy().refine_tap_threshold = Some(try_tap_threshold);
                Ok(())
            }
            Some("verify") => {
                // Retry tap several times to verify it is stable
                let Some(thr) = self.eddy().refine_tap_threshold else {
                    return Err(cerr("Must complete valid 'refine' step first"));
                };
                self.eddy_try_tap(gcmd, thr, 5)?;
                // _save_tap_threshold
                let name = self.eddy().name.clone();
                self.respond_info(
                    &format!(
                        "{name}: tap_threshold: {}\nThe SAVE_CONFIG command will update the printer config file\nwith the above and restart the printer.",
                        py::fmt_f(thr, 3)
                    ),
                    true,
                );
                self.configfile_set(&name, "tap_threshold", &py::fmt_f(thr, 3));
                Ok(())
            }
            Some(_) => Err(cerr("Please provide a valid TAP parameter")),
        }
    }

    /// PrinterEddyProbe._handle_manual_probe_via_tap (manual_probe's "tap"
    /// method: the AutoProbeHelper's probe callback)
    #[optimize(size)]
    pub fn eddy_manual_probe_via_tap(&mut self, gcmd: &GCodeCommand) -> Result<ProbeResult, CommandError> {
        let mut fo = Host::create_gcode_command("PROBE", "PROBE", Vec::new());
        for (k, v) in gcmd.get_command_parameters().iter() {
            fo.params.insert(k.clone(), v.clone());
        }
        fo.params.insert("METHOD".into(), "tap".into());
        self.probe_start_session(&fo)?;
        self.probe_run(&fo)?;
        let pos = self.probe_pull_results()?[0];
        self.probe_end_session()?;
        Ok(pos)
    }

    /// bed_mesh.RapidScanHelper.perform_rapid_scan (bed_mesh.rs's
    /// BED_MESH_CALIBRATE METHOD=rapid_scan with a probe_eddy_current)
    #[optimize(size)]
    pub fn eddy_perform_rapid_scan(&mut self, gcmd: &mut GCodeCommand, speed_cfg: f64, scan_height_cfg: f64, path: Vec<((f64, f64), bool)>, finalize: fn(&mut Host, Vec<ProbeResult>) -> CResult) -> CResult {
        const MAX_HIT_DIST: f64 = 2.;
        const MM_WIN_SPEED: f64 = 125.;
        let speed = gcmd.get_float("SCAN_SPEED", Some(Some(speed_cfg)), Check::NONE)?.unwrap();
        let scan_height = gcmd.get_float("HORIZONTAL_MOVE_Z", Some(Some(scan_height_cfg)), Check::NONE)?.unwrap();
        self.respond_info(&format!("Beginning rapid surface scan at height {}...", py::fmt_f(scan_height, 2)), true);
        // Scale the hit distance window for speeds lower than 125mm/s
        let scale = py::max2(0., 1. - speed / MM_WIN_SPEED) + 1.;
        let hit_dist = py::min2(MAX_HIT_DIST, scale * speed / MM_WIN_SPEED);
        let half_window = hit_dist / speed;
        self.respond_info(&format!("Sample hit distance +/- {}mm, time window +/- ms {}", py::fmt_f(hit_dist, 4), py::fmt_f(half_window * 1000., 4)), true);
        gcmd.params.insert("SAMPLE_TIME".into(), py::repr(half_window * 2.));
        // _raise_tool
        let mut cur_pos = self.mh.th.get_position();
        if cur_pos[2] < scan_height {
            let lift_speed = self.probe_params(gcmd)?.lift_speed;
            cur_pos[2] = scan_height_cfg + 0.5;
            let c: Vec<Option<f64>> = cur_pos.iter().map(|&v| Some(v)).collect();
            self.toolhead_manual_move(&c, lift_speed)?;
        }
        self.probe_start_session(gcmd)?;
        let offsets = self.eddy_offsets(Some(gcmd))?;
        let mut initial_move = true;
        for (pos, is_probe_pt) in path {
            // _apply_offsets(pos[:2], offsets)
            let p = [Some(pos.0 - offsets.0), Some(pos.1 - offsets.1)];
            self.toolhead_manual_move(&p, speed)?;
            if initial_move {
                initial_move = false;
                // _move_to_scan_height
                let time_window = gcmd.get_float("SAMPLE_TIME", None, Check::NONE)?.unwrap();
                let mut cur_pos = self.mh.th.get_position();
                let pparams = self.probe_params(gcmd)?;
                cur_pos[2] = scan_height + 0.5;
                let c: Vec<Option<f64>> = cur_pos.iter().map(|&v| Some(v)).collect();
                self.toolhead_manual_move(&c, pparams.lift_speed)?;
                cur_pos[2] = scan_height;
                let c: Vec<Option<f64>> = cur_pos.iter().map(|&v| Some(v)).collect();
                self.toolhead_manual_move(&c, pparams.probe_speed)?;
                toolhead::dwell(self, time_window / 2. + 0.01);
            }
            if is_probe_pt {
                self.probe_run(gcmd)?;
            }
        }
        let results = self.probe_pull_results()?;
        self.mh.th.get_last_move_time();
        finalize(self, results)?;
        self.probe_end_session()
    }
}

impl Rapid {
    // EddyScanningProbe._rapid_lookahead_cb: the request goes in; its
    // _check_sensor_messages can't find data for a time not yet reached
    #[optimize(size)]
    fn lookahead_cb(&mut self, id: u64, printtime: f64) -> bool {
        let Some(k) = self.ids.iter().position(|&i| i == id) else { return false };
        self.ids.remove(k);
        let Some(g) = &self.gather else { return true };
        let start_time = printtime - self.sample_time / 2.;
        let end_time = start_time + self.sample_time;
        g.borrow_mut().requests.push_back(Req { kind: ReqKind::Scan { pos_time: printtime }, start: start_time, end: end_time });
        true
    }
}

/// bisect.bisect_right on floats
#[optimize(size)]
fn bisect_right(a: &[f64], x: f64) -> usize {
    let (mut lo, mut hi) = (0, a.len());
    while lo < hi {
        let mid = (lo + hi) / 2;
        if x < a[mid] {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    lo
}

// EddyCalibration.apply_calibration of one frequency: round(zpos, 6)
#[optimize(size)]
fn apply_calibration(cal_freqs: &[f64], cal_zpos: &[f64], adj_freq: f64) -> f64 {
    let pos = bisect_right(cal_freqs, adj_freq);
    let zpos = if pos >= cal_zpos.len() {
        -OUT_OF_RANGE
    } else if pos == 0 {
        OUT_OF_RANGE
    } else {
        let (this_freq, prev_freq) = (cal_freqs[pos], cal_freqs[pos - 1]);
        let (this_zpos, prev_zpos) = (cal_zpos[pos], cal_zpos[pos - 1]);
        let gain = (this_zpos - prev_zpos) / (this_freq - prev_freq);
        let offset = prev_zpos - prev_freq * gain;
        adj_freq * gain + offset
    };
    py::round_ndigits(zpos, 6)
}

// EddyCalibrationTool._median
#[optimize(size)]
fn median(values: &[f64]) -> f64 {
    let mut v = values.to_vec();
    py::sort_floats(&mut v);
    let n = v.len();
    if n % 2 == 0 {
        return (v[n / 2 - 1] + v[n / 2]) / 2.0;
    }
    v[n / 2]
}

// EddyCalibrationTool.calc_freqs: pos -> (freq_avg, mad, count)
#[optimize(size)]
fn calc_freqs(meas: &[(f64, Vec<f64>)]) -> Vec<(f64, (f64, f64, usize))> {
    meas.iter()
        .map(|(pos, freqs)| {
            let count = freqs.len();
            let freq_avg = py::sum(freqs) / count as f64;
            let mads: Vec<f64> = freqs.iter().map(|f| (f - freq_avg).abs()).collect();
            (*pos, (freq_avg, median(&mads), count))
        })
        .collect()
}

/// `x ** n` of a float and a small int exponent (libm pow, as CPython)
#[optimize(size)]
fn pw(x: f64, n: f64) -> f64 {
    super::probe::py_pow(x, n).unwrap_or(f64::NAN)
}

// TapBestFit._build_sums
#[optimize(size)]
fn build_sums(samples: &[(f64, f64)], num_le: usize) -> [f64; 11] {
    let (mut le_z, mut le_z2, mut le_f, mut le_fz) = (0., 0., 0., 0.);
    for &(z, freq) in &samples[..num_le] {
        le_z += z;
        le_z2 += pw(z, 2.);
        le_f += freq;
        le_fz += freq * z;
    }
    let (mut gt_z, mut gt_z2, mut gt_z3, mut gt_z4) = (0., 0., 0., 0.);
    let (mut gt_f, mut gt_fz, mut gt_fz2) = (0., 0., 0.);
    for &(z, freq) in &samples[num_le..] {
        gt_z += z;
        gt_z2 += pw(z, 2.);
        gt_z3 += pw(z, 3.);
        gt_z4 += pw(z, 4.);
        gt_f += freq;
        gt_fz += freq * z;
        gt_fz2 += freq * pw(z, 2.);
    }
    [le_z, le_z2, le_f, le_fz, gt_z, gt_z2, gt_z3, gt_z4, gt_f, gt_fz, gt_fz2]
}

// TapBestFit._build_ls_matrix_opt (bisect.bisect(samples, (ezc,
// sys.float_info.max)) on the (z, freq) tuples)
#[optimize(size)]
fn build_ls_matrix_opt(samples: &[(f64, f64)], est_z_contact: f64) -> (Vec<Vec<f64>>, Vec<Vec<f64>>) {
    let (mut lo, mut hi) = (0, samples.len());
    while lo < hi {
        let mid = (lo + hi) / 2;
        let (z, f) = samples[mid];
        if est_z_contact < z || (est_z_contact == z && f64::MAX < f) {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    let num_le = lo;
    let [le_z, le_z2, le_f, le_fz, gt_z, gt_z2, gt_z3, gt_z4, gt_f, gt_fz, gt_fz2] = build_sums(samples, num_le);
    let num_samples = samples.len() as f64;
    let n_le = num_le as f64;
    let ezc = est_z_contact;
    let (ezc2, ezc3, ezc4) = (pw(ezc, 2.), pw(ezc, 3.), pw(ezc, 4.));
    let mut m = vec![vec![0.; 4]; 4];
    m[0][0] = num_samples;
    m[1][1] = le_z2 - 2. * ezc * le_z + n_le * ezc2;
    m[2][2] = gt_z2 + n_le * ezc2;
    m[3][3] = gt_z4 + n_le * ezc4;
    m[0][1] = le_z - n_le * ezc;
    m[1][0] = m[0][1];
    m[0][2] = gt_z + n_le * ezc;
    m[2][0] = m[0][2];
    m[0][3] = gt_z2 + n_le * ezc2;
    m[3][0] = m[0][3];
    m[2][3] = gt_z3 + n_le * ezc3;
    m[3][2] = m[2][3];
    m[2][1] = ezc * m[0][1];
    m[1][2] = m[2][1];
    m[3][1] = ezc2 * m[0][1];
    m[1][3] = m[3][1];
    let ans = vec![vec![le_f + gt_f], vec![le_fz - ezc * le_f], vec![gt_fz + ezc * le_f], vec![gt_fz2 + ezc2 * le_f]];
    (m, ans)
}

// TapBestFit._calc_least_squares
#[optimize(size)]
fn calc_least_squares(samples: &[(f64, f64)], est_z_contact: f64) -> (f64, Vec<f64>) {
    let (eqst_eqs, eqst_ans) = build_ls_matrix_opt(samples, est_z_contact);
    let mut coeffs = crate::shaper::gaussian_solve(&eqst_eqs, &eqst_ans);
    if let Some(c) = &coeffs
        && c[3][0] < 0.
    {
        // z**2 factor can't be negative - retry using only linear
        let alt_eqs: Vec<Vec<f64>> = eqst_eqs[..3].iter().map(|e| e[..3].to_vec()).collect();
        coeffs = crate::shaper::gaussian_solve(&alt_eqs, &eqst_ans[..3]).map(|mut c| {
            c.push(vec![0.]);
            c
        });
    }
    let Some(coeffs) = coeffs else {
        return (f64::MAX, vec![0.; 4]);
    };
    let terms: Vec<f64> = coeffs.iter().zip(&eqst_ans).map(|(c, a)| c[0] * a[0]).collect();
    (-py::sum(&terms), coeffs.iter().map(|c| c[0]).collect())
}

// TapBestFit.find_best_fit: (z_contact, freq_contact, depress_slope,
// slope, slope2)
#[optimize(size)]
fn find_best_fit(data: &[(f64, [f64; 3])]) -> Result<[f64; 5], CommandError> {
    // Change base of freq/z measurements to improve numerical stability
    let base_z = 0.5 * (data[0].1[2] + data[data.len() - 1].1[2]);
    let base_freq = 0.5 * (data[0].0 + data[data.len() - 1].0);
    let samples: Vec<(f64, f64)> = data.iter().map(|d| (d.1[2] - base_z, d.0 - base_freq)).collect();
    // Run least squares with various z values to reduce residual error
    let mut min_z = samples[0].0;
    let mut best_z = min_z;
    let mut max_z = samples[samples.len() - 1].0;
    let mut best_err = f64::MAX;
    let mut best_coeffs = vec![0.; 4];
    while max_z - min_z > 0.000050 {
        // Select z value to check
        let mid_z = (min_z + max_z) * 0.5;
        let guess_z = if best_z < mid_z { (best_z + max_z) * 0.5 } else { (min_z + best_z) * 0.5 };
        // Calculate least squares error for given z
        let (guess_err, coeffs) = calc_least_squares(&samples, guess_z);
        // Update search bounds
        if guess_err < best_err {
            if guess_z > best_z {
                min_z = best_z;
            } else {
                max_z = best_z;
            }
            best_z = guess_z;
            best_err = guess_err;
            best_coeffs = coeffs;
        } else if guess_z > best_z {
            max_z = guess_z;
        } else {
            min_z = guess_z;
        }
    }
    // Return to original freq/z measurement base
    let bc = &best_coeffs;
    let z_contact = base_z + best_z;
    let freq_contact = base_freq + bc[0] + best_z * bc[2] + best_z * best_z * bc[3];
    let depress_slope = bc[1];
    let slope = bc[2] + 2. * best_z * bc[3];
    let slope2 = bc[3];
    Ok([z_contact, freq_contact, depress_slope, slope, slope2])
}

#[cfg(test)]
mod tests {
    use super::*;

    // CPython: EddyCalibration.apply_calibration / bisect on a small table
    #[test]
    #[optimize(size)]
    fn calibration_lookup() {
        let freqs = [3000000., 3100000., 3300000.];
        let zpos = [2.0, 1.0, 0.1];
        assert_eq!(apply_calibration(&freqs, &zpos, 3200000.), 0.55);
        assert_eq!(apply_calibration(&freqs, &zpos, 2900000.), 99.9);
        assert_eq!(apply_calibration(&freqs, &zpos, 3400000.), -99.9);
        assert_eq!(bisect_right(&[1., 2., 2., 3.], 2.), 3);
        assert_eq!(median(&[3., 1., 2., 4.]), 2.5);
    }
}
