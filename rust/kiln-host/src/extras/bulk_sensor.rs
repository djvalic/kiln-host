//! extras/bulk_sensor.py at the pin (stage 7 accelerometer): BatchBulkHelper
//! and BatchWebhooksClient (the batch timer, its clients, the API stream),
//! BulkDataQueue, ClockSyncRegression and FixedFreqReader (sensor_bulk_data
//! and sensor_bulk_status; "<hhh" samples: the lis2dw's format, "BBBBB":
//! the adxl345's).
//!
//! The helper's callbacks are the owner's (`Owner`: only the lis2dw has
//! one now, extras/lis2dw.rs). BulkDataQueue's handler runs on the serial
//! thread, as mcu.py's AsyncResponseWrapper registers it at this pin; the
//! rest runs on the reactor. The maths keeps Python's types: the clock
//! averages stay ints from reset to the first update (exact products),
//! `x**2` of a float is libm's pow.

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::{Arc, Mutex};

use kiln_motion::py;
use kiln_motion::CommandError;
use kiln_reactor::{Timer, NEVER};
use kiln_serial::log;
use kiln_serial::serialhdl::Params;

use super::adxl345::AccelQuery;
use crate::gcode::{internal, is_internal};
use crate::printer::Host;
use crate::pyval::PyVal;
use crate::webhooks::request::{dict_set, WebRequest};
use crate::webhooks::{ConnId, WebErr};

/// struct.unpack_from("<hhh") of one sample
pub fn unpack_hhh(d: &[u8]) -> [i16; 3] {
    let v = |k: usize| i16::from_le_bytes([d[2 * k], d[2 * k + 1]]);
    [v(0), v(1), v(2)]
}

/// struct.unpack_from(">hhh") of one sample (mpu9250, icm20948)
pub fn unpack_hhh_be(d: &[u8]) -> [i16; 3] {
    let v = |k: usize| i16::from_be_bytes([d[2 * k], d[2 * k + 1]]);
    [v(0), v(1), v(2)]
}

/// bulk_sensor.MAX_BULK_MSG_SIZE
pub const MAX_BULK_MSG_SIZE: i64 = 51;

/// One batch (the dict batch_cb returns: data, errors, overflows), the
/// same object for every client
pub struct Batch {
    /// (time, x, y, z) per sample
    pub data: Vec<[f64; 4]>,
    pub errors: i64,
    pub overflows: i64,
    /// batch hw: another sensor's dict (TMCStallguardDump's {"data": ..})
    pub raw: Option<PyVal>,
}

impl Batch {
    /// The dict as the API sends it
    pub fn to_pyval(&self) -> PyVal {
        if let Some(r) = &self.raw {
            return r.clone();
        }
        let data = self.data.iter().map(|s| PyVal::Tuple(s.iter().map(|&v| PyVal::Float(v)).collect())).collect();
        PyVal::dict(vec![
            ("data", PyVal::List(data)),
            ("errors", PyVal::Int(self.errors as i128)),
            ("overflows", PyVal::Int(self.overflows as i128)),
        ])
    }
}

/// BatchWebhooksClient (cconn, template)
pub struct WebClient {
    pub conn: ConnId,
    pub template: PyVal,
}

/// A client callback (client_cbs holds bound methods: equal when the
/// object is the same one)
#[derive(Clone)]
pub enum Client {
    /// AccelQueryHelper.handle_batch
    Query(Rc<RefCell<AccelQuery>>),
    /// BatchWebhooksClient.handle_batch
    Web(Rc<WebClient>),
    /// batch hw: EddyGatherSamples._add_sensor_message (eddy.rs)
    Gather(Rc<RefCell<super::eddy::Gather>>),
    /// batch hw: probe_eddy_current's and ldc1612's command clients
    Collect(Rc<RefCell<super::eddy::Collect>>),
    /// EddyDriftCompensation.collect_sample's _on_bulk_data_recd
    Drift(Rc<RefCell<super::hw2_temp::DriftCollect>>),
}

impl Client {
    fn same(&self, o: &Client) -> bool {
        match (self, o) {
            (Client::Query(a), Client::Query(b)) => Rc::ptr_eq(a, b),
            (Client::Web(a), Client::Web(b)) => Rc::ptr_eq(a, b),
            (Client::Gather(a), Client::Gather(b)) => Rc::ptr_eq(a, b),
            (Client::Collect(a), Client::Collect(b)) => Rc::ptr_eq(a, b),
            (Client::Drift(a), Client::Drift(b)) => Rc::ptr_eq(a, b),
            _ => false,
        }
    }
}

/// The object whose BatchBulkHelper it is (its start, stop and batch
/// callbacks)
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Owner {
    /// pkg_e.accels[i]
    Lis2dw(usize),
    /// batch hw: TMCStallguardDump of pkg_t.tmc.drivers[i] (tmc_sg.rs)
    TmcSg(usize),
    /// batch hw: probe_eddy_current's ldc1612 (eddy.rs)
    Ldc,
}

/// bulk_sensor.BatchBulkHelper
pub struct BatchBulk {
    pub is_started: bool,
    pub batch_interval: f64,
    pub batch_timer: Option<Timer<Host>>,
    pub client_cbs: Vec<Client>,
    pub webhooks_start_resp: PyVal,
}

impl BatchBulk {
    // BatchBulkHelper.__init__ and add_mux_endpoint's start response
    pub fn new(batch_interval: f64, webhooks_start_resp: PyVal) -> BatchBulk {
        BatchBulk { is_started: false, batch_interval, batch_timer: None, client_cbs: Vec::new(), webhooks_start_resp }
    }
}

/// bulk_sensor.ClockSyncRegression
#[derive(Clone, Debug, PartialEq)]
pub struct ClockSyncRegression {
    chip_clock_smooth: f64,
    decay: f64,
    /// an int in Python (0: not set)
    last_chip_clock: f64,
    last_exp_mcu_clock: f64,
    mcu_clock_avg: f64,
    mcu_clock_variance: f64,
    chip_clock_avg: f64,
    chip_clock_covariance: f64,
    /// the two averages are still reset()'s ints
    avg_is_int: bool,
}

/// A ZeroDivisionError of Python float maths
fn zero_division() -> CommandError {
    internal("ZeroDivisionError: division by zero")
}

impl ClockSyncRegression {
    // ClockSyncRegression.__init__(mcu, chip_clock_smooth, decay=1./20.)
    pub fn new(chip_clock_smooth: f64) -> ClockSyncRegression {
        ClockSyncRegression {
            chip_clock_smooth,
            decay: 1. / 20.,
            last_chip_clock: 0.,
            last_exp_mcu_clock: 0.,
            mcu_clock_avg: 0.,
            mcu_clock_variance: 0.,
            chip_clock_avg: 0.,
            chip_clock_covariance: 0.,
            avg_is_int: false,
        }
    }

    // ClockSyncRegression.reset
    pub fn reset(&mut self, mcu_clock: i64, chip_clock: i64) {
        self.mcu_clock_avg = mcu_clock as f64;
        self.chip_clock_avg = chip_clock as f64;
        self.mcu_clock_variance = 0.;
        self.chip_clock_covariance = 0.;
        self.last_chip_clock = 0.;
        self.last_exp_mcu_clock = 0.;
        self.avg_is_int = true;
    }

    // ClockSyncRegression.update
    pub fn update(&mut self, mcu_clock: i64, chip_clock: i64) {
        let decay = self.decay;
        let diff_mcu_clock = mcu_clock as f64 - self.mcu_clock_avg;
        let diff_chip_clock = chip_clock as f64 - self.chip_clock_avg;
        // int - int is exact; its square and product are ints converted
        // once (the same bits as the rounded f64 product); a float's
        // **2 is libm's pow
        let sq = if self.avg_is_int { diff_mcu_clock * diff_mcu_clock } else { py::pow2(diff_mcu_clock) };
        self.mcu_clock_avg += decay * diff_mcu_clock;
        self.mcu_clock_variance = (1. - decay) * (self.mcu_clock_variance + sq * decay);
        self.chip_clock_avg += decay * diff_chip_clock;
        self.chip_clock_covariance = (1. - decay) * (self.chip_clock_covariance + diff_mcu_clock * diff_chip_clock * decay);
        self.avg_is_int = false;
    }

    // ClockSyncRegression.set_last_chip_clock
    pub fn set_last_chip_clock(&mut self, chip_clock: i64) -> Result<(), CommandError> {
        let (base_mcu, base_chip, inv_cfreq) = self.get_clock_translation()?;
        self.last_chip_clock = chip_clock as f64;
        self.last_exp_mcu_clock = base_mcu + (chip_clock as f64 - base_chip) * inv_cfreq;
        Ok(())
    }

    // ClockSyncRegression.get_clock_translation
    pub fn get_clock_translation(&self) -> Result<(f64, f64, f64), CommandError> {
        if self.chip_clock_covariance == 0. {
            return Err(zero_division());
        }
        let inv_chip_freq = self.mcu_clock_variance / self.chip_clock_covariance;
        if self.last_chip_clock == 0. {
            return Ok((self.mcu_clock_avg, self.chip_clock_avg, inv_chip_freq));
        }
        // Find mcu clock associated with future chip_clock
        let s_chip_clock = self.last_chip_clock + self.chip_clock_smooth;
        let scdiff = s_chip_clock - self.chip_clock_avg;
        let s_mcu_clock = self.mcu_clock_avg + scdiff * inv_chip_freq;
        // Calculate frequency to converge at future point
        let mdiff = s_mcu_clock - self.last_exp_mcu_clock;
        let s_inv_chip_freq = mdiff / self.chip_clock_smooth;
        Ok((self.last_exp_mcu_clock, self.last_chip_clock, s_inv_chip_freq))
    }

    // ClockSyncRegression.get_time_translation (mcu.clock_to_print_time)
    pub fn get_time_translation(&self, clock_to_print_time: impl Fn(f64) -> f64) -> Result<(f64, f64, f64), CommandError> {
        let (base_mcu, base_chip, inv_cfreq) = self.get_clock_translation()?;
        let base_time = clock_to_print_time(base_mcu);
        let inv_freq = clock_to_print_time(base_mcu + inv_cfreq) - base_time;
        Ok((base_time, base_chip, inv_freq))
    }
}

/// bulk_sensor.BulkDataQueue: sensor_bulk_data (sequence, data) as the
/// serial thread got them
pub type BulkQueue = Arc<Mutex<Vec<(i64, Vec<u8>)>>>;

/// BulkDataQueue._handle_data (registered with the serial reader)
pub fn bulk_handler(q: &BulkQueue) -> kiln_serial::serialhdl::Handler {
    let q = q.clone();
    Arc::new(move |p: &Params| {
        let seq = p.int("sequence").unwrap_or(0);
        let data = match p.get("data") {
            Some(kiln_proto::Value::Bytes(b)) => b.clone(),
            _ => Vec::new(),
        };
        q.lock().unwrap().push((seq, data));
    })
}

/// sensor_bulk_status's fields
#[derive(Clone, Copy, Debug)]
pub struct Status {
    /// clock32_to_clock64(params['clock'])
    pub mcu_clock: i64,
    pub query_ticks: i64,
    pub next_sequence: i64,
    pub buffered: i64,
    pub possible_overflows: i64,
}

/// bulk_sensor.FixedFreqReader
pub struct FixedFreqReader {
    pub clock_sync: ClockSyncRegression,
    pub bytes_per_sample: i64,
    pub samples_per_block: i64,
    pub last_sequence: i64,
    max_query_duration: i64,
    pub last_overflows: i64,
    /// the BulkDataQueue
    pub queue: BulkQueue,
}

impl FixedFreqReader {
    // FixedFreqReader.__init__(mcu, chip_clock_smooth, unpack_fmt): the
    // format's size ("<hhh": 6, adxl345's "BBBBB": 5)
    pub fn new(chip_clock_smooth: f64, bytes_per_sample: i64) -> FixedFreqReader {
        FixedFreqReader {
            clock_sync: ClockSyncRegression::new(chip_clock_smooth),
            bytes_per_sample,
            samples_per_block: MAX_BULK_MSG_SIZE / bytes_per_sample,
            last_sequence: 0,
            max_query_duration: 0,
            last_overflows: 0,
            queue: Arc::new(Mutex::new(Vec::new())),
        }
    }

    // FixedFreqReader._clear_duration_filter
    pub fn clear_duration_filter(&mut self) {
        self.max_query_duration = 1 << 31;
    }

    /// note_start's and note_end's clear_queue
    pub fn clear_queue(&self) {
        self.queue.lock().unwrap().clear();
    }

    /// BulkDataQueue.pull_queue
    pub fn pull_queue(&self) -> Vec<(i64, Vec<u8>)> {
        std::mem::take(&mut *self.queue.lock().unwrap())
    }

    /// FixedFreqReader._update_clock after its query (`ticks_5us`:
    /// mcu.seconds_to_clock(.000005))
    pub fn update_clock(&mut self, p: Status, ticks_5us: i64, is_reset: bool) {
        let seq_diff = (p.next_sequence - self.last_sequence) & 0xffff;
        self.last_sequence += seq_diff;
        let buffered = p.buffered;
        let po_diff = (p.possible_overflows - self.last_overflows) & 0xffff;
        self.last_overflows += po_diff;
        let duration = p.query_ticks;
        if duration > self.max_query_duration {
            // Skip measurement as a high query time could skew clock tracking
            self.max_query_duration = (2 * self.max_query_duration).max(ticks_5us);
            return;
        }
        self.max_query_duration = 2 * duration;
        // (buffered and duration are the message's u32 fields: u32 maths,
        // no 64-bit division helper on MIPS32)
        let msg_count = self.last_sequence * self.samples_per_block + (buffered as u32 / self.bytes_per_sample as u32) as i64;
        // The "chip clock" is the message counter plus .5 for average
        // inaccuracy of query responses and plus .5 for assumed offset
        // of hardware processing time.
        let chip_clock = msg_count + 1;
        let avg_mcu_clock = p.mcu_clock + (duration as u32 >> 1) as i64;
        if is_reset {
            self.clock_sync.reset(avg_mcu_clock, chip_clock);
        } else {
            self.clock_sync.update(avg_mcu_clock, chip_clock);
        }
    }

    /// pull_samples after its _update_clock: the queued messages as
    /// (ptime, unpack_from's values: `unpack` of one sample's bytes)
    pub fn samples_of<T>(&mut self, raw_samples: &[(i64, Vec<u8>)], clock_to_print_time: impl Fn(f64) -> f64, unpack: impl Fn(&[u8]) -> T) -> Result<Vec<(f64, T)>, CommandError> {
        if raw_samples.is_empty() {
            return Ok(Vec::new());
        }
        let last_sequence = self.last_sequence;
        let (time_base, chip_base, inv_freq) = self.clock_sync.get_time_translation(clock_to_print_time)?;
        let bps = self.bytes_per_sample as usize;
        let spb = self.samples_per_block;
        let mut samples = Vec::with_capacity(raw_samples.len() * spb as usize);
        let mut seq = 0i64;
        // the inner loop's variable (Python keeps the last value; unset if
        // no message had a sample)
        let mut last_i: Option<i64> = None;
        for (sequence, data) in raw_samples {
            let mut seq_diff = (sequence - last_sequence) & 0xffff;
            seq_diff -= (seq_diff & 0x8000) << 1;
            seq = last_sequence + seq_diff;
            let msg_cdiff = (seq * spb) as f64 - chip_base;
            for i in 0..data.len() / bps {
                let ptime = time_base + (msg_cdiff + i as f64) * inv_freq;
                let o = i * bps;
                samples.push((ptime, unpack(&data[o..o + bps])));
                last_i = Some(i as i64);
            }
        }
        let Some(i) = last_i else {
            return Err(internal("UnboundLocalError: cannot access local variable 'i' where it is not associated with a value"));
        };
        self.clock_sync.set_last_chip_clock(seq * spb + i)?;
        Ok(samples)
    }
}

/// An error a helper callback raised: a command error is caught and
/// logged, anything else is klippy's crash
fn caught(e: &CommandError) -> bool {
    !is_internal(e)
}

impl Host {
    pub fn bulk(&mut self, o: Owner) -> &mut BatchBulk {
        match o {
            Owner::Lis2dw(i) => &mut self.pkg_e.accels[i].bulk,
            Owner::TmcSg(i) => &mut self.pkg_t.tmc.drivers[i].sg.as_mut().expect("stallguard dump").bulk,
            Owner::Ldc => &mut self.eddy().ldc.bulk,
        }
    }

    fn bulk_start_cb(&mut self, o: Owner) -> Result<(), CommandError> {
        match o {
            Owner::Lis2dw(i) => self.lis2dw_start_measurements(i),
            Owner::TmcSg(i) => self.sg_start(i),
            Owner::Ldc => self.ldc_start_measurements(),
        }
    }

    fn bulk_stop_cb(&mut self, o: Owner) -> Result<(), CommandError> {
        match o {
            Owner::Lis2dw(i) => self.lis2dw_finish_measurements(i),
            Owner::TmcSg(i) => self.sg_stop(i),
            Owner::Ldc => self.ldc_finish_measurements(),
        }
    }

    fn bulk_batch_cb(&mut self, o: Owner, eventtime: f64) -> Result<Option<Rc<Batch>>, CommandError> {
        match o {
            Owner::Lis2dw(i) => self.lis2dw_process_batch(i, eventtime),
            Owner::TmcSg(i) => self.sg_dump(i),
            Owner::Ldc => self.ldc_process_batch(),
        }
    }

    // BatchBulkHelper._start
    fn bulk_start(&mut self, o: Owner) -> Result<(), CommandError> {
        if self.bulk(o).is_started {
            return Ok(());
        }
        self.bulk(o).is_started = true;
        if let Err(e) = self.bulk_start_cb(o) {
            if caught(&e) {
                log::exception("BatchBulkHelper start callback error", "CommandError", &e.0);
                let b = self.bulk(o);
                b.is_started = false;
                b.client_cbs.clear();
            }
            return Err(e);
        }
        let systime = self.monotonic();
        let waketime = systime + self.bulk(o).batch_interval;
        let t = self.reactor.register_timer("_proc_batch", Rc::new(move |h: &mut Host, eventtime| h.bulk_proc_batch(o, eventtime)), waketime);
        self.bulk(o).batch_timer = Some(t);
        Ok(())
    }

    // BatchBulkHelper._stop
    fn bulk_stop(&mut self, o: Owner) -> Result<(), CommandError> {
        self.bulk(o).client_cbs.clear();
        if let Some(t) = self.bulk(o).batch_timer.take() {
            self.reactor.unregister_timer(&t);
        }
        if !self.bulk(o).is_started {
            return Ok(());
        }
        if let Err(e) = self.bulk_stop_cb(o) {
            if !caught(&e) {
                return Err(e);
            }
            log::exception("BatchBulkHelper stop callback error", "CommandError", &e.0);
            self.bulk(o).client_cbs.clear();
        }
        self.bulk(o).is_started = false;
        if !self.bulk(o).client_cbs.is_empty() {
            // New client started while in process of stopping
            self.bulk_start(o)?;
        }
        Ok(())
    }

    // BatchBulkHelper._proc_batch (the batch timer)
    fn bulk_proc_batch(&mut self, o: Owner, eventtime: f64) -> f64 {
        match self.bulk_proc_batch_r(o, eventtime) {
            Ok(t) => t,
            Err(e) => super::lis2dw::unhandled(&e),
        }
    }

    fn bulk_proc_batch_r(&mut self, o: Owner, eventtime: f64) -> Result<f64, CommandError> {
        let msg = match self.bulk_batch_cb(o, eventtime) {
            Ok(m) => m,
            Err(e) if caught(&e) => {
                log::exception("BatchBulkHelper batch callback error", "CommandError", &e.0);
                self.bulk_stop(o)?;
                return Ok(NEVER);
            }
            Err(e) => return Err(e),
        };
        let interval = self.bulk(o).batch_interval;
        let Some(msg) = msg else { return Ok(eventtime + interval) };
        let mut msg_val: Option<PyVal> = None;
        for client in self.bulk(o).client_cbs.clone() {
            let res = match &client {
                Client::Query(q) => q.borrow_mut().handle_batch(&msg),
                Client::Web(w) => self.web_handle_batch(w, &msg, &mut msg_val),
                Client::Gather(g) => self.eddy_gather_message(g, &msg)?,
                Client::Collect(c) => c.borrow_mut().handle_batch(&msg),
                Client::Drift(d) => self.drift_handle_batch(d, &msg),
            };
            if !res {
                // This client no longer needs updates - unregister it
                let b = self.bulk(o);
                if let Some(k) = b.client_cbs.iter().position(|c| c.same(&client)) {
                    b.client_cbs.remove(k);
                }
                if b.client_cbs.is_empty() {
                    self.bulk_stop(o)?;
                    return Ok(NEVER);
                }
            }
        }
        Ok(eventtime + interval)
    }

    // BatchWebhooksClient.handle_batch
    fn web_handle_batch(&mut self, w: &WebClient, msg: &Batch, msg_val: &mut Option<PyVal>) -> bool {
        if super::pkg_w::with_api(self, |a, _| a.server.is_closed(w.conn)) {
            return false;
        }
        let mut tmp = match &w.template {
            PyVal::Dict(d) => d.clone(),
            _ => Vec::new(),
        };
        let m = msg_val.get_or_insert_with(|| msg.to_pyval()).clone();
        dict_set(&mut tmp, PyVal::str("params"), m);
        let conn = w.conn;
        super::pkg_w::with_api(self, |a, h| a.send(h, conn, &PyVal::Dict(tmp)));
        true
    }

    // BatchBulkHelper.add_client
    pub fn bulk_add_client(&mut self, o: Owner, client: Client) -> Result<(), CommandError> {
        self.bulk(o).client_cbs.push(client);
        self.bulk_start(o)
    }

    // BatchBulkHelper._add_api_client (the mux endpoint's handler)
    pub fn bulk_add_api_client(&mut self, o: Owner, req: &mut WebRequest) -> Result<(), WebErr> {
        // BatchWebhooksClient.__init__
        let conn = req.get_client_connection();
        let template = req.get_dict("response_template", Some(PyVal::Dict(Vec::new())))?;
        let whbatch = Rc::new(WebClient { conn, template });
        self.bulk_add_client(o, Client::Web(whbatch)).map_err(super::pkg_w::command_err)?;
        let resp = self.bulk(o).webhooks_start_resp.clone();
        req.send(resp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Python's ClockSyncRegression and FixedFreqReader on the same
    // statuses and messages (bulk_sensor.py at the pin, CPython 3.14's
    // repr of the results; a stub mcu: clock / 144e6)
    #[test]
    fn regression() {
        let mut r = ClockSyncRegression::new(320.);
        r.reset(1000003, 25);
        r.update(1360010, 41);
        r.update(1720007, 57);
        assert_eq!(r.get_clock_translation().unwrap(), (1053103.5325, 27.36, 22500.18105675337));
        r.set_last_chip_clock(60).unwrap();
        assert_eq!(r.get_clock_translation().unwrap(), (1787509.44219243, 60., 22500.181056753372));
        // a reset with no update: 0/0
        r.reset(5, 5);
        assert!(r.get_clock_translation().is_err());
    }

    #[test]
    fn reader() {
        let mut f = FixedFreqReader::new(320., 6);
        assert_eq!(f.samples_per_block, 8);
        f.clear_duration_filter();
        let st = |clock, ticks, seq, buffered| Status { mcu_clock: clock, query_ticks: ticks, next_sequence: seq, buffered, possible_overflows: 0 };
        f.update_clock(st(1000000, 5760, 0, 0), 720, true);
        f.clear_duration_filter();
        f.update_clock(st(15400000, 5760, 20, 24), 720, false);
        // a slow query is skipped (max_query_duration is 2 * 5760)
        let before = f.clock_sync.clone();
        f.update_clock(st(29800000, 57600, 40, 30), 720, false);
        assert_eq!(f.clock_sync, before);
        assert_eq!(f.last_sequence, 40);
        let block: Vec<u8> = (0..8).flat_map(|k: i16| [k * 4, -k * 4, 2048].into_iter().flat_map(|v| v.to_le_bytes())).collect();
        let s = f.samples_of(&[(38, block.clone()), (39, block)], |c| c / 144e6, unpack_hhh).unwrap();
        assert_eq!(s.len(), 16);
        assert_eq!(s[1].1, [4, -4, 2048]);
        assert_eq!((s[0].0, s[1].0, s[15].0), (0.19172054200541971, 0.1923302981029807, 0.20086688346883433));
        assert_eq!(f.clock_sync.get_clock_translation().unwrap(), (28924831.219512198, 319., 87804.87804878048));
        // no samples in any message: Python's unbound i
        assert!(f.samples_of(&[(40, Vec::new())], |c| c / 144e6, unpack_hhh).is_err());
    }
}
