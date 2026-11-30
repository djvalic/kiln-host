//! Port of klippy/clocksync.py: `ClockSync` (the primary MCU) and
//! `SecondarySync` (MCUs whose print time follows the primary).
//!
//! Same constants, same filter, same operation order (so the same floats:
//! `x**2` is `powf(x, 2.)`, libm's pow as in CPython). `_handle_clock` runs on
//! the serial dispatch thread as in klippy; the state sits behind a mutex
//! (klippy relies on the GIL).

use std::sync::{Arc, Mutex};

use crate::serialhdl::{Error, Params, SerialReader};
use crate::serialqueue::CommandQueue;
use crate::{log, sys};

pub const RTT_AGE: f64 = 0.000010 / (60. * 60.);
pub const DECAY: f64 = 1. / 30.;
pub const TRANSMIT_EXTRA: f64 = 0.001;

fn sq(x: f64) -> f64 {
    x.powf(2.)
}

/// What `_handle_clock` passes to `serial.set_clock_est`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SetClockEst {
    pub freq: f64,
    pub conv_time: f64,
    pub conv_clock: u64,
}

/// The estimator state of `ClockSync` (no I/O): what the unit tests drive
/// with recorded samples.
#[derive(Clone, Debug)]
pub struct ClockState {
    pub mcu_freq: f64,
    // Tracking of background requests
    pub queries_pending: u32,
    // 32bit to 64bit clock conversions
    pub last_clock: u64,
    // Linear regression of mcu clock and system sent_time
    pub time_avg: f64,
    pub time_variance: f64,
    pub clock_avg: f64,
    pub clock_covariance: f64,
    pub prediction_variance: f64,
    pub last_prediction_time: f64,
    // Minimum round-trip-time tracking
    pub min_half_rtt: f64,
    pub min_rtt_time: f64,
    // System clock to mcu clock estimation: (sample_time, clock, freq)
    pub clock_est: (f64, f64, f64),
}

impl Default for ClockState {
    fn default() -> Self {
        ClockState {
            mcu_freq: 1.,
            queries_pending: 0,
            last_clock: 0,
            time_avg: 0.,
            time_variance: 0.,
            clock_avg: 0.,
            clock_covariance: 0.,
            prediction_variance: 0.,
            last_prediction_time: 0.,
            min_half_rtt: 999999999.9,
            min_rtt_time: 0.,
            clock_est: (0., 0., 0.),
        }
    }
}

impl ClockState {
    /// The part of `connect` after the `get_uptime` answer.
    pub fn start(&mut self, mcu_freq: f64, uptime_clock: u64, sent_time: f64) {
        self.mcu_freq = mcu_freq;
        self.last_clock = uptime_clock;
        self.clock_avg = self.last_clock as f64;
        self.time_avg = sent_time;
        self.clock_est = (self.time_avg, self.clock_avg, self.mcu_freq);
        self.prediction_variance = sq(0.001 * self.mcu_freq);
    }

    /// `_update_regression`
    pub fn update_regression(&mut self, sent_time: f64, clock: u64) -> bool {
        let clock = clock as f64;
        // Calculate expected clock using existing time/clock regression
        let old_freq = self.clock_est.2; // self.clock_covariance/self.time_variance
        let exp_clock = (sent_time - self.time_avg) * old_freq + self.clock_avg;
        // Track prediction accuracy and filter out extreme outliers
        let clock_diff2 = sq(clock - exp_clock);
        if clock_diff2 > 25. * self.prediction_variance && clock_diff2 > sq(0.000500 * self.mcu_freq) {
            if clock > exp_clock && sent_time < self.last_prediction_time + 10. {
                log::debug(&format!(
                    "Ignoring clock sample {:.3}: freq={} diff={} stddev={:.3}",
                    sent_time, old_freq as i64, (clock - exp_clock) as i64,
                    self.prediction_variance.sqrt()
                ));
                return false;
            }
            log::info(&format!(
                "Resetting prediction variance {:.3}: freq={} diff={} stddev={:.3}",
                sent_time, old_freq as i64, (clock - exp_clock) as i64, self.prediction_variance.sqrt()
            ));
            self.prediction_variance = sq(0.001 * self.mcu_freq);
        } else {
            self.last_prediction_time = sent_time;
            self.prediction_variance = (1. - DECAY) * (self.prediction_variance + clock_diff2 * DECAY);
        }
        // Add clock and sent_time to linear regression
        let diff_sent_time = sent_time - self.time_avg;
        self.time_avg += DECAY * diff_sent_time;
        self.time_variance = (1. - DECAY) * (self.time_variance + sq(diff_sent_time) * DECAY);
        let diff_clock = clock - self.clock_avg;
        self.clock_avg += DECAY * diff_clock;
        self.clock_covariance = (1. - DECAY) * (self.clock_covariance + diff_sent_time * diff_clock * DECAY);
        true
    }

    /// `_update_best_rtt`
    pub fn update_best_rtt(&mut self, sent_time: f64, receive_time: f64) {
        // Check if this is the best round-trip-time seen so far
        let half_rtt = 0.5 * (receive_time - sent_time);
        let aged_rtt = (sent_time - self.min_rtt_time) * RTT_AGE;
        if half_rtt < self.min_half_rtt + aged_rtt {
            self.min_half_rtt = half_rtt;
            self.min_rtt_time = sent_time;
            log::debug(&format!(
                "new minimum rtt {:.3}: hrtt={:.6} freq={}",
                sent_time, half_rtt, self.clock_est.2 as i64
            ));
        }
    }

    /// `_handle_clock` on a `clock` response (clock32, #sent_time,
    /// #receive_time). Returns what to pass to `serial.set_clock_est`, if
    /// anything.
    pub fn handle_clock(&mut self, clock32: u32, sent_time: f64, receive_time: f64) -> Option<SetClockEst> {
        self.queries_pending = 0;
        // Extend clock to 64bit
        let last_clock = self.last_clock;
        let clock_delta = (clock32 as u64).wrapping_sub(last_clock) & 0xffffffff;
        let clock = last_clock + clock_delta;
        self.last_clock = clock;
        // Determine message timing
        if sent_time == 0. {
            // sent_time unknown because of 'get_clock' retransmit
            return None;
        }
        // Update sent_time to clock regression
        if !self.update_regression(sent_time, clock) {
            // Message is an "outlier" and should be discarded
            return None;
        }
        // Update serialqueue message release timing
        let new_freq = self.clock_covariance / self.time_variance;
        let pred_stddev = self.prediction_variance.sqrt();
        let est = SetClockEst {
            freq: new_freq,
            conv_time: self.time_avg + TRANSMIT_EXTRA,
            conv_clock: (self.clock_avg - 3. * pred_stddev) as i64 as u64,
        };
        // Update time translation (mainly for multi-mcu synchronization)
        self.update_best_rtt(sent_time, receive_time);
        self.clock_est = (self.time_avg + self.min_half_rtt, self.clock_avg, new_freq);
        Some(est)
    }

    /// `get_clock`
    pub fn get_clock(&self, eventtime: f64) -> i64 {
        let (sample_time, clock, freq) = self.clock_est;
        (clock + (eventtime - sample_time) * freq) as i64
    }

    /// `estimate_clock_systime`
    pub fn estimate_clock_systime(&self, reqclock: u64) -> f64 {
        let (sample_time, clock, freq) = self.clock_est;
        (reqclock as f64 - clock) / freq + sample_time
    }

    /// `clock32_to_clock64`
    pub fn clock32_to_clock64(&self, clock32: u32) -> u64 {
        let last_clock = self.last_clock;
        let mut clock_diff = (clock32 as i64 - last_clock as i64) & 0xffffffff;
        clock_diff -= (clock_diff & 0x80000000) << 1;
        (last_clock as i64 + clock_diff) as u64
    }

    /// `is_active`
    pub fn is_active(&self) -> bool {
        self.queries_pending <= 4
    }

    /// `dump_debug`
    pub fn dump_debug(&self) -> String {
        let (sample_time, clock, freq) = self.clock_est;
        format!(
            "clocksync state: mcu_freq={} last_clock={} clock_est=({:.3} {} {:.3}) min_half_rtt={:.6} \
             min_rtt_time={:.3} time_avg={:.3}({:.3}) clock_avg={:.3}({:.3}) pred_variance={:.3}",
            self.mcu_freq as i64, self.last_clock, sample_time, clock as i64, freq, self.min_half_rtt,
            self.min_rtt_time, self.time_avg, self.time_variance, self.clock_avg, self.clock_covariance,
            self.prediction_variance
        )
    }
}

/// `SecondarySync` state: (adjusted_offset, adjusted_freq) and last_sync_time.
#[derive(Clone, Debug)]
pub struct SecondaryState {
    pub clock_adj: (f64, f64),
    pub last_sync_time: f64,
}

/// `ClockSync` / `SecondarySync` of one MCU.
pub struct ClockSync {
    pub state: Mutex<ClockState>,
    main_sync: Option<Arc<ClockSync>>,
    pub secondary: Mutex<SecondaryState>,
    serial: Mutex<Option<Arc<SerialReader>>>,
    get_clock_cmd: Mutex<Option<Vec<u8>>>,
    cmd_queue: CommandQueue,
}

impl ClockSync {
    /// `ClockSync(reactor)`
    pub fn new() -> Arc<ClockSync> {
        Self::make(None)
    }
    /// `SecondarySync(reactor, main_sync)`
    pub fn new_secondary(main_sync: Arc<ClockSync>) -> Arc<ClockSync> {
        Self::make(Some(main_sync))
    }
    fn make(main_sync: Option<Arc<ClockSync>>) -> Arc<ClockSync> {
        Arc::new(ClockSync {
            state: Mutex::new(ClockState::default()),
            main_sync,
            secondary: Mutex::new(SecondaryState { clock_adj: (0., 1.), last_sync_time: 0. }),
            serial: Mutex::new(None),
            get_clock_cmd: Mutex::new(None),
            cmd_queue: CommandQueue::alloc(),
        })
    }

    pub fn is_secondary(&self) -> bool {
        self.main_sync.is_some()
    }

    pub fn mcu_freq(&self) -> f64 {
        self.state.lock().unwrap().mcu_freq
    }

    /// `connect` (plus `SecondarySync.connect`) on the calling thread
    pub fn connect(self: &Arc<Self>, serial: &Arc<SerialReader>) -> Result<(), Error> {
        self.connect_w(&mut crate::wait::ThreadWait, serial)
    }

    /// `connect` (plus `SecondarySync.connect`)
    pub fn connect_w<W: crate::wait::Wait>(self: &Arc<Self>, w: &mut W, serial: &Arc<SerialReader>) -> Result<(), Error> {
        *self.serial.lock().unwrap() = Some(serial.clone());
        let mp = serial.get_msgparser();
        let mcu_freq = mp.get_constant_float("CLOCK_FREQ").map_err(|e| Error(e.0))?;
        // Load initial clock and frequency
        let params = serial.send_with_response_w(w, "get_uptime", "uptime")?;
        let high = params.int("high").unwrap_or(0) as u64;
        let clock = params.int("clock").unwrap_or(0) as u64 & 0xffffffff;
        self.state.lock().unwrap().start(mcu_freq, (high << 32) | clock, params.sent_time);
        // Enable periodic get_clock timer
        for _ in 0..8 {
            let t = w.monotonic() + 0.050;
            w.pause(t);
            self.state.lock().unwrap().last_prediction_time = -9999.;
            let params = serial.send_with_response_w(w, "get_clock", "clock")?;
            self.handle_clock(&params);
        }
        *self.get_clock_cmd.lock().unwrap() = Some(mp.create_command("get_clock").map_err(|e| Error(e.0))?);
        let me = Arc::downgrade(self);
        serial.register_response(
            Some(Arc::new(move |p: &Params| {
                if let Some(cs) = me.upgrade() {
                    cs.handle_clock(p)
                }
            })),
            "clock",
            None,
        );
        // (the caller runs get_clock_event, first at once)
        if let Some(main) = &self.main_sync {
            // SecondarySync.connect
            self.secondary.lock().unwrap().clock_adj = (0., mcu_freq);
            let curtime = w.monotonic();
            let main_print_time = main.estimated_print_time(curtime);
            let local_print_time = self.estimated_print_time(curtime);
            self.secondary.lock().unwrap().clock_adj = (main_print_time - local_print_time, mcu_freq);
            self.calibrate_clock(0., curtime);
        }
        Ok(())
    }

    /// `connect_file` (plus `SecondarySync.connect_file`): batch mode. The
    /// serialqueue's clock estimate runs at 1e12 Hz (`pace`: the MCU's own
    /// frequency) from now, clock 0, so every message is due at once; the
    /// print time to clock mapping is (0, CLOCK_FREQ).
    pub fn connect_file(self: &Arc<Self>, serial: &Arc<SerialReader>, pace: bool) -> Result<(), Error> {
        *self.serial.lock().unwrap() = Some(serial.clone());
        let mcu_freq = serial.get_msgparser().get_constant_float("CLOCK_FREQ").map_err(|e| Error(e.0))?;
        {
            let mut st = self.state.lock().unwrap();
            st.mcu_freq = mcu_freq;
            st.clock_est = (0., 0., mcu_freq);
        }
        let freq = if pace { mcu_freq } else { 1000000000000. };
        serial.set_clock_est(freq, sys::monotonic(), 0);
        if self.main_sync.is_some() {
            self.secondary.lock().unwrap().clock_adj = (0., mcu_freq);
        }
        Ok(())
    }

    /// `_get_clock_event`: send a get_clock; returns the next wake time.
    pub fn get_clock_event(&self, eventtime: f64) -> f64 {
        let serial = self.serial.lock().unwrap().clone();
        let cmd = self.get_clock_cmd.lock().unwrap().clone();
        if let (Some(serial), Some(cmd)) = (serial, cmd) {
            serial.raw_send(&cmd, 0, 0, &self.cmd_queue);
            self.state.lock().unwrap().queries_pending += 1;
        }
        // Use an unusual time for the next event so clock messages
        // don't resonate with other periodic events.
        eventtime + 0.9839
    }

    /// `_handle_clock` (serial dispatch thread)
    pub fn handle_clock(&self, params: &Params) {
        let clock32 = params.int("clock").unwrap_or(0) as u32;
        let est = self.state.lock().unwrap().handle_clock(clock32, params.sent_time, params.receive_time);
        if let Some(est) = est {
            if let Some(serial) = self.serial.lock().unwrap().clone() {
                serial.set_clock_est(est.freq, est.conv_time, est.conv_clock);
            }
        }
    }

    // clock frequency conversions
    /// `print_time_to_clock`
    pub fn print_time_to_clock(&self, print_time: f64) -> i64 {
        if self.main_sync.is_some() {
            let (adjusted_offset, adjusted_freq) = self.secondary.lock().unwrap().clock_adj;
            return ((print_time - adjusted_offset) * adjusted_freq) as i64;
        }
        (print_time * self.mcu_freq()) as i64
    }
    /// `clock_to_print_time`
    pub fn clock_to_print_time(&self, clock: f64) -> f64 {
        if self.main_sync.is_some() {
            let (adjusted_offset, adjusted_freq) = self.secondary.lock().unwrap().clock_adj;
            return clock / adjusted_freq + adjusted_offset;
        }
        clock / self.mcu_freq()
    }
    // system time conversions
    pub fn get_clock(&self, eventtime: f64) -> i64 {
        self.state.lock().unwrap().get_clock(eventtime)
    }
    pub fn estimate_clock_systime(&self, reqclock: u64) -> f64 {
        self.state.lock().unwrap().estimate_clock_systime(reqclock)
    }
    /// `estimated_print_time`
    pub fn estimated_print_time(&self, eventtime: f64) -> f64 {
        self.clock_to_print_time(self.get_clock(eventtime) as f64)
    }
    pub fn clock32_to_clock64(&self, clock32: u32) -> u64 {
        self.state.lock().unwrap().clock32_to_clock64(clock32)
    }
    pub fn is_active(&self) -> bool {
        self.state.lock().unwrap().is_active()
    }
    /// `dump_debug`
    pub fn dump_debug(&self) -> String {
        let s = self.state.lock().unwrap().dump_debug();
        if self.main_sync.is_some() {
            let (o, f) = self.secondary.lock().unwrap().clock_adj;
            return format!("{s} clock_adj=({o:.3} {f:.3})");
        }
        s
    }
    /// `stats`: "freq=%d" (secondary: " adj=%d")
    pub fn stats(&self) -> String {
        let freq = self.state.lock().unwrap().clock_est.2;
        if self.main_sync.is_some() {
            let adj = self.secondary.lock().unwrap().clock_adj.1;
            return format!("freq={} adj={}", freq as i64, adj as i64);
        }
        format!("freq={}", freq as i64)
    }

    /// `calibrate_clock`: primary (0, mcu_freq); secondary: adjust the
    /// print time to clock mapping so it meets the primary's in 4 s.
    pub fn calibrate_clock(&self, print_time: f64, eventtime: f64) -> (f64, f64) {
        let Some(main) = &self.main_sync else {
            return (0., self.mcu_freq());
        };
        // Calculate: est_print_time = main_sync.estimatated_print_time()
        let (ser_time, ser_clock, ser_freq) = main.state.lock().unwrap().clock_est;
        let main_mcu_freq = main.mcu_freq();
        let est_main_clock = (eventtime - ser_time) * ser_freq + ser_clock;
        let est_print_time = est_main_clock / main_mcu_freq;
        // Determine sync1_print_time and sync2_print_time
        let last_sync_time = self.secondary.lock().unwrap().last_sync_time;
        let sync1_print_time = pymax(&[print_time, est_print_time]);
        let sync2_print_time = pymax(&[
            sync1_print_time + 4.,
            last_sync_time,
            print_time + 2.5 * (print_time - est_print_time),
        ]);
        // Calc sync2_sys_time (inverse of main_sync.estimatated_print_time)
        let sync2_main_clock = sync2_print_time * main_mcu_freq;
        let sync2_sys_time = ser_time + (sync2_main_clock - ser_clock) / ser_freq;
        // Adjust freq so estimated print_time will match at sync2_print_time
        let sync1_clock = self.print_time_to_clock(sync1_print_time);
        let sync2_clock = self.get_clock(sync2_sys_time);
        let adjusted_freq = (sync2_clock - sync1_clock) as f64 / (sync2_print_time - sync1_print_time);
        let adjusted_offset = sync1_print_time - sync1_clock as f64 / adjusted_freq;
        // Apply new values
        let mut s = self.secondary.lock().unwrap();
        s.clock_adj = (adjusted_offset, adjusted_freq);
        s.last_sync_time = sync2_print_time;
        s.clock_adj
    }
}

/// Python's max(): the first of the largest (NaN aside, as Python).
fn pymax(v: &[f64]) -> f64 {
    let mut m = v[0];
    for &x in &v[1..] {
        if x > m {
            m = x;
        }
    }
    m
}
