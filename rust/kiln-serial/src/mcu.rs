//! The parts of klippy/mcu.py (and klippy.py's shutdown) that the link
//! needs: `MCUConnectHelper` (attach, identify, shutdown and timeout
//! handling), `MCUConfigHelper._connect` (get_config / config / init /
//! get_config), `MCUStatsHelper` (the `stats` response and the Stats text),
//! and `Printer.invoke_shutdown`.
//!
//! The config commands come from outside (kiln-link's config: what klippy's
//! modules would have added with `add_config_cmd`), already pin-resolved.
//! Init commands may hold two clock placeholders that klippy's modules fill
//! at finalize time: `{query_slot}` (mcu.py `get_query_slot(oid)`, e.g.
//! query_analog_in) and `{print_clock:SECS}` (`print_time_to_clock(
//! estimated_print_time(now) + SECS)`, e.g. a software PWM's start value).
//!
//! Batch mode (`Printer::start_args` with `debugoutput`, see `batch`): each
//! MCU writes to its file instead of a port, as mcu.py's file-output
//! branches do.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use serde_json::{Map, Value as Json};

use crate::batch::StartArgs;
use crate::clocksync::ClockSync;
use crate::reactor::Reactor;
use crate::serialhdl::{Error, Params, SerialReader};
use crate::wait::{ThreadWait, Wait};
use crate::{log, sys};

/// The details klippy's `_handle_shutdown` passes to invoke_async_shutdown
/// ("MCU shutdown", {"reason", "mcu", "event_type", "shutdown_clock"})
#[derive(Clone, Debug, PartialEq)]
pub struct ShutdownDetails {
    pub reason: String,
    pub mcu: String,
    /// the response's name: "shutdown" or "is_shutdown"
    pub event_type: String,
    pub shutdown_clock: Option<u64>,
}

/// Where `invoke_async_shutdown` goes when the host has its own reactor
/// (kiln-host): message and details, from the dispatch thread
pub type AsyncShutdown = Arc<dyn Fn(String, Option<ShutdownDetails>) + Send + Sync>;

/// One board as kiln-link's config describes it.
#[derive(Clone, Debug)]
pub struct BoardConfig {
    pub name: String,
    pub serial: String,
    /// 0: a pipe (klippy: /tmp/klipper_host_ or /dev/rpmsg_), else UART
    pub baud: u32,
    pub oid_count: u32,
    pub config_cmds: Vec<String>,
    pub restart_cmds: Vec<String>,
    pub init_cmds: Vec<String>,
    /// finalize_config crc to check against (e.g. the reference session's)
    pub expect_crc: Option<u32>,
    /// Responses the modules behind the config would handle (name, oid),
    /// e.g. ("analog_in_state", Some(1)) for a query_analog_in: counted, not
    /// logged as unhandled
    pub responses: Vec<(String, Option<i64>)>,
}

/// zlib.crc32
pub fn crc32(data: &[u8]) -> u32 {
    let mut crc = 0xffffffffu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xedb88320 } else { crc >> 1 };
        }
    }
    !crc
}

/// klippy.py `Printer`: the shutdown state and the list of MCUs.
pub struct Printer {
    pub reactor: Arc<Reactor>,
    pub mcus: Mutex<Vec<Arc<Mcu>>>,
    pub in_shutdown_state: AtomicBool,
    pub state_message: Mutex<String>,
    /// klippy.py `start_args` (batch mode part)
    pub start_args: Mutex<StartArgs>,
    /// kiln-host: invoke_async_shutdown into its reactor (None: this
    /// Printer's own reactor and invoke_shutdown)
    pub async_shutdown: Mutex<Option<AsyncShutdown>>,
}

impl Printer {
    pub fn new(reactor: Arc<Reactor>) -> Arc<Printer> {
        Arc::new(Printer {
            reactor,
            mcus: Mutex::new(Vec::new()),
            in_shutdown_state: AtomicBool::new(false),
            state_message: Mutex::new("Startup".into()),
            start_args: Mutex::new(StartArgs::default()),
            async_shutdown: Mutex::new(None),
        })
    }

    pub fn is_shutdown(&self) -> bool {
        self.in_shutdown_state.load(Ordering::SeqCst)
    }

    /// `get_start_args().get('debugoutput') is not None`
    pub fn is_fileoutput(&self) -> bool {
        self.start_args.lock().unwrap().is_fileoutput()
    }

    /// `invoke_shutdown`: klippy:shutdown (emergency_stop to each MCU not
    /// yet shut down) then klippy:analyze_shutdown (the debug dumps).
    pub fn invoke_shutdown(&self, msg: &str) {
        if self.in_shutdown_state.swap(true, Ordering::SeqCst) {
            return;
        }
        log::error(&format!("Transition to shutdown state: {msg}"));
        *self.state_message.lock().unwrap() = msg.to_string();
        let mcus = self.mcus.lock().unwrap().clone();
        for m in &mcus {
            m.shutdown(false);
        }
        for m in &mcus {
            m.analyze_shutdown();
        }
    }

    /// `invoke_async_shutdown`
    pub fn invoke_async_shutdown(self: &Arc<Self>, msg: String) {
        self.invoke_async_shutdown_details(msg, None);
    }

    /// `invoke_async_shutdown(msg, details)`
    pub fn invoke_async_shutdown_details(self: &Arc<Self>, msg: String, details: Option<ShutdownDetails>) {
        let hook = self.async_shutdown.lock().unwrap().clone();
        if let Some(h) = hook {
            h(msg, details);
            return;
        }
        let p = self.clone();
        self.reactor.register_async_callback(move |_| p.invoke_shutdown(&msg));
    }
}

/// The `config` response (what `_send_get_config` returns).
#[derive(Clone, Copy, Debug)]
pub struct ConfigParams {
    pub is_config: i64,
    pub crc: i64,
    pub is_shutdown: i64,
    pub move_count: i64,
}

#[derive(Default, Clone, Copy)]
struct McuStats {
    tick_avg: f64,
    tick_stddev: f64,
    tick_awake: f64,
}

/// One MCU: mcu.py `MCU` with its helpers, link side only.
pub struct Mcu {
    pub name: String,
    pub cfg: BoardConfig,
    pub serial: Arc<SerialReader>,
    pub clocksync: Arc<ClockSync>,
    printer: std::sync::Weak<Printer>,
    is_shutdown: AtomicBool,
    is_timeout: AtomicBool,
    shutdown_msg: Mutex<String>,
    emergency_stop_cmd: Mutex<Option<Vec<u8>>>,
    stats: Mutex<McuStats>,
    mcu_freq: Mutex<f64>,
    stats_sumsq_base: Mutex<f64>,
    pub config_crc: Mutex<u32>,
    pub move_count: Mutex<i64>,
    /// Config sent (text, in order) in the last `connect`: config or
    /// restart commands, then init commands, as klippy's send
    pub sent_cmds: Mutex<Vec<String>>,
    pub last_stats: Mutex<Map<String, Json>>,
    /// Messages received for `cfg.responses`
    pub responses_seen: Mutex<u64>,
}

impl Mcu {
    pub fn new(printer: &Arc<Printer>, cfg: BoardConfig, clocksync: Arc<ClockSync>) -> Arc<Mcu> {
        let m = Arc::new(Mcu {
            name: cfg.name.clone(),
            serial: SerialReader::new(&cfg.name),
            cfg,
            clocksync,
            printer: Arc::downgrade(printer),
            is_shutdown: AtomicBool::new(false),
            is_timeout: AtomicBool::new(false),
            shutdown_msg: Mutex::new(String::new()),
            emergency_stop_cmd: Mutex::new(None),
            stats: Mutex::new(McuStats::default()),
            mcu_freq: Mutex::new(0.),
            stats_sumsq_base: Mutex::new(0.),
            config_crc: Mutex::new(0),
            move_count: Mutex::new(0),
            sent_cmds: Mutex::new(Vec::new()),
            last_stats: Mutex::new(Map::new()),
            responses_seen: Mutex::new(0),
        });
        printer.mcus.lock().unwrap().push(m.clone());
        m
    }

    fn printer(&self) -> Arc<Printer> {
        self.printer.upgrade().expect("printer")
    }

    fn err(&self, msg: String) -> Error {
        Error(msg)
    }

    /// klippy:mcu_identify for this MCU: `MCUConnectHelper._mcu_identify`
    /// (`_attach`, `log_info`, shutdown handlers) and
    /// `MCUStatsHelper._mcu_identify`.
    pub fn identify(self: &Arc<Self>) -> Result<(), Error> {
        self.identify_w(&mut ThreadWait, true)
    }

    /// `identify` with the caller's waits; `rts`: the restart helper's
    /// lookup_attach_uart_rts
    pub fn identify_w<W: Wait>(self: &Arc<Self>, w: &mut W, rts: bool) -> Result<(), Error> {
        if self.is_fileoutput() {
            self.attach_file()?;
        } else {
            // _attach
            if self.cfg.baud != 0 {
                self.serial.connect_uart_w(w, &self.cfg.serial, self.cfg.baud, rts)?;
            } else {
                self.serial.connect_pipe_w(w, &self.cfg.serial)?;
            }
            self.clocksync.connect_w(w, &self.serial)?;
        }
        // (klippy starts the get_clock timer here; kiln-link registers it)
        log::info(&self.log_info());
        // Setup shutdown handling
        let mp = self.serial.get_msgparser();
        *self.emergency_stop_cmd.lock().unwrap() =
            Some(mp.create_command("emergency_stop").map_err(|e| Error(e.0))?);
        for name in ["shutdown", "is_shutdown"] {
            let me = Arc::downgrade(self);
            self.serial.register_response(
                Some(Arc::new(move |p: &Params| {
                    if let Some(m) = me.upgrade() {
                        m.handle_shutdown(p)
                    }
                })),
                name,
                None,
            );
        }
        let me = Arc::downgrade(self);
        self.serial.register_response(
            Some(Arc::new(move |p: &Params| {
                if let Some(m) = me.upgrade() {
                    m.handle_starting(p)
                }
            })),
            "starting",
            None,
        );
        // MCUStatsHelper._mcu_identify
        *self.mcu_freq.lock().unwrap() = mp.get_constant_float("CLOCK_FREQ").map_err(|e| Error(e.0))?;
        *self.stats_sumsq_base.lock().unwrap() =
            mp.get_constant_float("STATS_SUMSQ_BASE").map_err(|e| Error(e.0))?;
        let me = Arc::downgrade(self);
        self.serial.register_response(
            Some(Arc::new(move |p: &Params| {
                if let Some(m) = me.upgrade() {
                    m.handle_mcu_stats(p)
                }
            })),
            "stats",
            None,
        );
        // the config's modules (mcu.py register_serial_response)
        for (name, oid) in &self.cfg.responses {
            let me = Arc::downgrade(self);
            self.serial.register_response(
                Some(Arc::new(move |_p: &Params| {
                    if let Some(m) = me.upgrade() {
                        *m.responses_seen.lock().unwrap() += 1;
                    }
                })),
                name,
                *oid,
            );
        }
        Ok(())
    }

    /// `MCU.is_fileoutput`
    pub fn is_fileoutput(&self) -> bool {
        self.printer().is_fileoutput()
    }

    /// `MCUConnectHelper._attach_file`: batch mode. Opens (truncates) this
    /// MCU's output file and reads its data dictionary.
    fn attach_file(&self) -> Result<(), Error> {
        let (out_fname, dict_fname) = self.printer().start_args.lock().unwrap().files(&self.name);
        let out_fname = out_fname.ok_or_else(|| Error("no debugoutput".into()))?;
        let dict_fname =
            dict_fname.ok_or_else(|| Error(format!("No dictionary given for MCU '{}' (-d)", self.name)))?;
        let outfile = std::fs::File::create(&out_fname).map_err(|e| Error(format!("{out_fname}: {e}")))?;
        let dict_data = std::fs::read(&dict_fname).map_err(|e| Error(format!("{dict_fname}: {e}")))?;
        self.serial.connect_file(outfile, &dict_data)?;
        self.clocksync.connect_file(&self.serial, false)
    }

    /// `MCU.estimated_print_time` (batch mode: always 0, as klippy's
    /// dummy_estimated_print_time)
    pub fn estimated_print_time(&self, eventtime: f64) -> f64 {
        if self.is_fileoutput() {
            return 0.;
        }
        self.clocksync.estimated_print_time(eventtime)
    }

    /// `MCUConnectHelper.log_info`
    pub fn log_info(&self) -> String {
        let mp = self.serial.get_msgparser();
        let (version, build_versions) = mp.get_version_info();
        let consts: Vec<String> = mp
            .config
            .keys()
            .map(|k| format!("{}={}", k, mp.get_constant(k).unwrap_or_default()))
            .collect();
        // repr(msgparser.get_kconfig()): a str, or None
        let kconfig = match mp.kconfig.as_ref() {
            None | Some(Json::Null) => "None".to_string(),
            Some(Json::String(s)) => kiln_py::repr_str(s),
            Some(k) => k.to_string(),
        };
        format!(
            "Loaded MCU '{}' {} commands ({} / {})\nMCU '{}' config: {}\nMCU '{}' kconfig: {}",
            self.name, mp.messages.len(), version, build_versions, self.name, consts.join(" "),
            self.name, kconfig
        )
    }

    /// `MCUConnectHelper._handle_shutdown`
    fn handle_shutdown(&self, params: &Params) {
        if self.is_shutdown.swap(true, Ordering::SeqCst) {
            return;
        }
        let msg = params.get("static_string_id").map(|v| v.text()).unwrap_or_default();
        *self.shutdown_msg.lock().unwrap() = msg.clone();
        let shutdown_clock = params.int("clock").map(|c| self.clocksync.clock32_to_clock64(c as u32));
        let details = ShutdownDetails {
            reason: msg,
            mcu: self.name.clone(),
            event_type: params.name().to_string(),
            shutdown_clock,
        };
        let printer = self.printer();
        printer.invoke_async_shutdown_details("MCU shutdown".into(), Some(details));
    }

    /// `MCUConnectHelper.is_shutdown`
    pub fn is_shutdown(&self) -> bool {
        self.is_shutdown.load(Ordering::SeqCst)
    }

    /// `MCUConnectHelper.get_shutdown_msg`
    pub fn get_shutdown_msg(&self) -> String {
        self.shutdown_msg.lock().unwrap().clone()
    }

    /// `MCUConnectHelper.force_local_shutdown`
    pub fn force_local_shutdown(&self) {
        self.is_shutdown.store(true, Ordering::SeqCst);
        self.shutdown(true);
    }

    /// `MCUConnectHelper._handle_starting`
    fn handle_starting(&self, _params: &Params) {
        if !self.is_shutdown.load(Ordering::SeqCst) {
            self.printer().invoke_async_shutdown(format!("MCU '{}' spontaneous restart", self.name));
        }
    }

    /// kiln-link --identify-only: never send emergency_stop to this board
    /// (it stays as the previous host left it; a lost board only ends the
    /// run)
    pub fn disarm_emergency_stop(&self) {
        *self.emergency_stop_cmd.lock().unwrap() = None;
    }

    /// `MCUConnectHelper._shutdown`
    pub fn shutdown(&self, force: bool) {
        let cmd = self.emergency_stop_cmd.lock().unwrap().clone();
        let Some(cmd) = cmd else { return };
        if self.is_shutdown.load(Ordering::SeqCst) && !force {
            return;
        }
        self.serial.raw_send(&cmd, 0, 0, self.serial.get_default_command_queue());
    }

    /// `MCUConnectHelper._analyze_shutdown`
    pub fn analyze_shutdown(&self) {
        log::info(&format!(
            "MCU '{}' shutdown: {}\n{}\n{}",
            self.name, self.shutdown_msg.lock().unwrap(), self.clocksync.dump_debug(), self.serial.dump_debug()
        ));
    }

    /// `MCUConnectHelper.check_timeout` for a host with its own shutdown:
    /// the message to invoke_shutdown with (then `serial.abort_wait_acks`)
    pub fn check_timeout_msg(&self, eventtime: f64) -> Option<String> {
        if self.clocksync.is_active() || self.is_fileoutput() || self.is_timeout.load(Ordering::SeqCst) {
            return None;
        }
        self.is_timeout.store(true, Ordering::SeqCst);
        log::info(&format!("Timeout with MCU '{}' (eventtime={:.6})", self.name, eventtime));
        Some(format!("Lost communication with MCU '{}'", self.name))
    }

    /// `MCUConnectHelper.check_timeout`
    pub fn check_timeout(&self, eventtime: f64) {
        if self.clocksync.is_active() || self.is_fileoutput() || self.is_timeout.load(Ordering::SeqCst) {
            return;
        }
        self.is_timeout.store(true, Ordering::SeqCst);
        log::info(&format!("Timeout with MCU '{}' (eventtime={:.6})", self.name, eventtime));
        self.printer().invoke_shutdown(&format!("Lost communication with MCU '{}'", self.name));
        self.serial.abort_wait_acks();
    }

    pub fn is_timeout(&self) -> bool {
        self.is_timeout.load(Ordering::SeqCst)
    }

    /// `MCU.calibrate_clock`: the clocksync's, then check_timeout.
    pub fn calibrate_clock(&self, print_time: f64, eventtime: f64) -> (f64, f64) {
        let r = self.clocksync.calibrate_clock(print_time, eventtime);
        self.check_timeout(eventtime);
        r
    }

    /// The `stats` numbers (mcu_awake's tick_awake, tick_avg, tick_stddev)
    pub fn task_stats(&self) -> (f64, f64, f64) {
        let s = *self.stats.lock().unwrap();
        (s.tick_awake, s.tick_avg, s.tick_stddev)
    }

    /// `MCUStatsHelper._handle_mcu_stats`
    fn handle_mcu_stats(&self, params: &Params) {
        let count = params.int("count").unwrap_or(0);
        let tick_sum = params.int("sum").unwrap_or(0);
        let mcu_freq = *self.mcu_freq.lock().unwrap();
        let c = 1.0 / (count as f64 * mcu_freq);
        let mut s = self.stats.lock().unwrap();
        s.tick_avg = tick_sum as f64 * c;
        let tick_sumsq = params.int("sumsq").unwrap_or(0) as f64 * *self.stats_sumsq_base.lock().unwrap();
        let diff = count as f64 * tick_sumsq - ((tick_sum as i128) * (tick_sum as i128)) as f64;
        s.tick_stddev = c * diff.max(0.).sqrt();
        s.tick_awake = tick_sum as f64 / mcu_freq;
    }

    /// `MCUStatsHelper.stats`: (active=false, "name: text"); also updates
    /// `last_stats` as klippy's get_status does.
    pub fn stats(&self) -> String {
        let s = *self.stats.lock().unwrap();
        let load = format!(
            "mcu_awake={:.03} mcu_task_avg={:.06} mcu_task_stddev={:.06}",
            s.tick_awake, s.tick_avg, s.tick_stddev
        );
        let stats = [load, self.serial.stats(), self.clocksync.stats()].join(" ");
        let mut last = Map::new();
        for part in stats.split_whitespace() {
            if let Some((k, v)) = part.split_once('=') {
                let j = if v.contains('.') {
                    v.parse::<f64>().ok().map(Json::from)
                } else {
                    v.parse::<i64>().ok().map(Json::from)
                };
                if let Some(j) = j {
                    last.insert(k.to_string(), j);
                }
            }
        }
        *self.last_stats.lock().unwrap() = last;
        format!("{}: {}", self.name, stats)
    }

    fn mcu_freq(&self) -> f64 {
        *self.mcu_freq.lock().unwrap()
    }

    /// `seconds_to_clock`
    pub fn seconds_to_clock(&self, time: f64) -> i64 {
        (time * self.mcu_freq()) as i64
    }

    /// `get_query_slot`
    pub fn get_query_slot(&self, oid: i64) -> i64 {
        let slot = self.seconds_to_clock(oid as f64 * 0.01);
        let t = (self.estimated_print_time(sys::monotonic()) + 1.5) as i64;
        self.clocksync.print_time_to_clock(t as f64) + slot
    }

    /// Fill the clock placeholders of an init command (what the module's
    /// `_build_config` computes at finalize time).
    fn resolve(&self, cmd: &str) -> String {
        let mut out = cmd.to_string();
        if out.contains("{query_slot}") {
            let oid = cmd
                .split_whitespace()
                .find_map(|a| a.strip_prefix("oid="))
                .and_then(|v| v.parse::<i64>().ok())
                .unwrap_or(0);
            out = out.replace("{query_slot}", &self.get_query_slot(oid).to_string());
        }
        while let Some(i) = out.find("{print_clock:") {
            let j = out[i..].find('}').map(|j| i + j).unwrap_or(out.len() - 1);
            let secs: f64 = out[i + 13..j].parse().unwrap_or(0.);
            let printtime = self.estimated_print_time(sys::monotonic());
            let clock = self.clocksync.print_time_to_clock(printtime + secs);
            out.replace_range(i..=j, &clock.to_string());
        }
        out
    }

    /// `MCUConfigHelper._finalize_config`: allocate_oids first, CRC of the
    /// config commands, finalize_config last.
    pub fn finalize_config(&self) -> (Vec<String>, Vec<String>, Vec<String>) {
        let mut config_cmds = vec![format!("allocate_oids count={}", self.cfg.oid_count)];
        config_cmds.extend(self.cfg.config_cmds.iter().cloned());
        let encoded_config = config_cmds.join("\n");
        let crc = crc32(encoded_config.as_bytes());
        *self.config_crc.lock().unwrap() = crc;
        config_cmds.push(format!("finalize_config crc={crc}"));
        let restart: Vec<String> = self.cfg.restart_cmds.iter().map(|c| self.resolve(c)).collect();
        let init: Vec<String> = self.cfg.init_cmds.iter().map(|c| self.resolve(c)).collect();
        (config_cmds, restart, init)
    }

    /// `MCUConfigHelper._send_get_config`
    fn send_get_config(&self) -> Result<ConfigParams, Error> {
        self.send_get_config_w(&mut ThreadWait)
    }

    /// The `get_config` query (CommandQueryWrapper.send, SerialRetryCommand)
    /// and its answer, without the shutdown checks
    pub fn query_config_w<W: Wait>(&self, w: &mut W) -> Result<ConfigParams, Error> {
        let mp = self.serial.get_msgparser();
        mp.lookup_command("get_config").map_err(|e| Error(e.0))?;
        mp.lookup_command("config is_config=%c crc=%u is_shutdown=%c move_count=%hu").map_err(|e| Error(e.0))?;
        if self.is_fileoutput() {
            return Ok(ConfigParams { is_config: 0, move_count: 500, crc: 0, is_shutdown: 0 });
        }
        let p = self.serial.send_with_response_w(w, "get_config", "config")?;
        Ok(ConfigParams {
            is_config: p.int("is_config").unwrap_or(0),
            crc: p.int("crc").unwrap_or(0),
            is_shutdown: p.int("is_shutdown").unwrap_or(0),
            move_count: p.int("move_count").unwrap_or(0),
        })
    }

    /// `MCUConfigHelper._send_get_config` with the caller's waits
    pub fn send_get_config_w<W: Wait>(&self, w: &mut W) -> Result<ConfigParams, Error> {
        let mp = self.serial.get_msgparser();
        mp.lookup_command("get_config").map_err(|e| Error(e.0))?;
        mp.lookup_command("config is_config=%c crc=%u is_shutdown=%c move_count=%hu").map_err(|e| Error(e.0))?;
        if self.is_fileoutput() {
            return Ok(ConfigParams { is_config: 0, move_count: 500, crc: 0, is_shutdown: 0 });
        }
        let p = self.serial.send_with_response_w(w, "get_config", "config")?;
        let config_params = ConfigParams {
            is_config: p.int("is_config").unwrap_or(0),
            crc: p.int("crc").unwrap_or(0),
            is_shutdown: p.int("is_shutdown").unwrap_or(0),
            move_count: p.int("move_count").unwrap_or(0),
        };
        if self.is_shutdown.load(Ordering::SeqCst) {
            return Err(self.err(format!(
                "MCU '{}' error during config: {}", self.name, self.shutdown_msg.lock().unwrap())));
        }
        if config_params.is_shutdown != 0 {
            return Err(self.err(format!("Can not update MCU '{}' config as it is shutdown", self.name)));
        }
        Ok(config_params)
    }

    /// klippy:connect for this MCU: `MCUConfigHelper._connect`
    pub fn connect(&self) -> Result<(), Error> {
        let config_params = self.send_get_config()?;
        let cfg_init_cmds = if config_params.is_config == 0 {
            // Not configured - sending full config will be required
            let (config_cmds, _restart, init) = self.finalize_config();
            log::info(&format!("Sending MCU '{}' printer configuration...", self.name));
            [config_cmds, init].concat()
        } else {
            // Already configured - may need to only send init commands
            let (_config, restart, init) = self.finalize_config();
            let crc = *self.config_crc.lock().unwrap();
            if config_params.crc != crc as i64 {
                return Err(self.err(format!("MCU '{}' CRC does not match config", self.name)));
            }
            [restart, init].concat()
        };
        if let Some(want) = self.cfg.expect_crc {
            let crc = *self.config_crc.lock().unwrap();
            if crc != want {
                log::warning(&format!("MCU '{}' config crc {} differs from the expected {}", self.name, crc, want));
            }
        }
        // Send config and init messages
        for c in &cfg_init_cmds {
            self.serial.send(c, 0, 0).map_err(|e| {
                if e.0.contains("Unknown value") && e.0.contains("pin") {
                    self.err(format!("Pin is not a valid pin name on mcu '{}': {}", self.name, e.0))
                } else {
                    e
                }
            })?;
        }
        *self.sent_cmds.lock().unwrap() = cfg_init_cmds;
        let config_params = self.send_get_config()?;
        if config_params.is_config == 0 && !self.is_fileoutput() {
            return Err(self.err(format!("Unable to configure MCU '{}'", self.name)));
        }
        let move_count = config_params.move_count;
        *self.move_count.lock().unwrap() = move_count;
        log::info(&format!("Configured MCU '{}' ({} moves)", self.name, move_count));
        Ok(())
    }

    /// `MCUStatsHelper._ready`: warn when the MCU runs off its CLOCK_FREQ.
    pub fn ready(&self) {
        if self.is_fileoutput() {
            return;
        }
        let mcu_freq = self.mcu_freq();
        let systime = sys::monotonic();
        let calc_freq = (self.clocksync.get_clock(systime + 1.) - self.clocksync.get_clock(systime)) as f64;
        let freq_diff = (mcu_freq - calc_freq).abs();
        let mcu_freq_mhz = (mcu_freq / 1000000. + 0.5) as i64;
        let calc_freq_mhz = (calc_freq / 1000000. + 0.5) as i64;
        if freq_diff > mcu_freq * 0.01 && mcu_freq_mhz != calc_freq_mhz {
            log::warning(&format!(
                "MCU '{}' configured for {}Mhz but running at {}Mhz!", self.name, mcu_freq_mhz, calc_freq_mhz));
        }
    }
}
