//! `kiln-host --live-replay SCENARIO.json`: kiln-host's live mode on
//! tools/edge-oracle/live-replay's scripted clock and boards, writing the
//! trace live_replay.py writes for Python klippy (stage 6 M). Every line
//! but the stream sections; tools/edge-oracle/live-replay/host_replay.py
//! adds those from the step stream files (`--streams DIR`).
//!
//! What is scripted, as live_replay.py does it:
//! - the clock: kiln-reactor's script clock (monotonic, _sys_pause) and
//!   its `Hooks::poll` in place of `_check_fd_activity`: a sleep moves
//!   the clock to `min(now + 1, max(now + 0.001, _next_timer))` or to the
//!   next event if earlier, a busy pass by busy_cost; then the due events
//!   (board messages, acks and aio completions, G-code writes, the end),
//!   then the real fds (the G-code socket before the async pipe, as
//!   SelectReactor's `_read_fds`) without waiting
//! - the boards: kiln-serial's scripted session per MCU (the dictionary
//!   file, every send to the trace, acks `rtt` after the release, board
//!   messages framed, trdispatch's fast readers first, then the handlers;
//!   the delivery queue's handlers at once, as klippy's thread runs them)
//! - aio_executor: each call completes io_cost later (an event)
//! - API clients (stage 7 accelerometer): a socketpair per scenario
//!   client, kiln-host's end an accepted webhooks connection, the
//!   messages it gets traced; /tmp/ files go to the run's ${WORK}/tmp/,
//!   the scenario's out_files traced after the run
//! - fixed: the start line's wall clock, statistics' sysload, cputime and
//!   memavail; serial stats and dumps empty
//!
//! kiln-host loads the config before the reactor runs (klippy does it in
//! `_connect`, timer #1): the trace numbers the load's timers from #2 and
//! gives `_connect`'s callback #1, and the load's log lines come after
//! `_connect`'s timer line (the start line before it).
//!
//! Timer lines name klippy's Python callback (NAMES: kiln-host's name ->
//! module:qualname, the object in brackets as live_replay.py's fname);
//! kiln-host's own timers with no klippy counterpart (HIDDEN) get no
//! number and no line.

use std::cell::RefCell;
use std::collections::{BinaryHeap, HashMap};
use std::os::fd::FromRawFd;
use std::rc::Rc;
use std::sync::Arc;

use kiln_proto::Value;
use kiln_reactor::{Completion, Hooks, ScriptClock, TimerUse};
use kiln_serial::log as klog;
use kiln_serial::serialhdl::{DeliveryQueue, ScriptAck, ScriptSend, SerialReader};
use serde_json::Value as J;

use crate::printer::{self, Host, StartConfig};
use crate::pyval::{self, PyVal};

/// live_replay.py FORMAT
const FORMAT: i64 = 1;

/// Event classes at equal times (live_replay.py EV_*): board messages,
/// tty events (stage 7), acks and aio completions, G-code writes, API
/// client events (stage 7 accelerometer), the end
const EV_BOARD: u8 = 1;
const EV_TTY: u8 = 2;
const EV_ACK: u8 = 3;
const EV_GCODE: u8 = 4;
const EV_API: u8 = 5;
const EV_END: u8 = 6;

/// kiln-host's timer names -> klippy's (module:qualname)
const NAMES: &[(&str, &str)] = &[
    ("_connect", "klippy:Printer._connect"),
    ("_get_clock_event", "clocksync:ClockSync._get_clock_event"),
    ("_flush_handler", "extras.motion_queuing:PrinterMotionQueuing._flush_handler"),
    ("generate_stats", "extras.statistics:PrinterStats.generate_stats"),
    ("check_event", "extras.verify_heater:HeaterCheck.check_event"),
    ("timeout_handler", "extras.idle_timeout:IdleTimeout.timeout_handler"),
    ("set_latency_notifier", "extras.garbage_collection:GarbageCollection._handle_ready_latency.<locals>.set_latency_notifier"),
    ("_priming_handler", "toolhead:ToolHead._priming_handler"),
    ("_process_data", "gcode:GCodeIO._process_data"),
    ("callback", "extras.heater_fan:PrinterHeaterFan.callback"),
    ("_check", "extras.adc_filament_sensor:AdcFilamentSensor._check"),
    ("_runout_event_handler", "extras.filament_switch_sensor:RunoutHelper._runout_event_handler"),
    ("_insert_event_handler", "extras.filament_switch_sensor:RunoutHelper._insert_event_handler"),
    ("enable_disable_cb", "extras.tmc:TMCCommandHelper._handle_stepper_enable.<locals>.enable_disable_cb"),
    ("_do_periodic_check", "extras.tmc:TMCErrorCheck._do_periodic_check"),
    ("work_handler", "extras.virtual_sdcard:VirtualSD.work_handler"),
    ("log_debug_data", "extras.virtual_sdcard:VirtualSD._handle_analyze_shutdown.<locals>.log_debug_data"),
    ("invoke_shutdown", "klippy:Printer.invoke_async_shutdown.<locals>.<lambda>"),
    // stage 7: Kiln's extras (kiln-host's timers take the Python method's
    // name; the object in brackets where klippy's has a `name`: the IFS's
    // is "ifs")
    ("_status_event", "extras.ifs:IFS._status_event"),
    ("_presence_event", "extras.ifs:IFS._presence_event"),
    ("_reconnect_event", "extras.ifs:IFS._reconnect_event"),
    ("_led_event", "extras.ifs:IFS._led_event"),
    ("_watch_print", "extras.ifs:IFS._watch_print"),
    ("_ready_prefeed", "extras.ifs:IFS._ready_prefeed"),
    ("_ready_zmod_restore", "extras.ifs:IFS._ready_zmod_restore"),
    ("_catch_print_start", "extras.ifs:IFS._catch_print_start"),
    ("_check_refill", "extras.ifs:IFS._check_refill"),
    // stage 7 I3a: _check_refill's lambda (_do_refill) and _runout_off's
    // restore callback
    ("_do_refill_lambda", "extras.ifs:IFS._check_refill.<locals>.<lambda>"),
    ("runout_on", "extras.ifs:IFS._runout_off.<locals>.restore.<locals>.runout_on"),
    ("_monitor_event", "extras.ad5x_weight:AD5XWeight._monitor_event"),
    // stage 8 S0 (Kiln 5710f99f): the weighing board's reconnect
    ("_weight_reconnect", "extras.ad5x_weight:AD5XWeight._reconnect"),
    ("_watch", "extras.ad5x_sound:AD5XSound._watch"),
    ("_pause", "extras.ad5x_nozzle_guard:NozzleGuard._trip.<locals>.<lambda>"),
    ("_poll_job", "extras.ad5x_plugins:AD5XPlugins._poll_job"),
    ("_poll_root", "extras.ad5x_plugins:AD5XPlugins._poll_root"),
    ("_next_root_update", "extras.ad5x_plugins:AD5XPlugins._next_root_update"),
    // stage 7 R (l21-resume)
    ("_tick", "extras.ad5x_resume:Ad5xResume._tick"),
    // the oracle's test module [edge_hooks] (l16-weight-errors)
    ("_stats", "extras.edge_hooks:EdgeHooks._stats"),
    // stage 7 accelerometer: the batch timer, an API request's callback
    ("_proc_batch", "extras.bulk_sensor:BatchBulkHelper._proc_batch"),
    ("_process_request", "webhooks:ClientConnection.process_received.<locals>.<lambda>"),
    // stage 7 S: an API query (objects/query), the wizard's step callback
    // and its ready-time save
    ("_do_query", "webhooks:QueryStatusHelper._do_query"),
    ("_start_lambda", "extras.ad5x_setup:AD5XSetup._start.<locals>.<lambda>"),
    ("_handle_ready_lambda", "extras.ad5x_setup:AD5XSetup._handle_ready.<locals>.<lambda>"),
    // stage 7 F: a delayed_gcode (l65-heater-idle's _HEATER_IDLE_TICK)
    ("_gcode_timer_event", "extras.delayed_gcode:DelayedGcode._gcode_timer_event"),
    // stage 7 F: pcb_fan_watch's poll (l68-pcb-fan)
    ("pcb_callback", "extras.pcb_fan_watch:PCBFanWatch.callback"),
    // stage 12: the optional modules' timers
    ("controller_callback", "extras.controller_fan:ControllerFan.callback"),
    // stage 15: buttons.py's callbacks (gcode_button)
    ("_buttons_state_lambda", "extras.buttons:MCU_buttons.handle_buttons_state.<locals>.<lambda>"),
    ("_adc_call_button_lambda", "extras.buttons:MCU_ADC_buttons.call_button.<locals>.<lambda>"),
    ("_debounce_event", "extras.buttons:DebounceButton._debounce_event"),
    ("_sample_pi_temperature", "extras.temperature_host:Temperature_HOST._sample_pi_temperature"),
    ("_temperature_update_event", "extras.temperature_combined:PrinterSensorCombined._temperature_update_event"),
    // batch hw
    ("_extruder_pos_update_event", "extras.filament_motion_sensor:EncoderSensor._extruder_pos_update_event"),
    ("reactor_cb", "extras.led:LEDHelper._check_transmit.<locals>.reactor_cb"),
    ("_render", "extras.output_pin:PrinterTemplateEvaluator._render"),
    ("_sample_htu21d", "extras.htu21d:HTU21D._sample_htu21d"),
    ("_sample_sht3x", "extras.sht3x:SHT3X._sample_sht3x"),
    ("_sample_aht", "extras.aht10:AHTBase._sample_aht"),
    ("_sample_lm75", "extras.lm75:LM75._sample_lm75"),
    ("tsl_extrude_factor_update_event", "extras.tsl1401cl_filament_width_sensor:FilamentWidthSensor.extrude_factor_update_event"),
    ("hall_extrude_factor_update_event", "extras.hall_filament_width_sensor:HallFilamentWidthSensor.extrude_factor_update_event"),
    ("_sample_bme280", "extras.bme280:BME280._sample_bme280"),
    ("_sample_bme680", "extras.bme280:BME280._sample_bme680"),
    ("_sample_bmp180", "extras.bme280:BME280._sample_bmp180"),
    ("_sample_bmp388", "extras.bme280:BME280._sample_bmp388"),
    ("_query_tmc", "extras.tmc:TMCStallguardDump._query_tmc"),
    ("_wait_for_trigger", "extras.bltouch:BLTouchProbe._wait_for_trigger"),
    ("AutoProbeHelper.callback", "extras.manual_probe:AutoProbeHelper.callback"),
    // batch hw2
    ("_ads_process_sample", "extras.ads1x1x:ADS1X1X_pin._process_sample"),
    ("_check_kick_next", "extras.temperature_probe:TemperatureProbe._check_kick_next"),
];

/// kiln-host's timers klippy has no timer for: the delivery queue's
/// callback (the replay delivers at once), the half-duplex poll (no
/// SERIAL_RS485_TDD board)
const HIDDEN: &[&str] = &["serial_response", "_tdd_poll_event"];

/// The scenario (make_scenarios.py's JSON)
struct Scenario {
    name: String,
    config: String,
    start: f64,
    end: f64,
    rtt: f64,
    busy_cost: f64,
    io_cost: f64,
    status: Vec<String>,
    gcode: Vec<(f64, String)>,
    board: Vec<(f64, String, String, serde_json::Map<String, J>, f64)>,
    sd_files: Vec<(String, String)>,
    mcus: Vec<(String, String)>,
    /// stage 7: the scripted ttys (path, present at start)
    ttys: Vec<(String, bool)>,
    /// their events: (time, path, kind r/hup/present, arg)
    tty: Vec<(f64, String, String, J)>,
    /// the spawns' scripts in spawn order: (rc, duration, output)
    spawn: Vec<(i32, f64, String)>,
    /// plugin dirs whose extras the config loads (kiln-host: native ports)
    plugins: Vec<String>,
    /// stage 7 R: files whose text is traced when it changes (${WORK} paths)
    files: Vec<String>,
    /// stage 7 accelerometer: API client events (time, client, request
    /// text; None: the client closes)
    api: Vec<(f64, String, Option<String>)>,
    /// files traced after the run (paths as klippy writes them)
    out_files: Vec<String>,
}

/// A json.loads value as serde_json's (the floats exactly as Python
/// parses them: serde_json's own parse may be an ulp off)
fn py2j(v: &PyVal) -> J {
    match v {
        PyVal::None => J::Null,
        PyVal::Bool(b) => J::Bool(*b),
        PyVal::Int(i) => J::from(*i as i64),
        PyVal::Float(f) => J::from(*f),
        PyVal::Str(s) => J::String(s.clone()),
        PyVal::List(a) | PyVal::Tuple(a) => J::Array(a.iter().map(py2j).collect()),
        PyVal::Dict(d) => J::Object(
            d.iter()
                .map(|(k, v)| (if let PyVal::Str(s) = k { s.clone() } else { String::new() }, py2j(v)))
                .collect(),
        ),
        _ => J::Null,
    }
}

fn parse_scenario(text: &str) -> Result<Scenario, String> {
    let j = py2j(&pyval::json_loads(text).map_err(|e| format!("scenario: {e}"))?);
    let f = |k: &str| j.get(k).and_then(J::as_f64).ok_or_else(|| format!("scenario: no {k}"));
    let s = |k: &str| j.get(k).and_then(J::as_str).map(str::to_string).ok_or_else(|| format!("scenario: no {k}"));
    if j.get("format").and_then(J::as_i64) != Some(FORMAT) {
        return Err(format!("live replay: scenario format {:?}, want {FORMAT}", j.get("format")));
    }
    let mut gcode = Vec::new();
    for g in j.get("gcode").and_then(J::as_array).into_iter().flatten() {
        gcode.push((g[0].as_f64().ok_or("scenario: gcode time")?, g[1].as_str().ok_or("scenario: gcode text")?.to_string()));
    }
    let mut board = Vec::new();
    for b in j.get("board").and_then(J::as_array).into_iter().flatten() {
        let args = b[3].as_object().cloned().ok_or("scenario: board args")?;
        board.push((
            b[0].as_f64().ok_or("scenario: board time")?,
            b[1].as_str().ok_or("scenario: board mcu")?.to_string(),
            b[2].as_str().ok_or("scenario: board name")?.to_string(),
            args,
            b[4].as_f64().unwrap_or(0.),
        ));
    }
    let mut sd_files: Vec<(String, String)> = j
        .get("sd_files")
        .and_then(J::as_object)
        .map(|o| o.iter().map(|(k, v)| (k.clone(), v.as_str().unwrap_or("").to_string())).collect())
        .unwrap_or_default();
    kiln_py::sort(&mut sd_files);
    let mcus = j
        .get("mcus")
        .and_then(J::as_object)
        .map(|o| o.iter().map(|(k, v)| (k.clone(), v.as_str().unwrap_or("").to_string())).collect())
        .unwrap_or_default();
    let mut ttys: Vec<(String, bool)> = j
        .get("ttys")
        .and_then(J::as_object)
        .map(|o| o.iter().map(|(k, v)| (k.clone(), v.get("present").and_then(J::as_bool).unwrap_or(true))).collect())
        .unwrap_or_default();
    kiln_py::sort(&mut ttys);
    let mut tty = Vec::new();
    for e in j.get("tty").and_then(J::as_array).into_iter().flatten() {
        tty.push((
            e[0].as_f64().ok_or("scenario: tty time")?,
            e[1].as_str().ok_or("scenario: tty path")?.to_string(),
            e[2].as_str().ok_or("scenario: tty kind")?.to_string(),
            e[3].clone(),
        ));
    }
    let spawn = j
        .get("spawn")
        .and_then(J::as_array)
        .map(|a| {
            a.iter()
                .map(|e| {
                    (
                        e.get("rc").and_then(J::as_i64).unwrap_or(0) as i32,
                        e.get("duration").and_then(J::as_f64).unwrap_or(0.),
                        e.get("output").and_then(J::as_str).unwrap_or("").to_string(),
                    )
                })
                .collect()
        })
        .unwrap_or_default();
    let plugins = j
        .get("plugins")
        .and_then(J::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_str().map(str::to_string)).collect())
        .unwrap_or_default();
    let files = j
        .get("files")
        .and_then(J::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_str().map(str::to_string)).collect())
        .unwrap_or_default();
    let mut api = Vec::new();
    for e in j.get("api").and_then(J::as_array).into_iter().flatten() {
        api.push((
            e[0].as_f64().ok_or("scenario: api time")?,
            e[1].as_str().ok_or("scenario: api client")?.to_string(),
            e[2].as_str().map(str::to_string),
        ));
    }
    let out_files = j
        .get("out_files")
        .and_then(J::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_str().map(str::to_string)).collect())
        .unwrap_or_default();
    let status = j
        .get("status")
        .and_then(J::as_array)
        .map(|a| a.iter().filter_map(|v| v.as_str().map(str::to_string)).collect())
        .unwrap_or_default();
    Ok(Scenario {
        name: s("name")?,
        config: s("config")?,
        start: f("start")?,
        end: f("end")?,
        rtt: f("rtt")?,
        busy_cost: f("busy_cost")?,
        io_cost: f("io_cost")?,
        status,
        gcode,
        board,
        sd_files,
        mcus,
        ttys,
        tty,
        spawn,
        plugins,
        files,
        api,
        out_files,
    })
}

enum Kind {
    /// (mcu index, name, fields, #sent_time)
    Board(usize, String, serde_json::Map<String, J>, f64),
    /// a scripted tty's event: (path, kind, arg)
    Tty(String, String, J),
    /// raw_send_wait_ack's ack: (#sent_time, #receive_time)
    Ack(ScriptAck, f64, f64),
    /// an aio_executor call's completion
    Aio(Completion<()>),
    Gcode(String),
    /// an API client's request (None: it closes)
    Api(String, Option<String>),
    End,
}

struct Ev {
    t: f64,
    cls: u8,
    seq: u64,
    kind: Kind,
}

impl PartialEq for Ev {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == std::cmp::Ordering::Equal
    }
}
impl Eq for Ev {}
impl PartialOrd for Ev {
    fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Ev {
    // a min-heap on (t, cls, seq), as heapq on the tuples
    fn cmp(&self, o: &Self) -> std::cmp::Ordering {
        o.t.total_cmp(&self.t).then(o.cls.cmp(&self.cls)).then(o.seq.cmp(&self.seq))
    }
}

struct State {
    sc: Rc<Scenario>,
    /// the scripted clock (also the trace's time)
    now: f64,
    spins: u32,
    events: BinaryHeap<Ev>,
    seq: u64,
    last_popped: Option<(f64, u8)>,
    lines: Vec<String>,
    workdir: String,
    status_last: HashMap<String, String>,
    /// stage 7 R: the scenario files' last traced text (None: no file)
    files_last: HashMap<String, Option<String>>,
    /// timer registration count -> the trace's number
    ids: HashMap<u64, u64>,
    next_id: u64,
    /// the config load runs (before the reactor)
    loading: bool,
    /// the load's log lines, traced after _connect's timer line
    pending: Vec<String>,
    /// how many of them are traced
    pending_done: usize,
    /// the load's aio_executor calls (save_variables' read)
    load_aios: Vec<LoadAio>,
    /// the index of the load aio whose pause runs now (load_pauses)
    in_load_pause: Option<usize>,
    /// the number reserved for _connect's resume timer (its first pause is
    /// the first load aio's wait, among the load's timers)
    connect_resume_id: Option<u64>,
    /// that resume timer's seq once registered (place_connect_resume)
    connect_resume_seq: Option<u64>,
    /// stage 12: the highest load timer seq when motion_queuing loaded
    /// (klippy registers its flush timer there; kiln-host's is later)
    mq_seq: Option<u64>,
    connect_id_given: bool,
    /// the G-code socket's other end
    gsock: i32,
    /// kiln-host's end of it (the G-code fd: first in select's order)
    ksock: i32,
    /// stage 7: the scenario's ttys by path, the spawns in order
    ttys: HashMap<String, TtyState>,
    procs: Vec<ProcState>,
    /// the MCUs' readers (config order) and their names
    serials: Vec<(String, Arc<SerialReader>)>,
    /// unknown kiln-host timer names seen (stderr once)
    unknown: Vec<String>,
    /// stage 7 accelerometer: the API clients by name (the harness's ends)
    api: Vec<ApiState>,
    /// connection uids given (1, 2, ... in creation order)
    api_uids: u64,
}

/// A scenario API client: the harness's end of its socketpair, the bytes
/// of a message not ended yet
struct ApiState {
    name: String,
    peer: Option<std::os::unix::net::UnixStream>,
    partial: Vec<u8>,
}

thread_local! {
    static ST: RefCell<Option<State>> = const { RefCell::new(None) };
}

fn with<R>(f: impl FnOnce(&mut State) -> R) -> Option<R> {
    ST.with(|s| s.borrow_mut().as_mut().map(f))
}

thread_local! {
    static PLUGIN_MODS: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
}

/// The scenario's plugin modules (extras::registry adds them)
pub fn plugin_modules() -> Vec<String> {
    PLUGIN_MODS.with(|m| m.borrow().clone())
}

/// A replay runs (the hooks in kiln-host's modules)
pub fn active() -> bool {
    ST.with(|s| s.borrow().is_some())
}

/// live_replay.py bits(x): the IEEE bits, 16 hex digits
fn bits(x: f64) -> String {
    format!("{:016x}", x.to_bits())
}

/// json.dumps(str)
fn jstr(s: &str) -> String {
    pyval::json_dumps(&PyVal::str(s)).unwrap_or_else(|e| e)
}

impl State {
    fn add(&mut self, text: String) {
        let line = format!("{} {}", bits(self.now), text);
        self.lines.push(line.replace(&self.workdir, "${WORK}"));
    }

    fn push(&mut self, t: f64, cls: u8, kind: Kind) {
        if let Some((lt, lc)) = self.last_popped
            && (t < lt || (t == lt && cls < lc))
        {
            panic!("live replay: event at ({t}, {cls}) before ({lt}, {lc})");
        }
        self.events.push(Ev { t, cls, seq: self.seq, kind });
        self.seq += 1;
    }

    /// the load's log lines up to `upto` (all: usize::MAX)
    fn flush_pending(&mut self, upto: usize) {
        let upto = upto.min(self.pending.len());
        while self.pending_done < upto {
            let l = self.pending[self.pending_done].clone();
            self.pending_done += 1;
            self.add(l);
        }
    }

    fn next_event_time(&self) -> Option<f64> {
        self.events.peek().map(|e| e.t)
    }

    fn pop_due(&mut self, now: f64) -> Option<Ev> {
        if self.events.peek().is_some_and(|e| e.t <= now) {
            let e = self.events.pop().unwrap();
            self.last_popped = Some((e.t, e.cls));
            return Some(e);
        }
        None
    }
}

/// The trace's name of a kiln-host timer: "module:qualname [object]"
fn py_name(name: &str) -> Option<String> {
    let (base, owner) = match name.split_once(" [") {
        Some((b, o)) => (b, Some(o.trim_end_matches(']'))),
        None => (name, None),
    };
    let py = NAMES.iter().find(|(k, _)| *k == base)?.1;
    Some(match owner {
        Some(o) => format!("{py} [{o}]"),
        None => py.to_string(),
    })
}

fn hidden(name: &str) -> bool {
    let base = name.split_once(" [").map(|(b, _)| b).unwrap_or(name);
    HIDDEN.contains(&base)
}

// ---- hooks called from kiln-host's modules ----

/// gcode.py respond_raw's output handler (live_replay.py's `out` line)
pub fn on_out(msg: &str) {
    with(|s| s.add(format!("out {}", jstr(msg))));
}

/// ReplayPrinter.invoke_shutdown: the message, unless already shut down
pub fn on_shutdown(in_shutdown_state: bool, msg: &str) {
    if !in_shutdown_state {
        with(|s| s.add(format!("shutdown {}", jstr(msg))));
    }
}

/// An aio_executor call during the config load, as klippy's printer is
/// then
#[derive(Clone)]
struct LoadAio {
    /// the highest timer registration count at the call
    timer_seq: u64,
    /// the load's log lines so far
    lines: usize,
    /// motion_queuing loaded (klippy registers its flush timer then;
    /// kiln-host at the end of its load)
    motion_queuing: bool,
    /// the scenario's status objects that exist (klippy: the others are
    /// not loaded yet, no status line during the pause)
    objects: Vec<String>,
    /// PrinterHeaters' lists as long as they are then (available_heaters,
    /// _sensors, _monitors; batch hw: a heater's temperature_host)
    heaters: Option<[usize; 3]>,
}

/// An aio_executor call during the config load (save_variables' read in
/// its __init__): klippy's _connect pauses there for io_cost, kiln-host
/// loads before the reactor runs, so the replay makes that pause at the
/// start of _connect (load_pauses), with klippy's timer numbers, log line
/// order and status objects at that point.
pub fn load_aio(p: &kiln_config::printer::Printer) {
    if !active() {
        return;
    }
    let timer_seq = crate::load::build(p).borrow().reactor.timers().iter().map(|t| t.seq()).max().unwrap_or(0);
    let motion_queuing = p.lookup_object_opt("motion_queuing").is_some();
    let heaters = p.lookup::<kiln_config::modules::heaters::Heaters>("heaters").ok().map(|ph| {
        let ph = ph.borrow();
        [ph.available_heaters.len(), ph.available_sensors.len(), ph.available_monitors.len()]
    });
    with(|s| {
        if s.loading {
            let objects = s.sc.status.iter().filter(|n| p.lookup_object_opt(n).is_some()).cloned().collect();
            let lines = s.pending.len();
            s.load_aios.push(LoadAio { timer_seq, lines, motion_queuing, objects, heaters });
        }
    });
}

/// The load's aio pauses at the start of _connect, each followed by the
/// load's log lines klippy writes after it
fn load_pauses(h: &mut Host) {
    let aios = with(|s| s.load_aios.clone()).unwrap_or_default();
    for i in 0..aios.len() {
        with(|s| s.in_load_pause = Some(i));
        let c = h.reactor.completion::<()>();
        aio_submit(&c);
        if let Err(e) = c.wait(h, kiln_reactor::NEVER) {
            panic!("live replay: the load's aio wait: {e}");
        }
        let upto = aios.get(i + 1).map(|a| a.lines).unwrap_or(usize::MAX);
        with(|s| {
            s.in_load_pause = if i + 1 < aios.len() { Some(i + 1) } else { None };
            s.flush_pending(upto)
        });
    }
}

/// motion_queuing's load: klippy's flush timer comes after the load
/// timers registered so far (register_load_timers numbers and places
/// kiln-host's there)
pub fn note_motion_queuing(p: &kiln_config::printer::Printer) {
    if !active() {
        return;
    }
    let seq = crate::load::build(p).borrow().reactor.timers().iter().map(|t| t.seq()).max().unwrap_or(0);
    with(|s| {
        if s.loading && s.mq_seq.is_none() {
            s.mq_seq = Some(seq);
        }
    });
}

/// ScriptedExecutor.submit: the call's completion io_cost later
pub fn aio_submit(c: &Completion<()>) {
    with(|s| {
        let t = s.now + s.sc.io_cost;
        s.push(t, EV_ACK, Kind::Aio(c.clone()));
    });
}

// ---- the trace's sources ----

/// klippy's logging (TraceLog): "log LEVEL JSON", an exception's type and
/// message after " | "
fn on_log(level: u8, msg: &str) {
    let lv = match level {
        klog::DEBUG => "DEBUG",
        klog::INFO => "INFO",
        klog::WARNING => "WARNING",
        _ => "ERROR",
    };
    // logging.exception's text (kiln-serial log::exception, log_exception)
    const TB: &str = "\nTraceback (most recent call last):\n  (kiln-host: no Python traceback)\n";
    // log::exception_nl: a message that ends in a newline
    const TB_NL: &str = "\nTraceback (most recent call last):\n  (kiln-host: no Python traceback; the message ends in a newline)\n";
    let exc_text = |header: &str, exc: &str, nl: &str| {
        let (ty, m) = exc.split_once(": ").unwrap_or((exc, ""));
        let ty = ty.rsplit('.').next().unwrap_or(ty);
        format!("{header}{nl} | {ty}: {m}")
    };
    let text = match (msg.split_once(TB_NL), msg.split_once(TB)) {
        (Some((header, exc)), _) => exc_text(header, exc, "\n"),
        (None, Some((header, exc))) => exc_text(header, exc, ""),
        _ => msg.to_string(),
    };
    with(|s| {
        let line = format!("log {lv} {}", jstr(&text));
        if s.loading && !text.starts_with("Start printer at ") {
            s.pending.push(line);
        } else {
            s.add(line);
        }
    });
}

/// A message as text: name field=value, buffers as hex (msg_text)
fn msg_text(m: &kiln_proto::Message) -> String {
    let mut out = vec![m.name.clone()];
    for f in &m.fields {
        let v = match &f.value {
            Value::Int(i) => i.to_string(),
            Value::Enum(e) => e.clone(),
            Value::Bytes(b) => b.iter().map(|x| format!("{x:02x}")).collect(),
        };
        out.push(format!("{}={v}", f.name));
    }
    out.join(" ")
}

/// ScriptedSerial.traced_send: the send line, its release time (a
/// min_clock is held until clocksync's estimate says the board is there),
/// the ack rtt after the release
fn on_send(serial: &SerialReader, s: ScriptSend<'_>) {
    let text = match serial.get_msgparser().parse_at(s.cmd, 0) {
        Ok((m, _)) => msg_text(&m),
        Err(e) => format!("?{}", e.0),
    };
    let mut parts = vec![format!("send {} {text} min={} req={}", serial.mcu_name, s.minclock, s.reqclock)];
    if s.ack.is_some() {
        parts.push("ack".into());
    }
    if s.trdispatch {
        parts.push("trdispatch".into());
    }
    let ce = serial.script_clock_est();
    with(|st| {
        st.add(parts.join(" "));
        let now = st.now;
        let mut release = now;
        if s.minclock != 0
            && let Some(ce) = ce
            && ce.est_freq != 0.
        {
            let r = ce.conv_time + (s.minclock as i128 - ce.conv_clock as i128) as f64 / ce.est_freq;
            if r > release {
                release = r;
            }
        }
        if let Some(ack) = s.ack {
            let t = release + st.sc.rtt;
            st.push(t, EV_ACK, Kind::Ack(ack, now, t));
        }
    });
}

/// Encode a board message from its JSON form (buffers as hex,
/// enumerations by name)
fn encode_board(mp: &kiln_proto::MessageParser, name: &str, args: &serde_json::Map<String, J>) -> Result<Vec<u8>, String> {
    let mf = mp.format_by_name(name).ok_or_else(|| format!("live replay: no message {name}"))?;
    let mut vals: Vec<(String, Value)> = Vec::new();
    for p in &mf.params {
        let v = args.get(&p.name).ok_or_else(|| format!("live replay: {name} without {}", p.name))?;
        let val = if p.is_dynamic_string() {
            Value::Bytes(kiln_proto::pyfmt::parse_buffer(v.as_str().unwrap_or("")).map_err(|e| e.0)?)
        } else if p.is_int() {
            Value::Int(v.as_i64().ok_or_else(|| format!("live replay: {name}.{} not an int", p.name))?)
        } else {
            Value::Enum(v.as_str().unwrap_or("").to_string())
        };
        vals.push((p.name.clone(), val));
    }
    let list: Vec<(&str, Value)> = vals.iter().map(|(k, v)| (k.as_str(), v.clone())).collect();
    mf.encode_by_name(&list).map_err(|e| e.0)
}

/// Harness.deliver_board: the recv line, trdispatch's fast reader, the
/// handler (the delivery queue's at once)
fn deliver_board(h: &mut Host, t: f64, i: usize, name: &str, args: &serde_json::Map<String, J>, sent: f64) {
    let Some(serial) = with(|s| s.serials[i].1.clone()) else { return };
    if serial.get_serialqueue().is_none() {
        return;
    }
    let mp = serial.get_msgparser();
    let payload = encode_board(&mp, name, args).unwrap_or_else(|e| panic!("{e}"));
    let m = serial.script_parse(&payload, sent, t).unwrap_or_else(|e| panic!("live replay: {e}"));
    let line = format!("recv {} {} sent={}", serial.mcu_name, msg_text(&m.params.msg), bits(sent));
    with(|s| s.add(line));
    serial.script_deliver(m);
    super::mcu::deliver(h, i);
}

/// get_status of the scenario's objects when it changed (after_step)
fn after_step(h: &mut Host, eventtime: f64) {
    let Some((sc, pause, pause_heaters)) = with(|s| (s.sc.clone(), s.in_load_pause.map(|i| s.load_aios[i].objects.clone()), s.in_load_pause.and_then(|i| s.load_aios[i].heaters))) else { return };
    for name in &sc.status {
        if !h.printer.has_object(name) || pause.as_ref().is_some_and(|o| !o.contains(name)) {
            continue;
        }
        let mut status = h.get_status(name, eventtime);
        // the heaters' lists as they were at the pause
        if let (Some(n), "heaters", Some(Ok(PyVal::Dict(items)))) = (pause_heaters, name.as_str(), status.as_mut()) {
            for (k, v) in items.iter_mut() {
                let keep = match k {
                    PyVal::Str(k) if k == "available_heaters" => n[0],
                    PyVal::Str(k) if k == "available_sensors" => n[1],
                    PyVal::Str(k) if k == "available_monitors" => n[2],
                    _ => continue,
                };
                if let PyVal::List(l) = v {
                    l.truncate(keep);
                }
            }
        }
        let st = match status {
            Some(Ok(v)) => pyval::json_dumps_sorted(&v).unwrap_or_else(|e| format!("?{e}")),
            Some(Err(e)) => format!("?{e}"),
            None => format!("?no status of {name}"),
        };
        with(|s| {
            if s.status_last.get(name) != Some(&st) {
                s.status_last.insert(name.clone(), st.clone());
                s.add(format!("status {name} {st}"));
            }
        });
    }
    // stage 7 R: the scenario's files (live_replay.py after_step)
    for path in &sc.files {
        with(|s| {
            let real = path.replace("${WORK}", &s.workdir);
            // read as latin-1 text
            let text = std::fs::read(&real).ok().map(|b| b.iter().map(|&c| c as char).collect::<String>());
            if s.files_last.get(path) != Some(&text) {
                s.files_last.insert(path.clone(), text.clone());
                let j = match &text {
                    Some(t) => jstr(t),
                    None => "null".into(),
                };
                s.add(format!("file {path} {j}"));
            }
        });
    }
}

/// Harness.deliver_due
fn deliver_due(h: &mut Host, now: f64) {
    loop {
        let Some(e) = with(|s| s.pop_due(now)).flatten() else { return };
        match e.kind {
            Kind::Board(i, name, args, sent) => deliver_board(h, e.t, i, &name, &args, sent),
            Kind::Tty(path, kind, arg) => deliver_tty(&path, &kind, &arg),
            Kind::Ack(ack, sent, recv) => ack.complete(sent, recv),
            Kind::Aio(c) => h.reactor.async_complete(&c, ()),
            Kind::Gcode(text) => {
                let fd = with(|s| {
                    s.add(format!("in {}", jstr(&text)));
                    s.gsock
                })
                .unwrap();
                write_all(fd, text.as_bytes());
            }
            Kind::Api(name, text) => deliver_api(h, &name, text.as_deref()),
            Kind::End => h.request_exit("exit"),
        }
        after_step(h, now);
    }
}

fn write_all(fd: i32, mut b: &[u8]) {
    while !b.is_empty() {
        // SAFETY: our socket, a live buffer
        let n = unsafe { libc::write(fd, b.as_ptr() as *const libc::c_void, b.len()) };
        if n <= 0 {
            panic!("live replay: G-code write: {}", std::io::Error::last_os_error());
        }
        b = &b[n as usize..];
    }
}

/// ScriptedReactor._check_fd_activity
fn poll(h: &mut Host, timeout: f64, next_timer: f64, _fds: &[(i32, i16)]) -> Vec<(i32, i16)> {
    let (now, gsock, ksock) = with(|s| {
        let mut now = s.now;
        if timeout != 0. {
            // _calc_sleep_time's min(1., max(.001, next_timer - now))
            // without the subtraction
            let lo = if next_timer > now + 0.001 { next_timer } else { now + 0.001 };
            let mut target = if lo < now + 1. { lo } else { now + 1. };
            if let Some(ne) = s.next_event_time()
                && ne < target
            {
                target = ne;
            }
            if target > now {
                now = target;
            }
            s.spins = 0;
        } else {
            now += s.sc.busy_cost;
            s.spins += 1;
            if s.spins > 200000 {
                panic!("live replay: reactor busy at {now}");
            }
        }
        s.now = now;
        for (_, r) in &s.serials {
            r.set_script_now(now);
        }
        (now, s.gsock, s.ksock)
    })
    .unwrap();
    deliver_due(h, now);
    // G-code responses: drained
    let mut buf = [0u8; 65536];
    // SAFETY: our non-blocking socket, a stack buffer
    while unsafe { libc::read(gsock, buf.as_mut_ptr() as *mut libc::c_void, buf.len()) } > 0 {}
    // the API clients' messages (live_replay.py ApiClient.drain)
    with(|s| {
        let mut order: Vec<usize> = (0..s.api.len()).collect();
        kiln_py::sort_by(&mut order, |a, b| s.api[*a].name.cmp(&s.api[*b].name));
        for k in order {
            api_drain(s, k);
        }
    });
    // select(_read_fds, ...) without waiting: the G-code fd (registered in
    // Printer.__init__), the async pipe (run()), then the fds the modules
    // registered (a scripted tty, an API client's connection), in
    // registration order; the fds as they are after the events (an API
    // client made by one is selected in this pass, as klippy's
    // _read_fds)
    let fds = &h.reactor.fds_now();
    let pipe = h.reactor.pipe_read_fd();
    let mut order: Vec<(i32, i16)> = fds.iter().copied().filter(|(fd, _)| *fd == ksock).collect();
    order.extend(fds.iter().copied().filter(|(fd, _)| Some(*fd) == pipe));
    order.extend(fds.iter().copied().filter(|(fd, _)| *fd != ksock && Some(*fd) != pipe));
    let mut p: Vec<libc::pollfd> = order.iter().map(|&(fd, ev)| libc::pollfd { fd, events: ev, revents: 0 }).collect();
    // SAFETY: a valid pollfd array
    let n = unsafe { libc::poll(p.as_mut_ptr(), p.len() as libc::nfds_t, 0) };
    if n <= 0 {
        return Vec::new();
    }
    p.iter().filter(|x| x.revents != 0).map(|x| (x.fd, x.revents)).collect()
}

/// ScriptedReactor's clock: monotonic and _sys_pause
struct Clock;

impl ScriptClock for Clock {
    fn monotonic(&mut self) -> f64 {
        with(|s| s.now).unwrap_or(0.)
    }
    fn check_fd_activity(&mut self, _timeout: f64, _fds: &[(i32, i16)], _g: kiln_reactor::Gid) -> Vec<(i32, i16)> {
        unreachable!("live replay: the fd wait is Hooks::poll")
    }
    fn sys_pause(&mut self, waketime: f64) -> f64 {
        with(|s| {
            if waketime > s.now {
                s.now = waketime;
            }
            s.now
        })
        .unwrap_or(waketime)
    }
}

/// The reactor kiln-host's start makes in a replay (printer.rs)
pub fn script_clock() -> Option<Box<dyn ScriptClock>> {
    active().then(|| Box::new(Clock) as Box<dyn ScriptClock>)
}

fn timer_registered(seq: u64, usage: TimerUse, name: &str) {
    with(|s| {
        if hidden(name) {
            return;
        }
        if !s.loading && !s.connect_id_given && usage == TimerUse::Callback && name == "_connect" {
            s.connect_id_given = true;
            s.ids.insert(seq, 1);
            return;
        }
        // _connect's first pause is load_pauses' (the first thing it does):
        // the first resume timer while a number is reserved (its name is
        // still greenlet's switch here)
        if usage == TimerUse::Resume
            && let Some(id) = s.connect_resume_id.take()
        {
            s.ids.insert(seq, id);
            s.connect_resume_seq = Some(seq);
            return;
        }
        s.ids.insert(seq, s.next_id);
        s.next_id += 1;
    });
}

fn timer_run(seq: u64, usage: TimerUse, name: &str) {
    with(|s| {
        let Some(&id) = s.ids.get(&seq) else { return };
        let kind = match usage {
            TimerUse::Plain => "",
            TimerUse::Callback => "callback ",
            TimerUse::Resume => "resume ",
        };
        let py = match py_name(name) {
            Some(p) => p,
            None => {
                if !s.unknown.iter().any(|u| u == name) {
                    eprintln!("kiln-host --live-replay: no Python name for timer '{name}'");
                    s.unknown.push(name.to_string());
                }
                format!("?{name}")
            }
        };
        s.add(format!("timer #{id} {kind}{py}"));
        if id == 1 && usage == TimerUse::Callback {
            // the config load's lines (klippy reads the config here), up
            // to its first aio pause
            let upto = s.load_aios.first().map(|a| a.lines).unwrap_or(usize::MAX);
            s.flush_pending(upto);
        }
    });
}

/// Options of --live-replay
pub struct Args {
    pub scenario: String,
    pub out: Option<String>,
    pub dicts: String,
    /// a dictionary not in `dicts` is looked up here (the IFS board's:
    /// data/mcu-dicts/$(cat FLASHED_IFS))
    pub ifs_dicts: Option<String>,
    /// the plugins dirs, DIR[:DIR...] looked up in order (klipper/plugins,
    /// tools/edge-oracle/catalog): the scenario's plugins' extras modules
    /// load as klippy/extras ones
    pub plugins: Option<String>,
    pub streams: String,
    /// test only: the timers of this kiln-host name return their waketime
    /// one ulp later (a changed host must give a different trace)
    pub perturb: Option<String>,
}

/// kiln-host --live-replay: 0 when the trace was written
pub fn main(a: Args) -> i32 {
    let text = std::fs::read_to_string(&a.scenario).unwrap_or_else(|e| fail(&format!("{}: {e}", a.scenario)));
    let sc = Rc::new(parse_scenario(&text).unwrap_or_else(|e| fail(&e)));
    // the workdir: printer.cfg and the SD card
    let workdir = std::env::temp_dir().join(format!("kiln-live-replay-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&workdir);
    std::fs::create_dir_all(workdir.join("sd")).unwrap_or_else(|e| fail(&format!("{}: {e}", workdir.display())));
    // the files klippy writes under /tmp/ (tmp_path)
    std::fs::create_dir_all(workdir.join("tmp")).unwrap_or_else(|e| fail(&format!("{}: {e}", workdir.display())));
    let wd = workdir.to_string_lossy().into_owned();
    let sd = format!("{wd}/sd");
    for (n, t) in &sc.sd_files {
        // stage 7 P: a name with folders (a plugin's files) makes them
        let path = format!("{sd}/{n}");
        if let Some(d) = std::path::Path::new(&path).parent() {
            std::fs::create_dir_all(d).unwrap_or_else(|e| fail(&e.to_string()));
        }
        std::fs::write(&path, t.replace("${SD}", &sd)).unwrap_or_else(|e| fail(&e.to_string()));
    }
    let cfg = format!("{wd}/printer.cfg");
    std::fs::write(&cfg, sc.config.replace("${SD}", &sd).replace("${WORK}", &wd)).unwrap_or_else(|e| fail(&e.to_string()));
    // klippy's pty: a socketpair
    let mut sp = [0i32; 2];
    // SAFETY: a socketpair, both ends non-blocking
    unsafe {
        if libc::socketpair(libc::AF_UNIX, libc::SOCK_STREAM | libc::SOCK_CLOEXEC, 0, sp.as_mut_ptr()) != 0 {
            fail("socketpair");
        }
        for fd in sp {
            let fl = libc::fcntl(fd, libc::F_GETFL);
            libc::fcntl(fd, libc::F_SETFL, fl | libc::O_NONBLOCK);
        }
    }
    let (ksock, gsock) = (sp[0], sp[1]);
    ST.with(|s| {
        *s.borrow_mut() = Some(State {
            sc: sc.clone(),
            now: sc.start,
            spins: 0,
            events: BinaryHeap::new(),
            seq: 0,
            last_popped: None,
            lines: Vec::new(),
            workdir: wd.clone(),
            status_last: HashMap::new(),
            files_last: HashMap::new(),
            ids: HashMap::new(),
            next_id: 2,
            loading: true,
            pending: Vec::new(),
            pending_done: 0,
            load_aios: Vec::new(),
            in_load_pause: None,
            connect_resume_id: None,
            connect_resume_seq: None,
            mq_seq: None,
            connect_id_given: false,
            gsock,
            ksock,
            ttys: sc.ttys.iter().map(|(p, present)| (p.clone(), TtyState { present: *present, peer: None, open: false, dead: false })).collect(),
            procs: Vec::new(),
            serials: Vec::new(),
            unknown: Vec::new(),
            api: Vec::new(),
            api_uids: 0,
        })
    });
    // the plugins' modules: their extras/*.py names
    let mut mods = Vec::new();
    for p in &sc.plugins {
        let dirs = a.plugins.as_deref().unwrap_or_else(|| fail("live replay: the scenario has plugins: --plugins DIR"));
        let cands: Vec<String> = dirs.split(':').map(|d| format!("{d}/{p}/extras")).collect();
        let dir = cands.iter().find(|d| std::path::Path::new(d).is_dir()).unwrap_or(&cands[0]).clone();
        let rd = std::fs::read_dir(&dir).unwrap_or_else(|e| fail(&format!("{dir}: {e}")));
        for e in rd.flatten() {
            let n = e.file_name().to_string_lossy().into_owned();
            if let Some(m) = n.strip_suffix(".py") {
                // a native port only runs the file version it follows
                // (stage 8 tier N), as the config load checks it
                if let Err(why) = kiln_config::modules::kiln_plugins::native_check(m, &format!("{dir}/{n}")) {
                    fail(&format!("plugin {p}'s module extras/{m} ({why}) is not ported"));
                }
                mods.push(m.to_string());
            }
        }
    }
    kiln_py::sort(&mut mods);
    PLUGIN_MODS.with(|m| *m.borrow_mut() = mods);
    // stage 7: the host devices Kiln's modules open (dev::tty, dev::spawn)
    crate::dev::tty::set_opener(Some(Box::new(tty_open)));
    crate::dev::spawn::set_spawner(Some(Box::new(spawn_script)));
    klog::set_level(klog::INFO);
    klog::set_capture(Some(Box::new(on_log)));
    // the events, as Harness's _run pushes them
    with(|s| {
        for (t, text) in &sc.gcode {
            s.push(*t, EV_GCODE, Kind::Gcode(text.clone()));
        }
        for (t, path, kind, arg) in &sc.tty {
            s.push(*t, EV_TTY, Kind::Tty(path.clone(), kind.clone(), arg.clone()));
        }
        for (t, name, text) in &sc.api {
            s.push(*t, EV_API, Kind::Api(name.clone(), text.clone()));
        }
        // (the MCU index is resolved after the start)
        s.push(sc.end, EV_END, Kind::End);
    });
    let mut start_args = HashMap::new();
    start_args.insert("start_reason".to_string(), "startup".to_string());
    start_args.insert("software_version".to_string(), "live-replay".to_string());
    start_args.insert("cpu_info".to_string(), String::new());
    start_args.insert("device".to_string(), String::new());
    start_args.insert("linux_version".to_string(), String::new());
    let startc = StartConfig {
        config_file: cfg,
        start_args: kiln_serial::batch::StartArgs::default(),
        // SAFETY: our socket's fd, owned by the File from here on
        input: Some(unsafe { std::fs::File::from_raw_fd(ksock) }),
        mcu_json: None,
        klippy_args: start_args,
        trace: false,
        live: Some(printer::LiveStart { allow_device: true }),
    };
    let mut h = match Host::start(startc) {
        Ok(h) => h,
        Err((e, _)) => {
            let m = match e {
                printer::StartError::Klippy(e) => e.msg,
                printer::StartError::Host(m) => m,
            };
            fail(&format!("live replay: start: {m}"));
        }
    };
    // the boards: scripted sessions, the delivery queues delivered at once
    let dicts = a.dicts.clone();
    let streams = a.streams.clone();
    {
        let l = h.pkg_l.live.as_mut().unwrap_or_else(|| fail("live replay: no live MCUs"));
        for lm in l.mcus.iter_mut() {
            let file = sc
                .mcus
                .iter()
                .find(|(n, _)| *n == lm.name)
                .map(|(_, f)| f.clone())
                .unwrap_or_else(|| fail(&format!("live replay: no dictionary for MCU '{}'", lm.name)));
            let mut dpath = format!("{dicts}/{file}");
            if file.contains('/') {
                // stage 17: a board Kiln doesn't ship, relative to the
                // scenario's dir (tools/edge-oracle/dicts)
                let dir = std::path::Path::new(&a.scenario).parent().map(|d| d.to_string_lossy().to_string()).unwrap_or_default();
                dpath = format!("{}/{file}", if dir.is_empty() { "." } else { &dir });
            } else if !std::path::Path::new(&dpath).exists()
                && let Some(d) = &a.ifs_dicts
            {
                dpath = format!("{d}/{file}");
            }
            let dict = std::fs::read(&dpath).unwrap_or_else(|e| fail(&format!("{dpath}: {e}")));
            let path = format!("{streams}/stream-{}", lm.name);
            let stream = std::fs::File::create(&path).unwrap_or_else(|e| fail(&format!("{path}: {e}")));
            lm.mcu.serial.set_script(dict, stream, Arc::new(on_send));
            let q = DeliveryQueue::new(|| {});
            lm.mcu.serial.set_delivery_queue(Some(q.clone()));
            lm.delivery = q;
            let serial = lm.mcu.serial.clone();
            let name = lm.name.clone();
            with(|s| s.serials.push((name, serial)));
        }
    }
    with(|s| {
        for (t, mcu, name, args, sent) in &sc.board {
            let i = s.serials.iter().position(|(n, _)| n == mcu).unwrap_or_else(|| panic!("live replay: no MCU '{mcu}'"));
            s.push(*t, EV_BOARD, Kind::Board(i, name.clone(), args.clone(), *sent));
        }
    });
    // statistics.py's wall clock
    h.pkg_l.stats.sys.fixed = true;
    h.pkg_l.stats.sys.mem_file = None;
    // the reactor's observers
    let reactor = h.reactor.clone();
    h.reactor.set_hooks(Hooks {
        registered: Some(Rc::new(move |seq, usage, name: &str| {
            timer_registered(seq, usage, name);
            place_connect_resume(&reactor);
        })),
        run: Some(Rc::new(|_h: &mut Host, seq, usage, name: &str| timer_run(seq, usage, name))),
        returned: a.perturb.clone().map(|p| {
            Rc::new(move |_seq: u64, name: &str, w: f64| {
                let base = name.split_once(" [").map(|(b, _)| b).unwrap_or(name);
                if base == p && w < kiln_reactor::NEVER { w.next_up() } else { w }
            }) as Rc<dyn Fn(u64, &str, f64) -> f64>
        }),
        step: Some(Rc::new(after_step)),
        poll: Some(Rc::new(poll)),
    });
    with(|s| {
        s.loading = false;
        // the load's timers: #2 on (registered before the hook: in order)
    });
    register_load_timers(&h);
    // Printer.__init__: reactor.register_callback(self._connect)
    h.reactor.register_callback(
        "_connect",
        |h: &mut Host, _| {
            load_pauses(h);
            super::live_connect(h)
        },
        kiln_reactor::NOW,
    );
    h.run_live();
    let res = h.printer.run_result.unwrap_or("exit");
    if res == "firmware_restart"
        && let Err(e) = h.send_event("klippy:firmware_restart", &[])
    {
        klog::error(&format!("Unhandled exception during post run: {}", e.msg));
    }
    h.finish();
    with(|s| s.add(format!("exit {res}")));
    // stage 7 accelerometer: the files written in the background, then
    // the scenario's out_files
    crate::extras::adxl345::join_writers();
    with(|s| {
        for path in s.sc.out_files.clone() {
            let line = out_file_line(&path, &tmp_path_in(&s.workdir, &path));
            s.add(line);
        }
    });
    crate::dev::tty::set_opener(None);
    crate::dev::spawn::set_spawner(None);
    klog::set_capture(None);
    let (name, lines) = with(|s| (s.sc.name.clone(), std::mem::take(&mut s.lines))).unwrap();
    let mut out = format!("# live_replay {FORMAT} {name}\n");
    for l in lines {
        out.push_str(&l);
        out.push('\n');
    }
    match &a.out {
        Some(p) => std::fs::write(p, out).unwrap_or_else(|e| fail(&format!("{p}: {e}"))),
        None => print!("{out}"),
    }
    let _ = std::fs::remove_dir_all(&workdir);
    0
}

/// _connect's resume timer (load_pauses' first pause) to the list place
/// klippy's has: it registers that timer at the load's first aio wait,
/// so it comes before the load timers registered after that call
/// (statistics' among them: when klippy:ready starts it from that
/// resume, it runs in the same pass)
fn place_connect_resume(r: &kiln_reactor::Reactor<Host>) {
    let Some((seq, (rseq, mq))) = with(|s| Some((s.connect_resume_seq.take()?, s.load_aios.first().map(|a| (a.timer_seq, a.motion_queuing))?))).flatten() else {
        return;
    };
    // the index in the list without the resume timer (move_timer removes
    // it first): the same place wherever it stands now
    let ts: Vec<_> = r.timers().into_iter().filter(|t| t.seq() != seq).collect();
    let index = ts.iter().position(|t| t.seq() > rseq && !(mq && t.name() == "_flush_handler"));
    if let Some(i) = index {
        r.move_timer(seq, i);
    }
}

/// The timers the config load registered (before the hooks were set), in
/// registration order: numbered from #2
fn register_load_timers(h: &Host) {
    let mut ts = h.reactor.timers();
    // motion_queuing's flush timer where klippy registers it (stage 12)
    let mq = with(|s| s.mq_seq).flatten();
    let key = |t: &kiln_reactor::Timer<Host>| match mq {
        Some(m) if t.name() == "_flush_handler" => (m, 1),
        _ => (t.seq(), 0),
    };
    kiln_py::sort_by_key(&mut ts, key);
    if let Some(m) = mq
        && let Some(f) = ts.iter().find(|t| t.name() == "_flush_handler").map(|t| t.seq())
    {
        // the reactor's list order too (timers due together run in it)
        let rest: Vec<_> = h.reactor.timers().into_iter().filter(|t| t.seq() != f).collect();
        if let Some(i) = rest.iter().position(|t| t.seq() > m) {
            h.reactor.move_timer(f, i);
        }
    }
    with(|s| {
        // _connect's resume timer: klippy registers it at the first load
        // aio's wait, after the timers registered before that call
        let reserve = s.load_aios.first().map(|a| (a.timer_seq, a.motion_queuing));
        for t in ts {
            let name = t.name();
            if hidden(&name) {
                continue;
            }
            // (motion_queuing's flush timer counts as klippy registers it)
            if let Some((r, mq)) = reserve
                && s.connect_resume_id.is_none()
                && t.seq() > r
                && !(mq && name == "_flush_handler")
            {
                s.connect_resume_id = Some(s.next_id);
                s.next_id += 1;
            }
            s.ids.insert(t.seq(), s.next_id);
            s.next_id += 1;
        }
        if reserve.is_some() && s.connect_resume_id.is_none() {
            s.connect_resume_id = Some(s.next_id);
            s.next_id += 1;
        }
    });
}

// ---- stage 7 L: the scripted host devices (live_replay.py's Tty and
// ScriptedPopen) through dev::tty's opener and dev::spawn's spawner ----

/// /dev paths opened for real (live_replay.py DEV_PASS)
const DEV_PASS: &[&str] = &["/dev/null", "/dev/zero", "/dev/urandom", "/dev/random"];

/// live_replay.py FAKE_PID
const FAKE_PID: u32 = 1 << 30;

/// A scenario tty's state (live_replay.py Tty)
struct TtyState {
    present: bool,
    /// the device's end of the open socketpair
    peer: Option<std::os::fd::OwnedFd>,
    /// the host's end is open (one open at a time)
    open: bool,
    /// hung up: EIO
    dead: bool,
}

/// A scripted process (live_replay.py ScriptedPopen)
struct ProcState {
    end: f64,
    rc: i32,
    returncode: Option<i32>,
}

/// The termios attribute line of dev::tty's raw 8N1 open: what
/// live_replay.py's tcsetattr traces for ifs.py's and ad5x_weight.py's
/// settings (the flag names, not the libc's numbers)
fn tty_attr_line(baud: u32) -> String {
    format!("attr CS8|CREAD|CLOCAL B{baud} iflag=0 oflag=0 lflag=0")
}

fn tty_trace(path: &str, what: &str) {
    with(|s| s.add(format!("tty {path} {what}")));
}

fn eio() -> std::io::Error {
    std::io::Error::from_raw_os_error(libc::EIO)
}

/// The host's end of a scenario tty (dev::tty::TtyScript)
struct ReplayTty {
    path: String,
    fd: std::os::fd::OwnedFd,
}

fn tty_dead(path: &str) -> bool {
    with(|s| s.ttys.get(path).is_some_and(|t| t.dead)).unwrap_or(false)
}

impl crate::dev::tty::TtyScript for ReplayTty {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        use std::os::fd::AsRawFd;
        if tty_dead(&self.path) {
            return Err(eio());
        }
        // SAFETY: read(2) on our socket end into the caller's buffer
        let n = unsafe { libc::read(self.fd.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
        if n < 0 { Err(std::io::Error::last_os_error()) } else { Ok(n as usize) }
    }
    fn write(&mut self, data: &[u8]) -> std::io::Result<usize> {
        if tty_dead(&self.path) {
            return Err(eio());
        }
        tty_trace(&self.path, &format!("w {}", jstr(&latin1(data))));
        Ok(data.len())
    }
    fn flush(&mut self, queue: crate::dev::tty::Flush) {
        use std::os::fd::AsRawFd;
        let (name, input) = match queue {
            crate::dev::tty::Flush::Input => ("TCIFLUSH", true),
            crate::dev::tty::Flush::Both => ("TCIOFLUSH", true),
        };
        let mut n = 0usize;
        if input && !tty_dead(&self.path) {
            let mut buf = [0u8; 4096];
            loop {
                // SAFETY: as in read; the socket is non-blocking
                let r = unsafe { libc::read(self.fd.as_raw_fd(), buf.as_mut_ptr().cast(), buf.len()) };
                if r <= 0 {
                    break;
                }
                n += r as usize;
            }
        }
        tty_trace(&self.path, &format!("flush {name} {n}"));
    }
    fn poll_fd(&self) -> Option<std::os::fd::RawFd> {
        use std::os::fd::AsRawFd;
        Some(self.fd.as_raw_fd())
    }
}

impl Drop for ReplayTty {
    // os.close: both ends
    fn drop(&mut self) {
        let path = self.path.clone();
        tty_trace(&path, "close");
        with(|s| {
            if let Some(t) = s.ttys.get_mut(&path) {
                t.open = false;
                t.peer = None;
            }
        });
    }
}

/// bytes as a latin-1 string (live_replay.py decodes them so for JSON)
fn latin1(b: &[u8]) -> String {
    b.iter().map(|&c| c as char).collect()
}

fn enoent(path: &str, traced: bool) -> std::io::Error {
    if traced {
        tty_trace(path, &format!("open error {}", libc::ENOENT));
    }
    std::io::Error::from_raw_os_error(libc::ENOENT)
}

/// dev::tty's opener in a replay: a socketpair for a scenario tty, ENOENT
/// for an absent one and for every other /dev path (the laptop's own ttys
/// are never opened), the real open for anything else
fn tty_open(path: &str, baud: u32) -> Option<std::io::Result<Box<dyn crate::dev::tty::TtyScript>>> {
    use std::os::fd::FromRawFd;
    let known = with(|s| s.ttys.get(path).map(|t| (t.present, t.open))).flatten();
    let Some((present, open)) = known else {
        if path.starts_with("/dev/") && !DEV_PASS.contains(&path) {
            return Some(Err(enoent(path, true)));
        }
        return None;
    };
    if !present {
        return Some(Err(enoent(path, true)));
    }
    if open {
        tty_trace(path, &format!("open error {}", libc::EBUSY));
        return Some(Err(std::io::Error::from_raw_os_error(libc::EBUSY)));
    }
    let mut sp = [0i32; 2];
    // SAFETY: a socketpair, both ends non-blocking (O_NONBLOCK)
    unsafe {
        if libc::socketpair(libc::AF_UNIX, libc::SOCK_STREAM | libc::SOCK_CLOEXEC | libc::SOCK_NONBLOCK, 0, sp.as_mut_ptr()) != 0 {
            return Some(Err(std::io::Error::last_os_error()));
        }
    }
    // SAFETY: both fds are new and ours
    let (a, b) = unsafe { (std::os::fd::OwnedFd::from_raw_fd(sp[0]), std::os::fd::OwnedFd::from_raw_fd(sp[1])) };
    with(|s| {
        let t = s.ttys.get_mut(path).unwrap();
        t.open = true;
        t.dead = false;
        t.peer = Some(b);
    });
    tty_trace(path, "open");
    tty_trace(path, &tty_attr_line(baud));
    Some(Ok(Box::new(ReplayTty { path: path.to_string(), fd: a })))
}

/// Harness.deliver_tty: the device's bytes, a hang-up, present again
fn deliver_tty(path: &str, kind: &str, arg: &J) {
    match kind {
        "r" => {
            let text = arg.as_str().unwrap_or("");
            let bytes: Vec<u8> = text.chars().map(|c| c as u32 as u8).collect();
            let peer = with(|s| {
                let t = s.ttys.get(path)?;
                if !t.open || t.dead { None } else { t.peer.as_ref().map(|p| { use std::os::fd::AsRawFd; p.as_raw_fd() }) }
            })
            .flatten();
            let lost = if peer.is_none() { " lost" } else { "" };
            tty_trace(path, &format!("r {}{lost}", jstr(text)));
            if let Some(fd) = peer {
                write_all(fd, &bytes);
            }
        }
        "hup" => {
            tty_trace(path, "hup");
            with(|s| {
                let t = s.ttys.get_mut(path).unwrap_or_else(|| panic!("live replay: no tty {path}"));
                t.present = false;
                if t.open && !t.dead {
                    // the host's end reads as ready (a pty whose master closed)
                    t.dead = true;
                    t.peer = None;
                }
            });
        }
        "present" => {
            let v = arg.as_bool().unwrap_or_else(|| arg.as_i64().is_some_and(|i| i != 0));
            tty_trace(path, &format!("present {}", v as i32));
            with(|s| {
                if let Some(t) = s.ttys.get_mut(path) {
                    t.present = v;
                }
            });
        }
        k => panic!("live replay: tty event {k:?}"),
    }
}

fn signal_name(sig: i32) -> String {
    match sig {
        libc::SIGTERM => "SIGTERM".into(),
        libc::SIGKILL => "SIGKILL".into(),
        libc::SIGINT => "SIGINT".into(),
        libc::SIGHUP => "SIGHUP".into(),
        s => s.to_string(),
    }
}

/// A spawn's script (dev::spawn::ChildScript)
struct ReplayChild {
    n: u32,
    output: Vec<u8>,
}

fn proc_done(n: u32, rc: i32) -> i32 {
    with(|s| {
        let i = n as usize - 1;
        if s.procs[i].returncode.is_none() {
            s.procs[i].returncode = Some(rc);
            s.add(format!("exit #{n} {rc}"));
        }
        s.procs[i].returncode.unwrap()
    })
    .unwrap()
}

impl crate::dev::spawn::ChildScript for ReplayChild {
    fn pid(&self) -> u32 {
        FAKE_PID + self.n
    }
    fn poll(&mut self) -> Option<i32> {
        let (rc, due, code) = with(|s| {
            let p = &s.procs[self.n as usize - 1];
            (p.returncode, s.now >= p.end, p.rc)
        })
        .unwrap();
        if rc.is_none() && due {
            return Some(proc_done(self.n, code));
        }
        rc
    }
    fn signal(&mut self, sig: i32, _group: bool) {
        with(|s| s.add(format!("signal #{} {}", self.n, signal_name(sig))));
        proc_done(self.n, -sig);
    }
    fn wait(&mut self, timeout: Option<f64>) -> Option<i32> {
        let rc = self.poll();
        if rc.is_none() && timeout.is_none() {
            panic!("live replay: blocking wait for spawn #{}", self.n);
        }
        rc
    }
    fn read_output(&mut self) -> Vec<u8> {
        std::mem::take(&mut self.output)
    }
}

/// dev::spawn's spawner in a replay: every spawn is scripted (no process)
fn spawn_script(spec: &crate::dev::spawn::Spec) -> Option<std::io::Result<Box<dyn crate::dev::spawn::ChildScript>>> {
    let (n, output) = with(|s| {
        let n = s.procs.len() as u32 + 1;
        let (rc, dur, out) = s.sc.spawn.get(n as usize - 1).cloned().unwrap_or((0, 0., String::new()));
        s.procs.push(ProcState { end: s.now + dur, rc, returncode: None });
        let argv = PyVal::List(spec.argv.iter().map(|a| PyVal::str(a)).collect());
        let argv = pyval::json_dumps(&argv).unwrap_or_else(|e| e);
        s.add(format!("spawn #{n} {argv}{}", if spec.new_session { " session" } else { "" }));
        (n, if spec.stdout == crate::dev::spawn::Out::Pipe { out.into_bytes() } else { Vec::new() })
    })?;
    Some(Ok(Box::new(ReplayChild { n, output })))
}

/// The wall clock Kiln's ported modules read (time.time, strftime): fixed
/// at 0 (1970-01-01) in a replay, as live_replay.py's FixedTime
/// stage 7 accelerometer: where a file klippy writes under /tmp/ goes in
/// a replay (the run's ${WORK}/tmp/; the path itself elsewhere)
pub fn tmp_path(path: &str) -> String {
    with(|s| tmp_path_in(&s.workdir, path)).unwrap_or_else(|| path.to_string())
}

fn tmp_path_in(workdir: &str, path: &str) -> String {
    match path.strip_prefix("/tmp/") {
        Some(rest) => format!("{workdir}/tmp/{rest}"),
        None => path.to_string(),
    }
}

/// A webhooks connection's uid: in a replay 1, 2, ... (live_replay.py's
/// id()); None outside one
pub fn api_uid() -> Option<u64> {
    with(|s| {
        s.api_uids += 1;
        s.api_uids
    })
}

/// live_replay.py file_line: "outfile PATH lines=N sha256=HEX head=JSON
/// tail=JSON" or "outfile PATH missing"
fn out_file_line(path: &str, real: &str) -> String {
    let Ok(data) = std::fs::read(real) else { return format!("outfile {path} missing") };
    let text: String = data.iter().map(|&c| c as char).collect();
    let mut lines: Vec<&str> = text.split('\n').collect();
    if lines.last() == Some(&"") {
        lines.pop();
    }
    let j = |l: Option<&&str>| l.map(|l| jstr(l)).unwrap_or_else(|| "null".into());
    let sha = crate::extras::ad5x_plugins::sha256_hex(&data);
    format!("outfile {path} lines={} sha256={sha} head={} tail={}", lines.len(), j(lines.get(1)), j(lines.last()))
}

/// Harness.deliver_api: the client made at its first event (kiln-host's
/// end on the reactor as an accepted connection), its request or close
fn deliver_api(h: &mut Host, name: &str, text: Option<&str>) {
    if !with(|s| s.api.iter().any(|a| a.name == name)).unwrap() {
        let (mine, peer) = std::os::unix::net::UnixStream::pair().unwrap_or_else(|e| fail(&format!("socketpair: {e}")));
        for x in [&mine, &peer] {
            x.set_nonblocking(true).unwrap_or_else(|e| fail(&e.to_string()));
        }
        with(|s| s.api.push(ApiState { name: name.to_string(), peer: Some(peer), partial: Vec::new() }));
        crate::extras::webhooks_server::add_client(h, mine);
    }
    with(|s| {
        let k = s.api.iter().position(|a| a.name == name).unwrap();
        match text {
            Some(t) => {
                s.add(format!("api {name} in {}", jstr(t)));
                let mut b = t.as_bytes().to_vec();
                b.push(0x03);
                use std::io::Write;
                if let Some(p) = s.api[k].peer.as_mut() {
                    p.write_all(&b).unwrap_or_else(|e| fail(&format!("api {name}: {e}")));
                }
            }
            None => {
                s.add(format!("api {name} close"));
                api_drain(s, k);
                if let Some(p) = s.api[k].peer.take() {
                    let _ = p.shutdown(std::net::Shutdown::Both);
                }
            }
        }
    });
}

/// ApiClient.drain: every whole message kiln-host wrote, "api C out JSON"
fn api_drain(s: &mut State, k: usize) {
    use std::io::Read;
    let mut buf = [0u8; 65536];
    loop {
        let Some(p) = s.api[k].peer.as_mut() else { return };
        let n = match p.read(&mut buf) {
            Ok(0) | Err(_) => return,
            Ok(n) => n,
        };
        s.api[k].partial.extend_from_slice(&buf[..n]);
        while let Some(e) = s.api[k].partial.iter().position(|&b| b == 0x03) {
            let m: Vec<u8> = s.api[k].partial.drain(..=e).collect();
            let text = String::from_utf8_lossy(&m[..m.len() - 1]).into_owned();
            let name = s.api[k].name.clone();
            s.add(format!("api {name} out {}", jstr(&text)));
        }
    }
}

pub fn wall_time() -> Option<f64> {
    active().then_some(0.)
}

fn fail(msg: &str) -> ! {
    eprintln!("kiln-host: {msg}");
    std::process::exit(1);
}

#[cfg(test)]
mod tests {
    use super::*;

    /// heapq on (time, class, seq): board messages before acks before
    /// G-code at equal times, then push order
    #[test]
    fn event_order() {
        let mut h = BinaryHeap::new();
        for (t, cls, seq) in [(2., EV_GCODE, 0), (1., EV_ACK, 1), (1., EV_BOARD, 2), (1., EV_ACK, 3), (0.5, EV_END, 4), (1., EV_TTY, 5), (1., EV_GCODE, 6)] {
            h.push(Ev { t, cls, seq, kind: Kind::End });
        }
        let got: Vec<(f64, u8, u64)> = std::iter::from_fn(|| h.pop().map(|e| (e.t, e.cls, e.seq))).collect();
        assert_eq!(got, vec![(0.5, EV_END, 4), (1., EV_BOARD, 2), (1., EV_TTY, 5), (1., EV_ACK, 1), (1., EV_ACK, 3), (1., EV_GCODE, 6), (2., EV_GCODE, 0)]);
    }

    /// live_replay.py fname: module:qualname, the object in brackets
    #[test]
    fn timer_names() {
        assert_eq!(py_name("check_event [heater_bed]").as_deref(), Some("extras.verify_heater:HeaterCheck.check_event [heater_bed]"));
        assert_eq!(py_name("_connect").as_deref(), Some("klippy:Printer._connect"));
        assert_eq!(py_name("no_such"), None);
        assert!(hidden("serial_response") && !hidden("_check"));
    }

    /// A replay state for a unit test (no Host): the scenario's JSON
    fn test_state(scenario: &str) -> State {
        let sc = Rc::new(parse_scenario(scenario).unwrap());
        let mut st = State {
                sc: sc.clone(),
                now: 1000.,
                spins: 0,
                events: BinaryHeap::new(),
                seq: 0,
                last_popped: None,
                lines: Vec::new(),
                workdir: "/w".into(),
                status_last: HashMap::new(),
                files_last: HashMap::new(),
                ids: HashMap::new(),
                next_id: 2,
                loading: false,
                pending: Vec::new(),
            pending_done: 0,
            load_aios: Vec::new(),
            in_load_pause: None,
            connect_resume_id: None,
            connect_resume_seq: None,
            mq_seq: None,
                connect_id_given: false,
                gsock: -1,
                ksock: -1,
                ttys: HashMap::new(),
                procs: Vec::new(),
                serials: Vec::new(),
                unknown: Vec::new(),
                api: Vec::new(),
                api_uids: 0,
            };
        st.ttys = sc.ttys.iter().map(|(p, present)| (p.clone(), TtyState { present: *present, peer: None, open: false, dead: false })).collect();
        st
    }

    const SC_DEV: &str = r#"{"format": 1, "name": "t", "config": "", "start": 1000.0, "end": 1001.0, "rtt": 0.002, "busy_cost": 1e-05, "io_cost": 0.0002, "ttys": {"/dev/ttyS4": {"present": true}, "/dev/ttyS7": {"present": false}}, "spawn": [{"rc": 0, "duration": 1.5}, {"rc": 3, "duration": 0.5, "output": "done\n"}]}"#;

    fn take_lines() -> Vec<String> {
        with(|s| std::mem::take(&mut s.lines)).unwrap().into_iter().map(|l| l.split_once(' ').unwrap().1.to_string()).collect()
    }

    fn read_all(t: &mut crate::dev::tty::Tty) -> std::io::Result<Vec<u8>> {
        let mut buf = [0u8; 4096];
        let n = t.read(&mut buf)?;
        Ok(buf[..n].to_vec())
    }

    /// live_replay.py's Tty through dev::tty: the lines of l09/l10/l11's
    /// traces (open, attr, flush with the bytes it dropped, w, r, lost,
    /// hup: EIO, present, close), ENOENT for an absent tty and for other
    /// /dev paths
    #[test]
    fn scripted_tty() {
        use crate::dev::tty::{Flush, Tty};
        ST.with(|s| *s.borrow_mut() = Some(test_state(SC_DEV)));
        crate::dev::tty::set_opener(Some(Box::new(tty_open)));
        // absent, and a path that is no scenario tty
        let e = Tty::open("/dev/ttyS7", 9600, None).err().unwrap();
        assert_eq!(e.py_str("/dev/ttyS7"), "[Errno 2] No such file or directory: '/dev/ttyS7'");
        assert!(Tty::open("/dev/ttyUSB0", 9600, None).is_err());
        assert_eq!(take_lines(), vec!["tty /dev/ttyS7 open error 2".to_string(), "tty /dev/ttyUSB0 open error 2".to_string()]);
        let mut t = Tty::open("/dev/ttyS4", 115200, Some(Flush::Both)).unwrap();
        assert!(t.poll_fd().is_some());
        // nothing there yet
        assert_eq!(read_all(&mut t).unwrap_err().kind(), std::io::ErrorKind::WouldBlock);
        t.write(b"F13\r\n").unwrap();
        deliver_tty("/dev/ttyS4", "r", &J::from("F13 ok. FFS_state: 5 "));
        deliver_tty("/dev/ttyS4", "r", &J::from("tail\u{ff}"));
        // both pieces in one read, as os.read(fd, 4096)
        assert_eq!(read_all(&mut t).unwrap(), b"F13 ok. FFS_state: 5 tail\xff");
        // stray bytes: the flush drops them and says how many
        deliver_tty("/dev/ttyS4", "r", &J::from("command H7 ok. 8"));
        t.flush(Flush::Input);
        assert_eq!(read_all(&mut t).unwrap_err().kind(), std::io::ErrorKind::WouldBlock);
        deliver_tty("/dev/ttyS4", "hup", &J::Null);
        assert_eq!(read_all(&mut t).unwrap_err().raw_os_error(), Some(libc::EIO));
        assert_eq!(t.write(b"F19\r\n").unwrap_err().raw_os_error(), Some(libc::EIO));
        deliver_tty("/dev/ttyS4", "r", &J::from("late"));
        drop(t);
        assert!(Tty::open("/dev/ttyS4", 115200, None).is_err());
        deliver_tty("/dev/ttyS4", "present", &J::from(1));
        let t = Tty::open("/dev/ttyS4", 115200, None).unwrap();
        drop(t);
        crate::dev::tty::set_opener(None);
        let lines = take_lines();
        ST.with(|s| *s.borrow_mut() = None);
        assert_eq!(lines, vec![
            "tty /dev/ttyS4 open",
            "tty /dev/ttyS4 attr CS8|CREAD|CLOCAL B115200 iflag=0 oflag=0 lflag=0",
            "tty /dev/ttyS4 flush TCIOFLUSH 0",
            r#"tty /dev/ttyS4 w "F13\r\n""#,
            r#"tty /dev/ttyS4 r "F13 ok. FFS_state: 5 ""#,
            r#"tty /dev/ttyS4 r "tail\u00ff""#,
            r#"tty /dev/ttyS4 r "command H7 ok. 8""#,
            "tty /dev/ttyS4 flush TCIFLUSH 16",
            "tty /dev/ttyS4 hup",
            r#"tty /dev/ttyS4 r "late" lost"#,
            "tty /dev/ttyS4 close",
            "tty /dev/ttyS4 open error 2",
            "tty /dev/ttyS4 present 1",
            "tty /dev/ttyS4 open",
            "tty /dev/ttyS4 attr CS8|CREAD|CLOCAL B115200 iflag=0 oflag=0 lflag=0",
            "tty /dev/ttyS4 close",
        ]);
    }

    /// ScriptedPopen through dev::spawn: the Nth spawn takes the Nth
    /// script, exit when a poll first sees it ended, terminate ends it at
    /// once (l13's lines), stdout only with PIPE
    #[test]
    fn scripted_spawn() {
        use crate::dev::spawn::{Out, Spec};
        ST.with(|s| *s.borrow_mut() = Some(test_state(SC_DEV)));
        crate::dev::spawn::set_spawner(Some(Box::new(spawn_script)));
        let mut a = crate::dev::spawn::spawn(&Spec::quiet(vec!["/usr/bin/ad5x-sound".into(), "play".into(), "x.mid".into()])).unwrap();
        let spec = Spec { argv: vec!["git".into(), "pull".into()], env: None, stdout: Out::Pipe, stderr: Out::Stdout, new_session: true };
        let mut b = crate::dev::spawn::spawn(&spec).unwrap();
        let mut c = crate::dev::spawn::spawn(&Spec::quiet(vec!["/usr/bin/ad5x-sound".into()])).unwrap();
        assert_eq!(a.pid(), FAKE_PID + 1);
        assert_eq!(a.poll(), None);
        with(|s| s.now = 1000.5);
        assert_eq!(b.poll(), Some(3));
        assert_eq!(b.poll(), Some(3));
        assert_eq!(b.read_output(), b"done\n");
        assert_eq!(a.poll(), None);
        a.terminate().unwrap();
        assert_eq!(a.poll(), Some(-15));
        // no script: rc 0 at once
        assert_eq!(c.poll(), Some(0));
        crate::dev::spawn::set_spawner(None);
        let lines = take_lines();
        ST.with(|s| *s.borrow_mut() = None);
        assert_eq!(lines, vec![
            r#"spawn #1 ["/usr/bin/ad5x-sound", "play", "x.mid"]"#,
            r#"spawn #2 ["git", "pull"] session"#,
            r#"spawn #3 ["/usr/bin/ad5x-sound"]"#,
            "exit #2 3",
            "signal #1 SIGTERM",
            "exit #1 -15",
            "exit #3 0",
        ]);
    }

    /// the new keys: ttys, tty events, spawns, plugins
    #[test]
    fn scenario_keys() {
        let sc = parse_scenario(r#"{"format": 1, "name": "t", "config": "", "start": 1000.0, "end": 1001.0, "rtt": 0.002, "busy_cost": 1e-05, "io_cost": 0.0002, "ttys": {"/dev/ttyS7": {"present": true}, "/dev/ttyS4": {"present": false}}, "tty": [[1000.5, "/dev/ttyS4", "present", 1], [1000.6, "/dev/ttyS4", "r", "F19 ok."]], "spawn": [{"rc": 1, "duration": 2.0, "output": "x"}], "plugins": ["nozzle-guard"]}"#).unwrap();
        assert_eq!(sc.ttys, vec![("/dev/ttyS4".to_string(), false), ("/dev/ttyS7".to_string(), true)]);
        assert_eq!(sc.tty.len(), 2);
        assert_eq!((sc.tty[1].0, sc.tty[1].2.as_str(), sc.tty[1].3.as_str()), (1000.6, "r", Some("F19 ok.")));
        assert_eq!(sc.spawn, vec![(1, 2.0, "x".to_string())]);
        assert_eq!(sc.plugins, vec!["nozzle-guard".to_string()]);
    }

    /// TraceLog: an exception's class name (not its module) and message
    #[test]
    fn exception_lines() {
        ST.with(|s| {
            *s.borrow_mut() = Some(State {
                sc: Rc::new(parse_scenario(r#"{"format": 1, "name": "t", "config": "", "start": 1000.0, "end": 1001.0, "rtt": 0.002, "busy_cost": 1e-05, "io_cost": 0.0002}"#).unwrap()),
                now: 1000.,
                spins: 0,
                events: BinaryHeap::new(),
                seq: 0,
                last_popped: None,
                lines: Vec::new(),
                workdir: "/w".into(),
                status_last: HashMap::new(),
                files_last: HashMap::new(),
                ids: HashMap::new(),
                next_id: 2,
                loading: false,
                pending: Vec::new(),
            pending_done: 0,
            load_aios: Vec::new(),
            in_load_pause: None,
            connect_resume_id: None,
            connect_resume_seq: None,
            mq_seq: None,
                connect_id_given: false,
                gsock: -1,
                ksock: -1,
                ttys: HashMap::new(),
                procs: Vec::new(),
                serials: Vec::new(),
                unknown: Vec::new(),
                api: Vec::new(),
                api_uids: 0,
            })
        });
        on_log(klog::ERROR, "MCU error during connect\nTraceback (most recent call last):\n  (kiln-host: no Python traceback)\nmcu.error: Unable to obtain 'clock' response");
        on_log(klog::INFO, "in /w/sd");
        let lines = with(|s| s.lines.clone()).unwrap();
        ST.with(|s| *s.borrow_mut() = None);
        assert_eq!(lines, vec![
            r#"408f400000000000 log ERROR "MCU error during connect | error: Unable to obtain 'clock' response""#.to_string(),
            r#"408f400000000000 log INFO "in ${WORK}/sd""#.to_string(),
        ]);
    }
}
