//! `kiln-host --heater-replay SCENARIO.json`: package H's heater modules
//! (heaters, verify_heater, thermistor, adc_temperature) driven as
//! tools/edge-oracle/heater_replay.py drives klippy's, writing the same
//! trace (heater_compare.py compares them line by line).
//!
//!     kiln-host --heater-replay SCENARIO.json --config CONFIG.json
//!         -d mainboard.dict -d eboard=eboard.dict [--klippy DIR]
//!         [-o TRACE] [--perturb-kp]
//!
//! The heaters come from the same load path as kiln-host's: kiln-config's
//! Printer with kiln-host's registry, the shapes' config reads and
//! kiln-host's hooks and modules, from [verify_heater extruder],
//! [verify_heater heater_bed], [heater_bed] and [extruder] as the config
//! dump has them (the file values as raw text) plus the scenario's
//! overrides. The MCUs "mcu" and "eboard" are registered as pin chips
//! (their dictionaries for the constants); their send side is a stub that
//! traces each command (McuIo), their clock clocksync's at (0, freq) with
//! estimated_print_time = eventtime - systime_offset. The reactor is the
//! script's stub: each due timer once per pass in registration order
//! (statistics' stats timer, then verify_heater's), at its waketime or at
//! the scenario's wakes. `--klippy DIR`: klippy's dir (its
//! extras/temperature_sensors.cfg), default $KILN_KLIPPY_DIR.
//! `--perturb-kp`: test only, the extruder's Kp one ulp larger.

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::configfile::{build_fileconfig, ConfigWrapper, PrinterConfig, Tracking};
use kiln_config::modules::core::Mcu as McuChip;
use kiln_config::printer::{Level, Printer};
use kiln_proto::dict::MessageParser;
use kiln_serial::batch::StartArgs;

use crate::extras::heaters::Control;
use crate::extras::pkg_h::{self, Clock, State, Timer, NEVER};
use crate::extras::verify_heater::Check;
use crate::load::Build;
use crate::mcu::BuildCtx;
use crate::mcu_pins::{McuCommand, McuIo};
use crate::pyval::{self, PyVal};
use crate::world::HostReactor;
use crate::world::McuRt;

// json.load's values (pyval.rs, as Python reads the scenario and the
// config dump)
fn get<'a>(v: &'a PyVal, key: &str) -> Option<&'a PyVal> {
    match v {
        PyVal::Dict(d) => d.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == key)).map(|(_, v)| v),
        _ => None,
    }
}

fn as_f64(v: Option<&PyVal>) -> Option<f64> {
    match v? {
        PyVal::Float(f) => Some(*f),
        PyVal::Int(i) => Some(*i as f64),
        _ => None,
    }
}

fn as_str(v: Option<&PyVal>) -> Option<&str> {
    match v? {
        PyVal::Str(s) => Some(s),
        _ => None,
    }
}

fn as_list(v: Option<&PyVal>) -> Option<&[PyVal]> {
    match v? {
        PyVal::List(l) => Some(l),
        _ => None,
    }
}

fn items(v: Option<&PyVal>) -> &[(PyVal, PyVal)] {
    match v {
        Some(PyVal::Dict(d)) => d,
        _ => &[],
    }
}

fn key_str(k: &PyVal) -> String {
    match k {
        PyVal::Str(s) => s.clone(),
        other => pyval::repr(other),
    }
}

fn bits(x: f64) -> String {
    format!("{:016x}", x.to_bits())
}

fn jstr(s: &str) -> String {
    pyval::json_dumps(&PyVal::str(s)).unwrap()
}

/// The trace: "<eventtime bits> <what> ..." lines
#[derive(Default)]
pub struct TraceBuf {
    pub lines: RefCell<Vec<String>>,
    pub now: std::cell::Cell<f64>,
}

impl TraceBuf {
    fn add(&self, parts: &[&str]) {
        let mut l = bits(self.now.get());
        for p in parts {
            l.push(' ');
            l.push_str(p);
        }
        self.lines.borrow_mut().push(l);
    }
}

impl pkg_h::Trace for TraceBuf {
    fn log(&self, level: &str, msg: &str) {
        self.add(&["log", level, &jstr(msg)]);
    }
    fn set_pwm(&self, heater: &str, print_time: f64, value: f64) {
        self.add(&["set_pwm", heater, &bits(print_time), &bits(value)]);
    }
}

/// The script's StubMCU: clocksync at (0, freq), sends traced
struct StubIo {
    name: String,
    freq: f64,
    trace: Rc<TraceBuf>,
}

impl McuIo for StubIo {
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
        let text = cmd.text(data);
        self.trace.add(&["send", &self.name, &text, &format!("minclock={minclock}"), &format!("reqclock={reqclock}")]);
    }
}

/// The replay's runtime context (pkg_h::parts): the printer and the
/// package state, as the Host has them
pub struct Replay {
    pub printer: Printer,
    pub state: State,
    shutdown: bool,
    trace: Rc<TraceBuf>,
}

impl Replay {
    // StubPrinter.invoke_shutdown
    fn invoke_shutdown(&mut self, msg: &str) {
        if self.shutdown {
            return;
        }
        self.shutdown = true;
        self.trace.add(&["shutdown", &jstr(msg)]);
        if let Err(e) = kiln_config::printer::send_event_in(self, |r| &mut r.printer, "klippy:shutdown", &[]) {
            self.trace.add(&["log", "ERROR", &jstr(&format!("klippy:shutdown: {}", e.msg))]);
        }
    }
}

const HEATER_SECTIONS: [&str; 4] = ["verify_heater extruder", "verify_heater heater_bed", "heater_bed", "extruder"];

// heater_replay.py build_config_text: the sections' file values as raw
// text, then the scenario's overrides
fn build_config_text(dump: &PyVal, overrides: Option<&PyVal>) -> String {
    let mut out = Vec::new();
    for sec in HEATER_SECTIONS {
        let mut opts: Vec<(String, String)> = Vec::new();
        let options = get(dump, "sections").and_then(|s| get(s, sec)).and_then(|s| get(s, "options"));
        for (name, v) in items(options) {
            if as_str(get(v, "source")) == Some("file") {
                opts.push((key_str(name), as_str(get(v, "raw")).unwrap_or("").to_string()));
            }
        }
        for (name, v) in items(overrides.and_then(|o| get(o, sec))) {
            let (name, raw) = (key_str(name), as_str(Some(v)).map(str::to_string).unwrap_or_else(|| pyval::repr(v)));
            match opts.iter_mut().find(|(n, _)| *n == name) {
                Some(o) => o.1 = raw,
                None => opts.push((name, raw)),
            }
        }
        out.push(format!("[{sec}]"));
        for (name, raw) in opts {
            out.push(format!("{name}: {}", raw.replace('\n', "\n  ")));
        }
        out.push(String::new());
    }
    out.join("\n")
}

fn err(msg: impl Into<String>) -> String {
    format!("heater replay: {}", msg.into())
}

fn kerr(e: kiln_config::Error) -> String {
    err(e.msg)
}

/// The replay's arguments
pub struct Args {
    pub scenario: String,
    pub config: String,
    pub start_args: StartArgs,
    pub klippy_dir: Option<String>,
    pub out: Option<String>,
    pub perturb_kp: bool,
}

/// Run a scenario: the trace text
pub fn run(a: &Args) -> Result<String, String> {
    let read = |p: &str| -> Result<PyVal, String> {
        let t = std::fs::read_to_string(p).map_err(|e| err(format!("{p}: {e}")))?;
        pyval::json_loads(&t).map_err(|e| err(format!("{p}: {e}")))
    };
    let scenario = read(&a.scenario)?;
    let dump = read(&a.config)?;
    let num = |v: Option<&PyVal>, what: &str| as_f64(v).ok_or_else(|| err(format!("scenario: no number {what}")));
    let start = num(get(&scenario, "start"), "start")?;
    let end = num(get(&scenario, "end"), "end")?;
    let offset = num(get(&scenario, "systime_offset"), "systime_offset")?;
    let name = as_str(get(&scenario, "name")).unwrap_or("").to_string();

    let trace = Rc::new(TraceBuf::default());
    trace.now.set(start);

    // the printer: kiln-host's registry, no debugoutput (not batch mode)
    let mut args = HashMap::new();
    args.insert("config_file".to_string(), "heater_replay.cfg".to_string());
    if let Some(d) = &a.klippy_dir {
        args.insert("klippy_dir".to_string(), d.clone());
    }
    let mut printer = Printer::new(Rc::new(crate::extras::registry()), args);
    printer.shared.no_trace.set(true);
    {
        let t = trace.clone();
        printer.log = Rc::new(move |lvl, m| {
            let level = match lvl {
                Level::Info => "INFO",
                Level::Warning => "WARNING",
                Level::Error => "ERROR",
            };
            pkg_h::Trace::log(&*t, level, m);
        });
    }
    let pconfig = Rc::new(RefCell::new(PrinterConfig::new(printer.shared.clone())));
    printer.add_object("configfile", pconfig.clone()).map_err(kerr)?;
    printer.pconfig = Some(pconfig);
    let text = build_config_text(&dump, get(&scenario, "config"));
    let fc = build_fileconfig(&text, "heater_replay.cfg").map_err(kerr)?;
    let config = ConfigWrapper::new(Rc::new(fc), Rc::new(RefCell::new(Tracking::new())), printer.shared.clone(), "printer", true);
    let build = Rc::new(RefCell::new(Build::new(a.start_args.clone(), HostReactor::batch())));
    printer.host = Some(build.clone());
    // pins.add_printer_objects; the stub MCUs as pin chips
    let reg = printer.registry.clone();
    let (_, pins_add) = reg.before_sections.iter().find(|(l, _)| *l == "pins").ok_or_else(|| err("no pins step"))?;
    pins_add(&mut printer, &config).map_err(kerr)?;
    let mcu_names = ["mcu", "eboard"];
    let mut freqs = Vec::new();
    for n in mcu_names {
        let mcu_dump = get(&dump, "mcu").and_then(|m| get(m, n));
        let freq = as_f64(mcu_dump.and_then(|m| get(m, "clock_freq"))).ok_or_else(|| err(format!("config: no clock_freq of {n}")))?;
        freqs.push(freq);
        let (_, dict) = a.start_args.files(n);
        let dict = dict.ok_or_else(|| err(format!("no dictionary for MCU '{n}' (-d)")))?;
        let data = std::fs::read(&dict).map_err(|e| err(format!("{dict}: {e}")))?;
        let mp = MessageParser::from_dict(&data).map_err(|e| err(format!("{dict}: {}", e.0)))?;
        let chip = Rc::new(McuChip {
            name: n.to_string(),
            serialport: String::new(),
            baud: 0,
            restart_method: None,
            fileoutput: false,
            cfg: RefCell::new(Default::default()),
        });
        printer.pins().map_err(kerr)?.borrow_mut().register_chip(&printer.shared, n, chip.clone()).map_err(kerr)?;
        printer.add_object(if n == "mcu" { "mcu".to_string() } else { format!("mcu {n}") }.as_str(), chip.clone()).map_err(kerr)?;
        let mut b = build.borrow_mut();
        b.w.borrow_mut().mcus.push(McuRt { name: n.to_string(), freq, mcu: None, ss: None });
        b.chips.push(n.to_string());
        b.mcu_configs.push(chip);
        b.parsers.push(mp);
        b.gens.push(Vec::new());
    }
    // klippy's object order: verify_heater sections, heaters, the bed and
    // the extruder heater
    printer.load_object(&config, "verify_heater extruder").map_err(kerr)?;
    printer.load_object(&config, "verify_heater heater_bed").map_err(kerr)?;
    printer.load_object(&config, "heaters").map_err(kerr)?;
    use kiln_config::modules::heaters::setup_heater;
    setup_heater(&mut printer, &config.getsection("heater_bed"), Some("B")).map_err(kerr)?;
    setup_heater(&mut printer, &config.getsection("extruder"), Some("T0")).map_err(kerr)?;
    printer.host = None;
    let b = Rc::try_unwrap(build).map_err(|_| err("the build context is still in use"))?.into_inner();
    if !b.limits.is_empty() {
        return Err(err(b.limits.join("; ")));
    }
    let mut state = b.x.pkg_h;
    state.clock = Clock::Offset(offset);
    state.trace = Some(trace.clone() as Rc<dyn pkg_h::Trace>);
    state.ios = mcu_names
        .iter()
        .zip(&freqs)
        .map(|(n, f)| Some(Arc::new(StubIo { name: n.to_string(), freq: *f, trace: trace.clone() }) as Arc<dyn McuIo>))
        .collect();
    let bed = state.heater_by_name("heater_bed").ok_or_else(|| err("no heater_bed"))?;
    let ext = state.heater_by_name("extruder").ok_or_else(|| err("no extruder"))?;
    if a.perturb_kp
        && let Control::Pid(c) = &mut state.heaters[ext].control
    {
        c.kp = c.kp.next_up();
    }
    let order = [(bed, "heater_bed"), (ext, "extruder")];
    for &(i, n) in &order {
        let h = &state.heaters[i];
        let pwm = &h.out.mcu_pwm;
        trace.add(&[
            "config",
            n,
            &format!("cycle_time={}", bits(pwm.cycle_time.get())),
            &format!("max_duration={}", bits(pwm.max_duration.get())),
            &format!("max_power={}", bits(h.max_power)),
            &format!("smooth_time={}", bits(h.smooth_time)),
            &format!("pwm_delay={}", bits(h.out.pwm_delay)),
            &format!("min_extrude_temp={}", bits(h.min_extrude_temp)),
        ]);
        let adc = &h.sensor.adc().expect("the replay's heaters are ADC sensors").mcu_adc;
        trace.add(&[
            "config",
            n,
            &format!(
                "adc report_time={} sample_time={} sample_count={} batch_num={} minval={} maxval={} range_check_count={}",
                bits(adc.report_time.get()),
                bits(adc.sample_time.get()),
                adc.sample_count.get(),
                adc.batch_num.get(),
                bits(adc.min_sample.get()),
                bits(adc.max_sample.get()),
                adc.range_check_count.get()
            ),
        ]);
    }
    // connect: the MCUs' config (the MCU_pwm callbacks; oids as in the
    // config dump), then klippy:connect, then klippy:ready
    for (m, n) in mcu_names.iter().enumerate() {
        let ctx = BuildCtx { mp: &b.parsers[m], freq: freqs[m], print_time: start - offset };
        for crate::printer::Gen::Obj(o) in &b.gens[m] {
            let g = o.gen_cmd(&ctx).map_err(kerr)?;
            let Some(pin) = g.what.strip_prefix("pwm ") else { continue };
            let cmds = get(&dump, "mcu").and_then(|m| get(m, n)).and_then(|m| get(m, "config_cmds"));
            let oid = dump_oid(cmds, pin).ok_or_else(|| err(format!("pin {pin} not in the config dump")))?;
            o.set_oid(oid);
            for c in g.config.iter().chain(&g.restart).chain(&g.init) {
                trace.add(&["config", n, &jstr(&g.line(c, oid))]);
            }
        }
    }
    drop(b.gens);
    let mut r = Replay { printer, state, shutdown: false, trace: trace.clone() };
    kiln_config::printer::send_event_in(&mut r, |r| &mut r.printer, "klippy:connect", &[]).map_err(kerr)?;
    kiln_config::printer::send_event_in(&mut r, |r| &mut r.printer, "klippy:ready", &[]).map_err(kerr)?;
    // statistics' stats timer: registered first, NOW at ready
    let mut stats_wake = pkg_h::NOW;
    let mut now = start;

    let status = |r: &Replay, now: f64| {
        let _ = now;
        for &(i, n) in &order {
            let h = &r.state.heaters[i];
            let mut st = h.get_status();
            if n == "extruder"
                && let PyVal::Dict(d) = &mut st
            {
                d.push((PyVal::str("can_extrude"), PyVal::Bool(h.can_extrude)));
            }
            r.trace.add(&["status", n, &pyval::json_dumps_sorted(&st).unwrap()]);
        }
    };

    // the events: samples (extruder's, then heater_bed's), then commands
    enum Ev<'a> {
        Adc(usize, f64, f64),
        Cmd(&'a PyVal),
    }
    let mut events: Vec<(f64, usize, Ev)> = Vec::new();
    for (i, n) in [(ext, "extruder"), (bed, "heater_bed")] {
        if let Some(list) = as_list(get(&scenario, "samples").and_then(|s| get(s, n))) {
            for s in list {
                let f = |k: usize, what: &str| num(as_list(Some(s)).and_then(|l| l.get(k)), what);
                let (rt, v, arr) = (f(0, "read_time")?, f(1, "value")?, f(2, "arrival")?);
                let k = events.len();
                events.push((arr, k, Ev::Adc(i, rt, v)));
            }
        }
    }
    if let Some(list) = as_list(get(&scenario, "commands")) {
        for c in list {
            let k = events.len();
            events.push((num(get(c, "at"), "at")?, k, Ev::Cmd(c)));
        }
    }
    kiln_py::sort_by(&mut events, |a, b| a.0.partial_cmp(&b.0).unwrap().then(a.1.cmp(&b.1)));
    let wakes: Option<Vec<f64>> = as_list(get(&scenario, "wakes")).map(|w| w.iter().filter_map(|x| as_f64(Some(x))).collect());
    let mut wake_i = 0;
    let mut i = 0;
    loop {
        // reactor.next_waketime(): the stats timer and the package's
        let mut next = NEVER;
        for w in std::iter::once(stats_wake).chain(r.state.timers.iter().map(|t| t.1)) {
            next = kiln_motion::py::min2(next, w);
        }
        // a timer runs at its waketime or later, never before now (NOW)
        let mut tw = kiln_motion::py::max2(next, now);
        if let Some(w) = &wakes {
            while wake_i < w.len() && w[wake_i] < tw {
                wake_i += 1;
            }
            tw = if wake_i < w.len() { w[wake_i] } else { NEVER };
        }
        let te = if i < events.len() { events[i].0 } else { NEVER };
        if kiln_motion::py::min2(tw, te) > end {
            break;
        }
        if te <= tw {
            let (t, _, ev) = &events[i];
            i += 1;
            now = *t;
            trace.now.set(now);
            match ev {
                Ev::Adc(h, rt, v) => {
                    if r.shutdown {
                        continue;
                    }
                    let adc = r.state.heaters[*h].sensor.adc().expect("the replay's heaters are ADC sensors").mcu_adc.clone();
                    let _ = adc.report(&mut r, &[(*rt, *v)]);
                    let hh = &r.state.heaters[*h];
                    let n = if *h == ext { "extruder" } else { "heater_bed" };
                    let mut parts = vec![
                        "adc".to_string(),
                        n.to_string(),
                        bits(*rt),
                        bits(*v),
                        format!("temp={}", bits(hh.last_temp)),
                        format!("smoothed={}", bits(hh.smoothed_temp)),
                        format!("can_extrude={}", hh.can_extrude as i32),
                    ];
                    match &hh.control {
                        Control::Pid(c) => {
                            parts.push(format!("integ={}", bits(c.prev_temp_integ)));
                            parts.push(format!("deriv={}", bits(c.prev_temp_deriv)));
                        }
                        Control::BangBang(c) => parts.push(format!("heating={}", c.heating as i32)),
                        // PID_CALIBRATE's control: never in a heater replay
                        Control::AutoTune(_) => {}
                        // the setup wizard's HeaterOff: never in a heater replay
                        Control::Off(_) => {}
                    }
                    let p: Vec<&str> = parts.iter().map(String::as_str).collect();
                    trace.add(&p);
                }
                Ev::Cmd(c) => {
                    let cmd = as_str(get(c, "cmd")).unwrap_or("");
                    let res = match cmd {
                        "set_temperature" => {
                            let hn = as_str(get(c, "heater")).unwrap_or("");
                            let target = num(get(c, "target"), "target")?;
                            trace.add(&["cmd", "set_temperature", hn, &bits(target)]);
                            let hi = r.state.heater_by_name(hn).ok_or_else(|| err(format!("no heater {hn}")))?;
                            // PrinterHeaters.set_temperature (the stub
                            // toolhead's lookahead callback does nothing)
                            r.state.heaters[hi].set_temp(target)
                        }
                        "turn_off_all_heaters" => {
                            trace.add(&["cmd", "turn_off_all_heaters"]);
                            r.state.turn_off_all_heaters();
                            Ok(())
                        }
                        "status" => {
                            status(&r, now);
                            Ok(())
                        }
                        _ => return Err(err(format!("unknown command {cmd}"))),
                    };
                    if let Err(e) = res {
                        trace.add(&["error", &jstr(&e.0)]);
                    }
                }
            }
            continue;
        }
        now = tw;
        trace.now.set(now);
        if wakes.is_some() {
            wake_i += 1;
        }
        if run_timers(&mut r, tw, &mut stats_wake, &order, offset) {
            status(&r, now);
        }
    }
    let mut out = format!("# heater_replay 1 {name}\n");
    for l in trace.lines.borrow().iter() {
        out.push_str(l);
        out.push('\n');
    }
    Ok(out)
}

/// The oid of a pin's config_digital_out / config_pwm_out in a config
/// dump's commands (the script's StubMCU.create_oid)
fn dump_oid(cmds: Option<&PyVal>, pin: &str) -> Option<u32> {
    let want = format!("pin={pin}");
    for c in as_list(cmds)? {
        let parts: Vec<&str> = as_str(Some(c))?.split_whitespace().collect();
        if (parts[0] == "config_digital_out" || parts[0] == "config_pwm_out") && parts.contains(&want.as_str()) {
            return parts[1].split('=').nth(1)?.parse().ok();
        }
    }
    None
}

// StubReactor.run_timers (reactor.py _check_timers): each due timer once,
// in list order: the stats timer (the script's generate_stats), then the
// package's (verify_heater's check_event)
fn run_timers(r: &mut Replay, eventtime: f64, stats_wake: &mut f64, order: &[(usize, &str); 2], offset: f64) -> bool {
    let mut ran = false;
    if eventtime >= *stats_wake {
        *stats_wake = NEVER;
        // statistics.py PrinterStats.generate_stats over the heaters
        for &(i, n) in order {
            let (is_active, msg) = r.state.heaters[i].stats(eventtime - offset, r.shutdown);
            r.trace.add(&["stats", n, if is_active { "1" } else { "0" }, &jstr(&msg)]);
        }
        *stats_wake = eventtime + 1.;
        ran = true;
    }
    for k in 0..r.state.timers.len() {
        let (t, wake) = r.state.timers[k];
        if eventtime < wake {
            continue;
        }
        r.state.timers[k].1 = NEVER;
        let Timer::Check(c) = t;
        let ret = match r.state.check_event(c, eventtime) {
            Check::Next(w) => w,
            Check::Fault(msg) => {
                r.invoke_shutdown(&msg);
                NEVER
            }
        };
        let hc = &r.state.checks[c];
        let n = hc.heater_name.clone();
        r.trace.add(&[
            "check",
            &n,
            &format!("ret={}", bits(ret)),
            &format!("approaching={}", hc.approaching_target as i32),
            &format!("starting={}", hc.starting_approach as i32),
            &format!("error={}", bits(hc.error)),
            &format!("goal_temp={}", bits(hc.goal_temp)),
            &format!("goal_systime={}", bits(hc.goal_systime)),
            &format!("last_target={}", bits(hc.last_target)),
        ]);
        r.state.timers[k].1 = ret;
        ran = true;
    }
    ran
}

/// main's `--heater-replay`: exit code
pub fn main(a: Args) -> i32 {
    match run(&a) {
        Ok(text) => {
            match &a.out {
                Some(p) => {
                    if let Err(e) = std::fs::write(p, text) {
                        eprintln!("kiln-host: {p}: {e}");
                        return 1;
                    }
                }
                None => print!("{text}"),
            }
            0
        }
        Err(e) => {
            eprintln!("kiln-host: {e}");
            1
        }
    }
}
