//! extras/statistics.py: `PrinterSysStats` (the "system_stats" object:
//! sysload, cputime, memavail) and `PrinterStats` (the Stats line once a
//! second, live mode only), with the stats callbacks of the objects that
//! have one, in printer object order: gcode_io (gcodein), webhooks (its
//! clients; package W fills `webhooks_stats`), each MCU (mcu.py
//! MCUStatsHelper.stats: the serialqueue and clocksync text, last_stats),
//! the toolhead, motion_queuing (the clock calibration of every MCU and
//! check_timeout: "Lost communication with MCU"), the heaters and
//! temperature sensors, virtual_sdcard, system_stats.

use std::io::{Read, Seek};

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};
use kiln_config::Result;
use kiln_reactor::{NEVER, NOW};
use kiln_serial::log;

use crate::load;
use crate::printer::Host;
use crate::pyval::PyVal;

/// motion_queuing MOVE_HISTORY_EXPIRE
const MOVE_HISTORY_EXPIRE: f64 = 30.;

/// statistics.py `PrinterSysStats`
#[derive(Default)]
pub struct SysStats {
    pub last_process_time: f64,
    pub total_process_time: f64,
    pub last_load_avg: f64,
    pub last_mem_avail: i64,
    pub mem_file: Option<std::fs::File>,
    /// the live replay: process time and load average 0 (no meminfo)
    pub fixed: bool,
}

impl SysStats {
    /// PrinterSysStats.__init__: /proc/meminfo kept open
    #[optimize(size)]
    pub fn new() -> SysStats {
        SysStats { mem_file: std::fs::File::open("/proc/meminfo").ok(), ..Default::default() }
    }

    /// PrinterSysStats.stats(eventtime)
    #[optimize(size)]
    pub fn stats(&mut self) -> (bool, String) {
        // Get core usage stats
        let ptime = if self.fixed { 0. } else { kiln_serial::sys::process_time() };
        let pdiff = ptime - self.last_process_time;
        self.last_process_time = ptime;
        if pdiff > 0. {
            self.total_process_time += pdiff;
        }
        self.last_load_avg = if self.fixed { 0. } else { kiln_serial::sys::loadavg() };
        let mut msg = format!("sysload={} cputime={}", kiln_py::fmt_f(self.last_load_avg, 2), kiln_py::fmt_f(self.total_process_time, 3));
        // Get available system memory
        if let Some(f) = self.mem_file.as_mut() {
            let mut data = String::new();
            if f.rewind().is_ok() && f.read_to_string(&mut data).is_ok() {
                for line in data.split('\n') {
                    if line.starts_with("MemAvailable:") {
                        if let Some(v) = line.split_whitespace().nth(1).and_then(|v| v.parse::<i64>().ok()) {
                            self.last_mem_avail = v;
                            msg = format!("{msg} memavail={v}");
                        }
                        break;
                    }
                }
            }
        }
        (false, msg)
    }

    /// PrinterSysStats.get_status
    #[optimize(size)]
    pub fn get_status(&self) -> PyVal {
        PyVal::dict(vec![
            ("sysload", PyVal::Float(self.last_load_avg)),
            ("cputime", PyVal::Float(self.total_process_time)),
            ("memavail", PyVal::Int(self.last_mem_avail as i128)),
        ])
    }
}

/// One object's `stats` (PrinterStats.handle_ready's list)
#[derive(Clone, Debug, PartialEq)]
pub enum Src {
    GcodeIo,
    Webhooks,
    Mcu(usize),
    Toolhead,
    MotionQueuing,
    /// heater_bed / extruder: their heater (pkg_h index)
    Heater(usize),
    /// temperature_sensor NAME (pkg_h index)
    Sensor(usize),
    VirtualSd,
    SysStats,
}

/// statistics.py `PrinterStats` state (Host.pkg_l.stats)
#[derive(Default)]
pub struct Stats {
    pub sys: SysStats,
    pub timer: Option<kiln_reactor::Timer<Host>>,
    pub cbs: Vec<Src>,
    /// --stats: Stats lines logged
    pub lines: u64,
}

// statistics.load_config: PrinterSysStats and PrinterStats
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = (p.registry.shape("statistics").load_config.unwrap())(p, config)?;
    let b = load::build(p);
    let mut b = b.borrow_mut();
    b.x.pkg_l.stats.sys = SysStats::new();
    // PrinterStats.__init__: register_timer(generate_stats) (NEVER)
    let t = b.reactor.register_timer("generate_stats", std::rc::Rc::new(generate_stats), NEVER);
    b.x.pkg_l.stats.timer = Some(t);
    drop(b);
    // PrinterSysStats: klippy:disconnect closes /proc/meminfo
    load::on(p, "klippy:disconnect", |h, _| {
        h.pkg_l.stats.sys.mem_file = None;
        Ok(())
    });
    load::on(p, "klippy:ready", |h, _| {
        handle_ready(h);
        Ok(())
    });
    Ok(o)
}

/// PrinterStats.handle_ready: the stats callbacks of the printer's objects
/// (in object order); the timer at NOW unless batch mode
#[optimize(size)]
fn handle_ready(h: &mut Host) {
    let mut cbs = Vec::new();
    for name in h.printer.object_names() {
        let src = match name.as_str() {
            "gcode_io" => Some(Src::GcodeIo),
            "webhooks" => Some(Src::Webhooks),
            "toolhead" => Some(Src::Toolhead),
            "motion_queuing" => Some(Src::MotionQueuing),
            "virtual_sdcard" => h.vsd.as_ref().map(|_| Src::VirtualSd),
            "system_stats" => Some(Src::SysStats),
            n if n == "mcu" || n.starts_with("mcu ") => {
                let short = n.strip_prefix("mcu ").unwrap_or("mcu");
                h.pkg_l.live.as_ref().and_then(|l| l.mcus.iter().position(|m| m.name == short)).map(Src::Mcu)
            }
            "heater_bed" | "extruder" => h.pkg_h.heater_by_name(&name).map(Src::Heater),
            // stage 17: a heater_generic's Heater
            n if n.starts_with("heater_generic ") => h.pkg_h.heater_by_name(n).map(Src::Heater),
            n if n.starts_with("temperature_sensor ") => h.pkg_h.sensors.iter().position(|s| s.full_name == n).map(Src::Sensor),
            // batch hw2
            n if n == "z_thermal_adjust" || n.starts_with("temperature_probe ") => {
                h.pkg_h.sensors.iter().position(|s| s.full_name == n && s.hw2.is_some()).map(Src::Sensor)
            }
            _ => None,
        };
        if let Some(s) = src {
            cbs.push(s);
        }
    }
    h.pkg_l.stats.cbs = cbs;
    if !h.printer.get_start_args().contains_key("debugoutput")
        && let Some(t) = h.pkg_l.stats.timer.clone()
    {
        h.reactor.update_timer(&t, NOW);
    }
}

// ---- W: webhooks.stats (ServerSocket.stats: idle clients) ----
/// webhooks.py WebHooks.stats(eventtime): package W fills this in
#[optimize(size)]
fn webhooks_stats(h: &mut Host, eventtime: f64) -> (bool, String) {
    let _ = eventtime;
    // Called once per second - check for idle clients
    let blocked: Vec<crate::webhooks::ConnId> = super::pkg_w::with_api(h, |a, _| {
        let mut out = Vec::new();
        for c in a.server.clients.iter_mut() {
            if c.is_blocking {
                c.blocking_count -= 1;
                if c.blocking_count < 0 {
                    out.push(c.uid);
                }
            }
        }
        out
    });
    for uid in blocked {
        log::info(&format!("Closing unresponsive client {uid}"));
        super::pkg_w::with_api(h, |a, h| a.server.close(h, uid));
    }
    (false, String::new())
}
// ---- W end ----

/// motion_queuing.stats(eventtime): calibrate every MCU's clock (and its
/// steppersync), check the timeouts, the history expiry
#[optimize(size)]
fn motion_queuing_stats(h: &mut Host, eventtime: f64) -> (bool, String) {
    let sync_time = h.mh.th.mq.last_step_gen_time;
    let n = h.w.borrow().mcus.len();
    for i in 0..n {
        let ss = h.w.borrow().mcus[i].ss;
        let Some(ss) = ss else { continue };
        let (offset, freq) = crate::live::mcu::calibrate_clock(h, i, sync_time, eventtime);
        ss.set_time(offset, freq);
    }
    // Calculate history expiration
    let est_print_time = primary_print_time(h, eventtime);
    let _ = MOVE_HISTORY_EXPIRE;
    h.mh.th.mq.stats(est_print_time);
    (false, String::new())
}

#[optimize(size)]
fn primary_print_time(h: &Host, eventtime: f64) -> f64 {
    match h.pkg_l.live.as_ref() {
        Some(l) => l.mcus[0].mcu.estimated_print_time(eventtime),
        None => 0.,
    }
}

#[optimize(size)]
fn mcu_print_time(h: &Host, mcu: usize, eventtime: f64) -> f64 {
    match h.pkg_l.live.as_ref() {
        Some(l) => l.mcus[mcu].mcu.estimated_print_time(eventtime),
        None => 0.,
    }
}

#[optimize(size)]
fn one(h: &mut Host, src: &Src, eventtime: f64) -> (bool, String) {
    match src {
        Src::GcodeIo => (false, format!("gcodein={}", h.gcode_io.bytes_read)),
        Src::Webhooks => webhooks_stats(h, eventtime),
        Src::Mcu(i) => {
            let m = h.pkg_l.live.as_ref().unwrap().mcus[*i].mcu.clone();
            (false, m.stats())
        }
        Src::Toolhead => h.mh.th.stats(eventtime),
        Src::MotionQueuing => motion_queuing_stats(h, eventtime),
        Src::Heater(i) => {
            let mcu = h.pkg_h.heaters[*i].out.mcu_pwm.mcu;
            let est = mcu_print_time(h, mcu, eventtime);
            let shut = h.printer.in_shutdown_state;
            h.pkg_h.heaters[*i].stats(est, shut)
        }
        Src::Sensor(i) => h.pkg_h.sensors[*i].stats(),
        Src::VirtualSd => match h.vsd.as_ref() {
            Some(v) if v.work_timer.is_some() => (true, format!("sd_pos={}", v.file_position)),
            _ => (false, String::new()),
        },
        Src::SysStats => h.pkg_l.stats.sys.stats(),
    }
}

/// `[cb(eventtime) for cb in stats_cb]` under assert_no_pause:
/// generate_stats' collection, also for a module that took the timer over
#[optimize(size)]
pub fn collect(h: &mut Host, eventtime: f64) -> Vec<(bool, String)> {
    let cbs = h.pkg_l.stats.cbs.clone();
    let _np = kiln_reactor::assert_no_pause(h);
    cbs.iter().map(|s| one(h, s, eventtime)).collect()
}

/// PrinterStats.generate_stats(eventtime)
#[optimize(size)]
fn generate_stats(h: &mut Host, eventtime: f64) -> f64 {
    let stats = collect(h, eventtime);
    if stats.iter().any(|s| s.0) {
        let parts: Vec<&str> = stats.iter().filter(|s| !s.1.is_empty()).map(|s| s.1.as_str()).collect();
        log::info(&format!("Stats {}: {}", kiln_py::fmt_f(eventtime, 1), parts.join(" ")));
        h.pkg_l.stats.lines += 1;
    }
    eventtime + 1.
}

// ---- the Stats timer takeover (stage 7: ad5x_log) ----

/// `timer = reactor.register_timer(cb, old.waketime)`, then
/// `reactor.unregister_timer(old)`: the new timer first, so the stats
/// never go without one
#[optimize(size)]
pub fn replace_timer<C: kiln_reactor::Root>(r: &kiln_reactor::Reactor<C>, old: &kiln_reactor::Timer<C>, name: &str, cb: kiln_reactor::TimerFn<C>) -> kiln_reactor::Timer<C> {
    let t = r.register_timer(name, cb, old.waketime());
    r.unregister_timer(old);
    t
}

/// ad5x_log.LogMode._handle_connect's takeover (klippy:connect, before
/// statistics' klippy:ready starts the timer): `stats.stats_timer` becomes
/// a timer running `cb` at the old one's waketime; the old one is
/// unregistered. None without the statistics module (Python: the
/// "statistics module changed" warning is the caller's).
#[optimize(size)]
pub fn take_over_timer(h: &mut Host, name: &str, cb: kiln_reactor::TimerFn<Host>) -> Option<kiln_reactor::Timer<Host>> {
    let old = h.pkg_l.stats.timer.clone()?;
    let t = replace_timer(&h.reactor.clone(), &old, name, cb);
    h.pkg_l.stats.timer = Some(t.clone());
    Some(t)
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;

    use kiln_reactor::{Reactor, Root, NEVER};

    struct T {
        reactor: Reactor<T>,
        log: Rc<RefCell<Vec<(String, f64)>>>,
    }

    impl Root for T {
        #[optimize(size)]
        fn reactor(&self) -> &Reactor<T> {
            &self.reactor
        }
    }

    // the takeover: only the new callback runs, at the old waketime
    #[test]
    #[optimize(size)]
    fn stats_timer_takeover() {
        let mut t = T { reactor: Reactor::batch(), log: Rc::new(RefCell::new(Vec::new())) };
        let now = t.reactor.monotonic();
        let old = t.reactor.register_timer(
            "generate_stats",
            Rc::new(|c: &mut T, et| {
                c.log.borrow_mut().push(("old".into(), et));
                et + 1.
            }),
            now + 0.25,
        );
        let new = super::replace_timer(
            &t.reactor,
            &old,
            "_generate_stats",
            Rc::new(|c: &mut T, et| {
                c.log.borrow_mut().push(("new".into(), et));
                if c.log.borrow().len() == 2 {
                    c.reactor.end();
                    return NEVER;
                }
                et + 1.
            }),
        );
        assert_eq!(new.waketime(), now + 0.25);
        assert!(!t.reactor.timers().iter().any(|x| x.name() == "generate_stats"));
        Reactor::run(&mut t);
        let log = t.log.borrow();
        assert_eq!(log.iter().map(|(n, _)| n.as_str()).collect::<Vec<_>>(), vec!["new", "new"]);
        assert!(log[0].1 >= now + 0.25);
    }
}
