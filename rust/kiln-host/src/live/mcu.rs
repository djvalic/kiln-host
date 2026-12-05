//! mcu.py in live mode (the boards on their serial ports): the parts of
//! `MCUConnectHelper`, `MCURestartHelper`, `MCUConfigHelper` and
//! `MCUStatsHelper` that batch mode does not run, over kiln-serial's link
//! (`kiln_serial::mcu::Mcu`: the SerialReader, ClockSync and the shutdown
//! tracking), with kiln-host's reactor for every wait (`impl Wait for
//! Host`).
//!
//! - klippy:mcu_identify: `_attach` (connect_uart / connect_pipe, the
//!   identify, clocksync.connect; the get_clock timer to NOW), log_info,
//!   the shutdown responses, the restart helper's command lookups, the
//!   reserved pins, the stats helper's status info.
//! - klippy:connect: `MCUConfigHelper._connect` with Kiln patch 0008
//!   (`check_restart_on_shutdown`): get_config, the config (generated from
//!   the ported objects, as batch mode's mcu.rs) or the restart and init
//!   commands, CRC "does not match", the post_init registrations (the
//!   objects' responses), setup_mcu_movequeue, "Configured MCU".
//! - klippy:shutdown (emergency_stop), klippy:analyze_shutdown (the
//!   clocksync and serial dumps), klippy:firmware_restart
//!   (`_restart_via_command`: reset or config_reset), klippy:disconnect.
//! - `check_timeout` ("Timeout with MCU", "Lost communication with MCU")
//!   from motion_queuing's stats (extras/statistics.rs).
//!
//! Responses: a module's handler runs on the reactor: its message goes,
//! in order, through the reader's DeliveryQueue (kiln-serial) and one
//! async callback per batch (`deliver`). The MCU's own responses (clock,
//! stats, shutdown, starting, the query answers) and trsync stay on the
//! serial thread, as in klippy.

use std::collections::HashMap;
use std::rc::Rc;
use std::sync::Arc;

use kiln_config::printer::EventArg;
use kiln_config::{Error, ErrorKind};
use kiln_reactor::{NEVER, NOW, Timer};
use kiln_serial::clocksync::ClockSync;
use kiln_serial::mcu::{BoardConfig, Mcu, Printer as LinkPrinter, ShutdownDetails, crc32};
use kiln_serial::serialhdl::{DeliveryQueue, Params, PreHook};
use kiln_serial::wait::{Signal, Wait};
use kiln_serial::log;

use crate::mcu::{BuildCtx, GenCmd};
use crate::printer::{Gen, Host};
use crate::pyval::PyVal;
use crate::world::{HostReactor, movequeue_sink};

/// mcu.py MAX_NOMINAL_DURATION, MAX_SCHEDULE_TICKS
const MAX_NOMINAL_DURATION: f64 = 3.0;
const MAX_SCHEDULE_TICKS: i64 = (1 << 31) - 1;

/// A module's response handler on the reactor (mcu.register_serial_response)
pub type RespFn = Rc<dyn Fn(&mut Host, &Params)>;

/// A response a ported MCU object registers at post_init (its
/// AsyncResponseWrapper): (name, oid), the dispatch thread's hook, the
/// reactor's handler
pub struct LiveResponse {
    pub name: String,
    pub oid: Option<i64>,
    pub pre: Option<PreHook>,
    pub handler: RespFn,
}

/// One MCU in live mode
pub struct LiveMcu {
    pub name: String,
    pub mcu: Arc<Mcu>,
    /// MCURestartHelper: restart method and the reset commands
    pub restart_method: Option<String>,
    pub reset_cmd: Option<Vec<u8>>,
    pub config_reset_cmd: Option<Vec<u8>>,
    pub is_mcu_bridge: bool,
    /// clocksync's get_clock timer (registered at load, as ClockSync's)
    pub get_clock_timer: Option<Timer<Host>>,
    /// Kiln patch 0001's poll timer (SERIAL_RS485_TDD boards)
    pub tdd_timer: Option<Timer<Host>>,
    pub delivery: Arc<DeliveryQueue>,
    pub handlers: HashMap<(String, Option<i64>), RespFn>,
    /// MCUStatsHelper._get_status_info (mcu_version, mcu_build_versions,
    /// mcu_constants, mcu_kconfig, then last_stats)
    pub status_info: Vec<(String, PyVal)>,
    /// MCUConfigHelper._reserved_move_slots, config CRC, move count
    pub reserved_move_slots: usize,
    pub config_crc: u32,
    pub move_count: i64,
}

/// The MCUs of a live printer (Host.pkg_l.live)
pub struct Live {
    pub link: Arc<LinkPrinter>,
    pub mcus: Vec<LiveMcu>,
    /// --allow-device
    pub allow_device: bool,
}

/// What a live connect error is in klippy's `_connect`
fn mcu_error(msg: impl Into<String>) -> Error {
    Error::internal("mcu.error", msg.into())
}

/// A kiln-serial (serialhdl.error) error raised through
/// CommandQueryWrapper (printer.command_error)
fn query_error(e: kiln_serial::serialhdl::Error) -> Error {
    Error::internal("gcode.CommandError", e.0)
}

/// completion.wait(waketime) on a Signal the dispatch thread completes:
/// a reactor completion that the signal's hook completes through the
/// async queue (as klippy's `_bg_thread` calls `reactor.async_complete`)
pub fn reactor_wait<C: kiln_reactor::Root, T: Clone + Send + 'static>(
    c: &mut C,
    sig: &Arc<Signal<T>>,
    waketime: f64,
) -> Result<Option<T>, kiln_reactor::ReactorError> {
    if let Some(v) = sig.result() {
        return Ok(Some(v));
    }
    let r = c.reactor().clone();
    let comp = r.completion::<()>();
    let tok = r.async_token(&comp);
    let ah = r.async_handle();
    if !sig.set_hook(move || ah.async_complete(&tok, ())) {
        return Ok(sig.result());
    }
    let w = comp.wait(c, waketime);
    let v = sig.result();
    if v.is_none() {
        sig.clear_hook();
    }
    w.map(|_| v)
}

/// kiln-host's reactor waits for the link: pause, completion.wait on a
/// signal the dispatch thread completes
impl Wait for Host {
    fn monotonic(&mut self) -> f64 {
        self.reactor.monotonic()
    }
    fn pause(&mut self, waketime: f64) -> f64 {
        Host::pause(self, waketime)
    }
    fn wait<T: Clone + Send + 'static>(&mut self, sig: &Arc<Signal<T>>, waketime: f64) -> Option<T> {
        match reactor_wait(self, sig, waketime) {
            Ok(v) => v,
            Err(e) => crate::printer::not_ported_pause_pub(&e),
        }
    }
}

/// The delivery queue's async callback: every queued response of MCU `i`
/// to its handler, in order (a handler unregistered meanwhile: dropped)
pub(super) fn deliver(h: &mut Host, i: usize) {
    let Some(q) = h.pkg_l.live.as_ref().and_then(|l| l.mcus.get(i)).map(|m| m.delivery.clone()) else { return };
    let msgs = q.take();
    let _np = kiln_reactor::assert_no_pause(h);
    for p in msgs {
        let key = (p.msg.name.clone(), p.int("oid"));
        let f = h.pkg_l.live.as_ref().and_then(|l| l.mcus[i].handlers.get(&key).cloned());
        if let Some(f) = f {
            f(h, &p);
        }
    }
}

/// mcu.add_printer_objects in live mode: per MCU (config order, "mcu"
/// first) the link objects (SerialReader, ClockSync/SecondarySync), the
/// get_clock timer, the delivery queue, the async shutdown into the
/// reactor
pub fn add_mcus(reactor: &HostReactor, names: &[(String, String, i64, Option<String>)], allow_device: bool) -> Live {
    let link = LinkPrinter::new(kiln_serial::reactor::Reactor::new());
    {
        let ah = reactor.async_handle();
        *link.async_shutdown.lock().unwrap() = Some(Arc::new(move |msg: String, details: Option<ShutdownDetails>| {
            ah.register_async_callback("invoke_shutdown", move |h: &mut Host, _| h.invoke_shutdown_details(&msg, details), NOW);
        }));
    }
    let main_sync = ClockSync::new();
    let mut mcus = Vec::new();
    for (i, (name, serial, baud, restart_method)) in names.iter().enumerate() {
        let cs = if i == 0 { main_sync.clone() } else { ClockSync::new_secondary(main_sync.clone()) };
        let cfg = BoardConfig {
            name: name.clone(),
            serial: serial.clone(),
            baud: *baud as u32,
            oid_count: 0,
            config_cmds: Vec::new(),
            restart_cmds: Vec::new(),
            init_cmds: Vec::new(),
            expect_crc: None,
            responses: Vec::new(),
        };
        let mcu = Mcu::new(&link, cfg, cs);
        // ClockSync.__init__: register_timer(_get_clock_event) (NEVER)
        let t = reactor.register_timer(
            &format!("_get_clock_event [{name}]"),
            Rc::new(move |h: &mut Host, eventtime| match h.pkg_l.live.as_ref() {
                Some(l) => l.mcus[i].mcu.clocksync.get_clock_event(eventtime),
                None => NEVER,
            }),
            NEVER,
        );
        let ah = reactor.async_handle();
        let delivery = DeliveryQueue::new(move || {
            ah.register_async_callback("serial_response", move |h: &mut Host, _| deliver(h, i), NOW);
        });
        mcu.serial.set_delivery_queue(Some(delivery.clone()));
        mcus.push(LiveMcu {
            name: name.clone(),
            mcu,
            restart_method: restart_method.clone(),
            reset_cmd: None,
            config_reset_cmd: None,
            is_mcu_bridge: false,
            get_clock_timer: Some(t),
            tdd_timer: None,
            delivery,
            handlers: HashMap::new(),
            status_info: Vec::new(),
            reserved_move_slots: 0,
            config_crc: 0,
            move_count: 0,
        });
    }
    Live { link, mcus, allow_device }
}

/// The MCU's link (kiln-serial) of MCU `i`
fn link(h: &Host, i: usize) -> Arc<Mcu> {
    h.pkg_l.live.as_ref().expect("live mode").mcus[i].mcu.clone()
}

fn json_to_pyval(v: &serde_json::Value) -> PyVal {
    use serde_json::Value as J;
    match v {
        J::Null => PyVal::None,
        J::Bool(b) => PyVal::Bool(*b),
        J::Number(n) => match n.as_i64() {
            Some(i) => PyVal::Int(i as i128),
            None => PyVal::Float(n.as_f64().unwrap_or(0.)),
        },
        J::String(s) => PyVal::str(s),
        J::Array(a) => PyVal::List(a.iter().map(json_to_pyval).collect()),
        J::Object(o) => PyVal::Dict(o.iter().map(|(k, v)| (PyVal::str(k), json_to_pyval(v))).collect()),
    }
}

/// klippy:mcu_identify for MCU `i`: MCUConnectHelper, MCURestartHelper,
/// MCUConfigHelper and MCUStatsHelper's `_mcu_identify`, in that order
pub fn mcu_identify(h: &mut Host, i: usize) -> kiln_config::Result<()> {
    let m = link(h, i);
    let (allow, restart_method) = {
        let l = h.pkg_l.live.as_ref().unwrap();
        (l.allow_device, l.mcus[i].restart_method.clone())
    };
    // kiln-host: the printer's own boards are not test targets
    if let Err(e) = crate::live::pty::check_serial_device(&m.cfg.serial, allow) {
        return Err(Error { kind: ErrorKind::NotPorted, msg: e });
    }
    // _attach (check_restart_on_attach: rpi_usb only); lookup_attach_uart_rts
    let rts = restart_method.as_deref() != Some("cheetah");
    if let Err(e) = m.identify_w(h, rts) {
        // pyserial's ValueError (a custom baud rate it couldn't set) is no
        // mcu.error in klippy's _connect
        if kiln_serial::serialhdl::is_value_error(&e) {
            return Err(Error::internal("ValueError", e.0));
        }
        return Err(mcu_error(e.0));
    }
    // clocksync.connect: update_timer(get_clock_timer, NOW)
    if let Some(t) = h.pkg_l.live.as_ref().unwrap().mcus[i].get_clock_timer.clone() {
        h.reactor.update_timer(&t, NOW);
    }
    // Kiln patch 0001: the half-duplex poll timer
    if m.serial.tdd_enabled() {
        let t = h.reactor.register_timer(
            "_tdd_poll_event",
            Rc::new(move |h: &mut Host, eventtime| match h.pkg_l.live.as_ref() {
                Some(l) => l.mcus[i].mcu.serial.tdd_poll_event(eventtime),
                None => NEVER,
            }),
            NOW,
        );
        h.pkg_l.live.as_mut().unwrap().mcus[i].tdd_timer = Some(t);
    }
    let mp = m.serial.get_msgparser();
    // MCURestartHelper._mcu_identify
    {
        let lm = &mut h.pkg_l.live.as_mut().unwrap().mcus[i];
        lm.reset_cmd = mp.create_command("reset").ok().filter(|_| mp.lookup_command("reset").is_ok());
        lm.config_reset_cmd = mp.create_command("config_reset").ok().filter(|_| mp.lookup_command("config_reset").is_ok());
        let ext_only = lm.reset_cmd.is_none() && lm.config_reset_cmd.is_none();
        let mbaud = mp.get_constant("SERIAL_BAUD");
        if lm.restart_method.is_none() && mbaud.is_err() && !ext_only {
            lm.restart_method = Some("command".into());
        }
        if mp.get_constant_int("CANBUS_BRIDGE").unwrap_or(0) != 0 {
            lm.is_mcu_bridge = true;
        }
    }
    // MCUConfigHelper._mcu_identify: the reserved pins, the clock check
    let freq = mp.get_constant_float("CLOCK_FREQ").map_err(|e| mcu_error(e.0))?;
    kiln_config::connect_checks::live_identify(&mut h.printer, &m.name, &mp)?;
    if MAX_NOMINAL_DURATION * freq > MAX_SCHEDULE_TICKS as f64 {
        let max_possible = MAX_SCHEDULE_TICKS as f64 * 1. / freq;
        return Err(mcu_error(format!(
            "Too high clock speed for MCU '{}' to be able to resolve a maximum nominal duration of {}s. Max possible duration: {}s",
            m.name, MAX_NOMINAL_DURATION as i64, max_possible as i64
        )));
    }
    // MCUStatsHelper._mcu_identify (freq and sumsq base: kiln-serial's)
    {
        let (version, build_versions) = mp.get_version_info();
        let consts: Vec<(PyVal, PyVal)> =
            mp.config.iter().map(|(k, v)| (PyVal::str(k), json_to_pyval(v))).collect();
        let kconfig = mp.kconfig.as_ref().map(json_to_pyval).unwrap_or(PyVal::None);
        let lm = &mut h.pkg_l.live.as_mut().unwrap().mcus[i];
        lm.status_info = vec![
            ("mcu_version".into(), PyVal::str(&version)),
            ("mcu_build_versions".into(), PyVal::str(&build_versions)),
            ("mcu_constants".into(), PyVal::Dict(consts)),
            ("mcu_kconfig".into(), kconfig),
        ];
    }
    // the runtime's view of the board: its clock and dictionary
    {
        let mut w = h.w.borrow_mut();
        w.mcus[i].freq = freq;
        w.mcus[i].mcu = Some(m.clone());
    }
    h.live_set_parser(i, (*mp).clone());
    Ok(())
}

/// MCURestartHelper._check_restart(reason)
fn check_restart(h: &mut Host, i: usize, reason: &str) -> kiln_config::Result<()> {
    let start_reason = h.printer.get_start_args().get("start_reason").cloned();
    if start_reason.as_deref() == Some("firmware_restart") {
        return Ok(());
    }
    let name = h.pkg_l.live.as_ref().unwrap().mcus[i].name.clone();
    log::info(&format!("Attempting automated MCU '{name}' restart: {reason}"));
    h.request_exit("firmware_restart");
    let t = h.monotonic() + 2.000;
    h.pause(t);
    Err(mcu_error(format!("Attempt MCU '{name}' restart failed")))
}

/// MCUConfigHelper._send_get_config(restart_on_shutdown) with Kiln patch
/// 0008
fn send_get_config(h: &mut Host, i: usize, restart_on_shutdown: bool) -> kiln_config::Result<kiln_serial::mcu::ConfigParams> {
    let m = link(h, i);
    let p = m.query_config_w(h).map_err(query_error)?;
    if m.is_shutdown() {
        return Err(mcu_error(format!("MCU '{}' error during config: {}", m.name, m.get_shutdown_msg())));
    }
    if p.is_shutdown != 0 {
        if restart_on_shutdown {
            // MCURestartHelper.check_restart_on_shutdown (Kiln OS)
            let start_reason = h.printer.get_start_args().get("start_reason").cloned();
            let lm = &h.pkg_l.live.as_ref().unwrap().mcus[i];
            if start_reason.as_deref() == Some("startup")
                && lm.restart_method.as_deref() == Some("command")
                && lm.reset_cmd.is_some()
            {
                check_restart(h, i, "MCU still in shutdown at startup")?;
            }
        }
        return Err(mcu_error(format!("Can not update MCU '{}' config as it is shutdown", m.name)));
    }
    Ok(p)
}

/// MCUConfigHelper._finalize_config for MCU `i`: the ported objects'
/// `_build_config` (the config callbacks), the lists generated (oids as
/// create_oid counts them), allocate_oids first, the CRC, finalize_config
/// last. (config, restart, init)
fn finalize_config(h: &mut Host, i: usize) -> kiln_config::Result<(Vec<String>, Vec<String>, Vec<String>)> {
    let m = link(h, i);
    let name = h.pkg_l.live.as_ref().unwrap().mcus[i].name.clone();
    // the config checks klippy's own _finalize_config raises (pins, PWM)
    let mp = m.serial.get_msgparser();
    kiln_config::connect_checks::live_connect(&mut h.printer, &name, &mp)?;
    let freq = h.w.borrow().mcus[i].freq;
    let print_time = m.estimated_print_time(h.monotonic());
    let gens = h.live_gens(i);
    let mut cmds: Vec<GenCmd> = Vec::new();
    {
        let ctx = BuildCtx { mp: &mp, freq, print_time };
        crate::mcu::LIVE_CLOCK.with(|c| *c.borrow_mut() = Some(m.clone()));
        let r = gens.iter().try_for_each(|Gen::Obj(o)| o.gen_cmd(&ctx).map(|g| cmds.push(g)));
        crate::mcu::LIVE_CLOCK.with(|c| *c.borrow_mut() = None);
        r?;
    }
    let (config, restart, init, oid_count, oids) = crate::mcu::generate(&cmds);
    for (Gen::Obj(o), oid) in gens.iter().zip(&oids) {
        if let Some(oid) = oid {
            o.set_oid(*oid);
        }
    }
    let mut config_cmds = vec![format!("allocate_oids count={oid_count}")];
    config_cmds.extend(config);
    let mut crc = crc32(config_cmds.join("\n").as_bytes());
    // wrong on purpose (tests only): a restart that reuses the first
    // Printer's config (stale state across the restart loop)
    if std::env::var("KILN_HOST_WRONG").as_deref() == Ok("stale-restart") {
        let mut c = STALE.lock().unwrap();
        match c.iter().find(|(n, _)| *n == name) {
            Some((_, (cmds, old))) => {
                config_cmds = cmds.clone();
                crc = *old;
            }
            None => c.push((name.clone(), (config_cmds.clone(), crc))),
        }
    }
    config_cmds.push(format!("finalize_config crc={crc}"));
    let lm = &mut h.pkg_l.live.as_mut().unwrap().mcus[i];
    lm.config_crc = crc;
    lm.reserved_move_slots = cmds.iter().map(|g| g.move_slots).sum();
    Ok((config_cmds, restart, init))
}

/// KILN_HOST_WRONG=stale-restart's cache (per MCU: config, CRC)
#[allow(clippy::type_complexity)]
static STALE: std::sync::Mutex<Vec<(String, (Vec<String>, u32))>> = std::sync::Mutex::new(Vec::new());

/// MCUConfigHelper._send_cfg_init_commands (a pin enumeration error is
/// a config error)
fn send_cfg_init_commands(h: &mut Host, i: usize, cmds: &[String]) -> kiln_config::Result<()> {
    let m = link(h, i);
    for c in cmds {
        if let Err(e) = m.serial.send(c, 0, 0) {
            if let Some(v) = enum_pin_value(&e.0) {
                return Err(Error::config(format!("Pin '{v}' is not a valid pin name on mcu '{}'", m.name)));
            }
            return Err(Error::internal("msgproto.error", e.0));
        }
    }
    Ok(())
}

/// msgproto.enumeration_error's ("pin", value) from its text
fn enum_pin_value(msg: &str) -> Option<String> {
    // "Unknown value 'PZ9' in enumeration 'pin'"
    let rest = msg.strip_prefix("Unknown value '")?;
    let (v, tail) = rest.split_once('\'')?;
    (tail == " in enumeration 'pin'").then(|| v.to_string())
}

/// klippy:connect for MCU `i`: MCUConfigHelper._connect
pub fn mcu_connect(h: &mut Host, i: usize) -> kiln_config::Result<()> {
    let m = link(h, i);
    let name = m.name.clone();
    let config_params = send_get_config(h, i, true)?;
    let cfg_init_cmds = if config_params.is_config == 0 {
        // Not configured - sending full config will be required
        // (check_restart_on_send_config: rpi_usb only)
        let (config, _restart, init) = finalize_config(h, i)?;
        log::info(&format!("Sending MCU '{name}' printer configuration..."));
        [config, init].concat()
    } else {
        // Already configured - may need to only send init commands
        let start_reason = h.printer.get_start_args().get("start_reason").cloned();
        if start_reason.as_deref() == Some("firmware_restart") {
            return Err(mcu_error(format!("Failed automated reset of MCU '{name}'")));
        }
        let (_config, restart, init) = finalize_config(h, i)?;
        let crc = h.pkg_l.live.as_ref().unwrap().mcus[i].config_crc;
        if crc as i64 != config_params.crc {
            check_restart(h, i, "CRC mismatch")?;
            return Err(mcu_error(format!("MCU '{name}' CRC does not match config")));
        }
        [restart, init].concat()
    };
    // Send config and init messages
    send_cfg_init_commands(h, i, &cfg_init_cmds)?;
    let config_params = send_get_config(h, i, false)?;
    if config_params.is_config == 0 {
        return Err(mcu_error(format!("Unable to configure MCU '{name}'")));
    }
    // Run post_init callbacks: the objects' lookups and responses
    let gens = h.live_gens(i);
    for Gen::Obj(o) in &gens {
        o.connect(&m).map_err(|e| Error::internal("msgproto.error", e))?;
        for r in o.clone().live_responses(&m) {
            m.serial.register_delivery(&r.name, r.oid, r.pre.clone());
            h.pkg_l.live.as_mut().unwrap().mcus[i].handlers.insert((r.name.clone(), r.oid), r.handler.clone());
        }
    }
    // Setup steppersync with the move_count returned by get_config
    let move_count = config_params.move_count;
    let reserved = h.pkg_l.live.as_ref().unwrap().mcus[i].reserved_move_slots;
    if (move_count as usize) < reserved {
        return Err(mcu_error(format!("Too few moves available on MCU '{name}'")));
    }
    let ss_move_count = move_count as usize - reserved;
    *m.move_count.lock().unwrap() = move_count;
    h.pkg_l.live.as_mut().unwrap().mcus[i].move_count = move_count;
    {
        let mut w = h.w.borrow_mut();
        let ss = match w.mcus[i].ss {
            Some(ss) => ss,
            None => {
                let ss = w.mgr.alloc_steppersync();
                w.mcus[i].ss = Some(ss);
                ss
            }
        };
        let sq = m.serial.get_serialqueue().ok_or_else(|| mcu_error("no serialqueue"))?;
        ss.setup_movequeue(movequeue_sink(sq), ss_move_count);
        // motion_queuing.setup_mcu_movequeue: float(seconds_to_clock(1.))
        let mcu_freq = (1.0 * w.mcus[i].freq) as i64 as f64;
        ss.set_time(0., mcu_freq);
    }
    // Log config information
    let move_msg = format!("Configured MCU '{name}' ({move_count} moves)");
    log::info(&move_msg);
    let info = format!("{}\n{}", m.log_info(), move_msg);
    crate::live::set_rollover_info(&name, &info, false);
    Ok(())
}

/// The connect handler of all MCUs (klippy: one per MCU, all before the
/// modules' connect handlers), then the config callbacks are dropped
pub fn connect_all(h: &mut Host) -> kiln_config::Result<()> {
    let n = h.pkg_l.live.as_ref().map(|l| l.mcus.len()).unwrap_or(0);
    for i in 0..n {
        mcu_connect(h, i)?;
    }
    h.live_drop_gens();
    Ok(())
}

/// klippy:mcu_identify of all MCUs in order
pub fn identify_all(h: &mut Host) -> kiln_config::Result<()> {
    let n = h.pkg_l.live.as_ref().map(|l| l.mcus.len()).unwrap_or(0);
    for i in 0..n {
        mcu_identify(h, i)?;
    }
    Ok(())
}

/// klippy:shutdown: MCUConnectHelper._shutdown of each MCU (emergency_stop
/// unless already shut down)
pub fn shutdown_all(h: &mut Host) {
    if let Some(l) = h.pkg_l.live.as_ref() {
        for m in &l.mcus {
            m.mcu.shutdown(false);
        }
    }
}

/// klippy:analyze_shutdown of MCU `i`: MCUConnectHelper._analyze_shutdown
pub fn analyze_shutdown(h: &mut Host, i: usize) {
    if let Some(l) = h.pkg_l.live.as_ref()
        && let Some(m) = l.mcus.get(i)
    {
        m.mcu.analyze_shutdown();
    }
}

/// MCURestartHelper._restart_via_command (from klippy:firmware_restart,
/// after the reactor ended: its pauses sleep)
fn restart_via_command(h: &mut Host, i: usize) {
    let (m, reset, config_reset) = {
        let lm = &h.pkg_l.live.as_ref().unwrap().mcus[i];
        (lm.mcu.clone(), lm.reset_cmd.clone(), lm.config_reset_cmd.clone())
    };
    if (reset.is_none() && config_reset.is_none()) || !m.clocksync.is_active() {
        log::info(&format!("Unable to issue reset command on MCU '{}'", m.name));
        return;
    }
    let cq = m.serial.get_default_command_queue();
    match reset {
        None => {
            // Attempt reset via config_reset command
            log::info(&format!("Attempting MCU '{}' config_reset command", m.name));
            m.force_local_shutdown();
            let t = h.monotonic() + 0.015;
            h.pause(t);
            m.serial.raw_send(config_reset.as_ref().unwrap(), 0, 0, cq);
        }
        Some(cmd) => {
            // Attempt reset via reset command
            log::info(&format!("Attempting MCU '{}' reset command", m.name));
            m.serial.raw_send(&cmd, 0, 0, cq);
        }
    }
    let t = h.monotonic() + 0.015;
    h.pause(t);
    m.serial.disconnect();
}

/// klippy:firmware_restart: MCURestartHelper._firmware_restart of each MCU
/// (_firmware_restart_bridge for a CAN bridge)
pub fn firmware_restart_all(h: &mut Host) {
    let n = h.pkg_l.live.as_ref().map(|l| l.mcus.len()).unwrap_or(0);
    for i in 0..n {
        let (bridge, method) = {
            let lm = &h.pkg_l.live.as_ref().unwrap().mcus[i];
            (lm.is_mcu_bridge, lm.restart_method.clone())
        };
        if bridge {
            continue;
        }
        match method.as_deref() {
            Some("command") => restart_via_command(h, i),
            Some(other) => log::info(&format!("kiln-host: restart_method '{other}' of MCU is not ported")),
            None => log::info("kiln-host: restart_method arduino (None) is not ported"),
        }
    }
    for i in 0..n {
        let bridge = h.pkg_l.live.as_ref().unwrap().mcus[i].is_mcu_bridge;
        if bridge && h.pkg_l.live.as_ref().unwrap().mcus[i].restart_method.as_deref() == Some("command") {
            restart_via_command(h, i);
        }
    }
}

/// klippy:disconnect: MCURestartHelper._disconnect of each MCU
pub fn disconnect_all(h: &mut Host) {
    if let Some(l) = h.pkg_l.live.as_ref() {
        for m in &l.mcus {
            m.mcu.serial.set_delivery_queue(None);
            m.mcu.serial.disconnect();
        }
    }
}

/// MCU.calibrate_clock(print_time, eventtime): the clocksync's, then
/// check_timeout (a lost board shuts the printer down)
pub fn calibrate_clock(h: &mut Host, i: usize, print_time: f64, eventtime: f64) -> (f64, f64) {
    let m = link(h, i);
    let r = m.clocksync.calibrate_clock(print_time, eventtime);
    if let Some(msg) = m.check_timeout_msg(eventtime) {
        h.invoke_shutdown(&msg);
        m.serial.abort_wait_acks();
    }
    r
}

/// MCUStatsHelper._ready: warn when the MCU runs off its CLOCK_FREQ
pub fn ready_all(h: &mut Host) {
    let n = h.pkg_l.live.as_ref().map(|l| l.mcus.len()).unwrap_or(0);
    for i in 0..n {
        let m = link(h, i);
        let mcu_freq = h.w.borrow().mcus[i].freq;
        let systime = h.monotonic();
        let calc_freq = (m.clocksync.get_clock(systime + 1.) - m.clocksync.get_clock(systime)) as f64;
        let freq_diff = (mcu_freq - calc_freq).abs();
        let mcu_freq_mhz = (mcu_freq / 1000000. + 0.5) as i64;
        let calc_freq_mhz = (calc_freq / 1000000. + 0.5) as i64;
        if freq_diff > mcu_freq * 0.01 && mcu_freq_mhz != calc_freq_mhz {
            let msg = format!("MCU '{}' configured for {}Mhz but running at {}Mhz!", m.name, mcu_freq_mhz, calc_freq_mhz);
            // pconfig.runtime_warning(msg)
            h.printer_runtime_warning(&msg);
        }
    }
}

/// MCU.get_status(): dict(_get_status_info)
pub fn get_status(h: &Host, name: &str) -> Option<PyVal> {
    let l = h.pkg_l.live.as_ref()?;
    let short = if name == "mcu" { "mcu" } else { name.strip_prefix("mcu ")? };
    let lm = l.mcus.iter().find(|m| m.name == short)?;
    let mut items: Vec<(PyVal, PyVal)> = lm.status_info.iter().map(|(k, v)| (PyVal::str(k), v.clone())).collect();
    let last = lm.mcu.last_stats.lock().unwrap().clone();
    if !last.is_empty() {
        items.push((PyVal::str("last_stats"), PyVal::Dict(last.iter().map(|(k, v)| (PyVal::str(k), json_to_pyval(v))).collect())));
    }
    Some(PyVal::Dict(items))
}

/// error_mcu's details of an MCU shutdown, as the analyze handler gets them
pub fn details_arg(details: Option<ShutdownDetails>) -> EventArg {
    match details {
        Some(d) => EventArg::Obj(Rc::new(d)),
        None => EventArg::Val(kiln_config::PyVal::Repr("{}".into())),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Root {
        r: kiln_reactor::Reactor<Root>,
        log: Vec<String>,
    }
    impl kiln_reactor::Root for Root {
        fn reactor(&self) -> &kiln_reactor::Reactor<Root> {
            &self.r
        }
    }

    /// The link's wait on the live reactor: a signal another thread
    /// completes wakes the waiting greenlet through the async queue while
    /// the reactor's timers keep running; a wait whose time comes first
    /// returns None
    #[test]
    fn reactor_wait_from_another_thread() {
        let r = kiln_reactor::Reactor::<Root>::live();
        r.setup_async_callbacks();
        let mut root = Root { r: r.clone(), log: Vec::new() };
        let sig: Arc<Signal<u32>> = Signal::new();
        let s2 = sig.clone();
        let start = kiln_reactor::get_monotonic();
        // a timer ticking while the wait is paused
        let ticks = Rc::new(std::cell::Cell::new(0));
        let t2 = ticks.clone();
        r.register_timer("tick", Rc::new(move |_: &mut Root, t| {
            t2.set(t2.get() + 1);
            t + 0.010
        }), NOW);
        r.register_callback("waiter", move |c: &mut Root, _| {
            std::thread::spawn(move || {
                std::thread::sleep(std::time::Duration::from_millis(80));
                s2.complete(42);
            });
            let v = reactor_wait(c, &sig, NEVER).unwrap();
            c.log.push(format!("got {v:?}"));
            // already complete: at once
            let v = reactor_wait(c, &sig, NEVER).unwrap();
            c.log.push(format!("again {v:?}"));
            let never: Arc<Signal<u32>> = Signal::new();
            let t = c.r.monotonic();
            let v = reactor_wait(c, &never, t + 0.050).unwrap();
            c.log.push(format!("timeout {v:?}"));
            c.r.end();
        }, NOW);
        kiln_reactor::Reactor::run(&mut root);
        let el = kiln_reactor::get_monotonic() - start;
        assert_eq!(root.log, vec!["got Some(42)", "again Some(42)", "timeout None"]);
        assert!(el >= 0.125 && el < 1.0, "{el}");
        // the tick timer ran during the waits (~13 ticks in 130 ms)
        assert!(ticks.get() >= 8, "{} ticks", ticks.get());
        r.finalize();
    }

    #[test]
    fn pin_enumeration_error() {
        assert_eq!(enum_pin_value("Unknown value 'PZ9' in enumeration 'pin'").as_deref(), Some("PZ9"));
        assert_eq!(enum_pin_value("Unknown value 'x' in enumeration 'spi_bus'"), None);
    }
}
