//! mcu.py `MCUConfigHelper`'s config collection for the ported objects,
//! reconciled with klippy's own.
//!
//! klippy numbers oids with one counter per MCU, in the order every
//! module calls `create_oid()` (MCU_stepper, MCU_endstop, MCU_trsync,
//! TMC UART, SPI, ... at construction; MCU_digital_out, MCU_adc, ... at
//! `_build_config`), and its config commands come from every module's
//! config callback in registration order. A ported object supplies its
//! config, restart and init commands as templates with "{oid}" for its
//! oid (`GenCmd`, built as klippy's `_build_config` does). While a board
//! still has objects of modules not ported, its list comes from klippy's
//! config dump (`tools/edge-oracle.sh -C`, kiln-host --mcu-config): each
//! template must be in klippy's list exactly once (the oid is klippy's),
//! its restart and init commands too, and the ported objects must come in
//! klippy's list in the order of their config callbacks here. When every
//! line of a board's list is a ported object's, the list is generated
//! outright (oids counted as klippy's create_oid calls) and must equal
//! klippy's. The list then goes to finalize_config, whose CRC (kiln-serial,
//! zlib.crc32 over the text) must equal klippy's.

use std::sync::Arc;

use kiln_proto::dict::MessageParser;
use kiln_serial::mcu::{BoardConfig, Mcu};
use serde_json::Value as Json;

/// An MCU object of a ported module, as its config callback
/// (`mcu.register_config_callback(self._build_config)`): config time only.
/// The runtime keeps its own typed handle (the oid in a Cell it shares);
/// Host drops these after klippy:connect.
pub trait McuObject {
    /// `_build_config`: the commands, "{oid}" for the oid create_oid gives
    /// (and "{query_slot}" for get_query_slot(oid)); `GenCmd::none()` when
    /// the object makes no oid (MCU_adc without samples)
    fn gen_cmd(&self, mcu: &BuildCtx) -> kiln_config::Result<GenCmd>;
    /// The oid: klippy's (found in its list) or counted as create_oid
    fn set_oid(&self, oid: u32);
    /// After the board connected: the lookups `_build_config` makes
    /// (lookup_command, the response formats) and the chelper setup
    fn connect(&self, _mcu: &Arc<Mcu>) -> Result<(), String> {
        Ok(())
    }
    /// Live mode (package L): the responses the object registers at
    /// post_init (mcu.register_serial_response / AsyncResponseWrapper),
    /// delivered to the reactor
    fn live_responses(self: std::rc::Rc<Self>, _mcu: &Arc<Mcu>) -> Vec<crate::live::mcu::LiveResponse> {
        Vec::new()
    }
}

/// What `_build_config` asks its MCU (mcu.py MCU's wrappers) before the
/// board is connected: the dictionary, the clock and the print time
pub struct BuildCtx<'a> {
    pub mp: &'a MessageParser,
    /// CLOCK_FREQ (MCUConfigHelper._mcu_freq)
    pub freq: f64,
    /// `mcu.estimated_print_time(reactor.monotonic())` (batch mode: 0, as
    /// klippy's dummy_estimated_print_time)
    pub print_time: f64,
}

// ---- L ----
thread_local! {
    /// Live mode: the MCU whose objects build their config now (live/mcu.rs
    /// sets it around _build_config); its clocksync converts print times
    pub static LIVE_CLOCK: std::cell::RefCell<Option<Arc<Mcu>>> = const { std::cell::RefCell::new(None) };
}
// ---- L end ----

impl BuildCtx<'_> {
    /// `seconds_to_clock(time)`: int(time * mcu_freq)
    pub fn seconds_to_clock(&self, time: f64) -> kiln_config::Result<i64> {
        crate::mcu_pins::py_int(time * self.freq)
    }

    /// `print_time_to_clock(print_time)` at config time: clocksync's
    /// int(print_time * mcu_freq) (a secondary's clock_adj is (0, freq)
    /// until the first calibration: the same)
    pub fn print_time_to_clock(&self, print_time: f64) -> kiln_config::Result<i64> {
        // ---- L ----
        // live mode: the board's clocksync (a secondary's clock_adj is set
        // at its connect: a board started later is offset)
        if let Some(m) = LIVE_CLOCK.with(|c| c.borrow().clone()) {
            crate::mcu_pins::py_int(print_time)?;
            return Ok(m.clocksync.print_time_to_clock(print_time));
        }
        // ---- L end ----
        crate::mcu_pins::py_int(print_time * self.freq)
    }

    /// `get_constant_float(name)` (msgproto's error text)
    pub fn get_constant_float(&self, name: &str) -> kiln_config::Result<f64> {
        self.mp.get_constant_float(name).map_err(|e| kiln_config::Error::internal("error", e.0))
    }

    /// A constant as `get_constants().get(name, 0)` (stepper.py's checks)
    pub fn constant_or_0(&self, name: &str) -> i64 {
        self.mp.get_constant_int(name).unwrap_or(0)
    }

    /// `try_lookup_command(msgformat) is not None`
    pub fn has_command(&self, msgformat: &str) -> bool {
        self.mp.lookup_command(msgformat).is_ok()
    }

    /// The `get_query_slot(oid)` of this MCU (see GenCmd::query_slot)
    pub fn query_slot(&self) -> kiln_config::Result<QuerySlot> {
        // t = int(estimated_print_time(monotonic()) + 1.5)
        let t = crate::mcu_pins::py_int(self.print_time + 1.5)?;
        Ok(QuerySlot { freq: self.freq, base: self.print_time_to_clock(t as f64)? })
    }
}

/// `MCUConfigHelper.get_query_slot(oid)`: seconds_to_clock(oid * .01) +
/// print_time_to_clock(t), t taken at `_build_config`
#[derive(Clone, Copy, Debug)]
pub struct QuerySlot {
    pub freq: f64,
    pub base: i64,
}

impl QuerySlot {
    pub fn clock(&self, oid: u32) -> i64 {
        // (oid * .01) * mcu_freq: finite and far below 2**63
        (oid as f64 * 0.01 * self.freq) as i64 + self.base
    }
}

/// One ported object's `_build_config` output ("{oid}" placeholders;
/// "{prev_oid}": the oid of the object registered just before it on the
/// same MCU, lis2dw.py's `bus_oid` of the MCU_SPI it made).
#[derive(Clone)]
pub struct GenCmd {
    pub what: String,
    /// config commands (the first carries the oid)
    pub config: Vec<String>,
    /// add_config_cmd(..., on_restart=True)
    pub restart: Vec<String>,
    /// add_config_cmd(..., is_init=True)
    pub init: Vec<String>,
    /// create_oid() at `_build_config` (MCU_digital_out, MCU_pwm, ...)
    /// rather than at construction (MCU_stepper, MCU_endstop, ...)
    pub oid_at_build: bool,
    /// request_move_queue_slot() calls (MCU_digital_out, MCU_pwm: 1)
    pub move_slots: usize,
    /// "{query_slot}" in the commands: get_query_slot(oid) (MCU_adc)
    pub query_slot: Option<QuerySlot>,
    /// add_config_cmd at construction, not from a config callback
    /// (tmc_uart.py MCU_analog_mux's select pins): klippy's list has it
    /// before every callback's commands
    pub early: bool,
    /// An early object's config lines from its config callback (bus.py
    /// MCU_SPI: config_spi at construction, spi_set_*bus in build_config):
    /// in callback order with the other objects' lines. An early object's
    /// restart and init commands are construction-time too (lis2dw.py's
    /// query_lis2dw): ahead of every callback's.
    pub late: Vec<String>,
}

impl GenCmd {
    /// An object with one config and one restart command
    pub fn new(what: &str, config: String, restart: String, oid_at_build: bool, move_slots: usize) -> GenCmd {
        GenCmd {
            what: what.to_string(),
            config: vec![config],
            restart: vec![restart],
            init: Vec::new(),
            oid_at_build,
            move_slots,
            query_slot: None,
            early: false,
            late: Vec::new(),
        }
    }

    /// An object that adds no command and makes no oid
    pub fn none(what: &str) -> GenCmd {
        GenCmd {
            what: what.to_string(),
            config: Vec::new(),
            restart: Vec::new(),
            init: Vec::new(),
            oid_at_build: true,
            move_slots: 0,
            query_slot: None,
            early: false,
            late: Vec::new(),
        }
    }

    /// A construction-time config command (an oid at construction, no
    /// restart command, no slot)
    pub fn early(what: &str, config: String) -> GenCmd {
        GenCmd { early: true, oid_at_build: false, config: vec![config], ..GenCmd::none(what) }
    }

    /// A command of this object with its oid filled in
    pub fn line(&self, template: &str, oid: u32) -> String {
        let l = with_oid(template, oid);
        match self.query_slot {
            Some(q) if l.contains("{query_slot}") => l.replace("{query_slot}", &q.clock(oid).to_string()),
            _ => l,
        }
    }
}

/// The object with "{prev_oid}" filled in (None: left as it is, which
/// matches nothing)
fn resolve_prev(g: &GenCmd, prev: Option<u32>) -> GenCmd {
    let mut g = g.clone();
    if let Some(p) = prev {
        let p = p.to_string();
        for l in g.config.iter_mut().chain(g.late.iter_mut()).chain(g.restart.iter_mut()).chain(g.init.iter_mut()) {
            if l.contains("{prev_oid}") {
                *l = l.replace("{prev_oid}", &p);
            }
        }
    }
    g
}

fn match_oid(template: &str, line: &str) -> Option<u32> {
    let (pre, post) = template.split_once("{oid}")?;
    let rest = line.strip_prefix(pre)?;
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        return None;
    }
    let oid: u32 = digits.parse().ok()?;
    // the rest may name oids relative to this one ("{oid+1}")
    if with_oid(post, oid) != rest[digits.len()..] {
        return None;
    }
    Some(oid)
}

/// The template with "{oid}" and the oids relative to it ("{oid+1}",
/// "{oid-2}": objects klippy creates next to this one on the same MCU,
/// trigger_analog.py's sos filter and sensor) filled in
fn with_oid(template: &str, oid: u32) -> String {
    let mut out = template.replace("{oid}", &oid.to_string());
    while let Some(i) = out.find("{oid") {
        let Some(j) = out[i..].find('}') else { break };
        let rel: i64 = out[i + 4..i + j].parse().unwrap_or(0);
        out.replace_range(i..i + j + 1, &(oid as i64 + rel).to_string());
    }
    out
}

fn strings(m: &Json, k: &str) -> Result<Vec<String>, String> {
    m.get(k)
        .and_then(Json::as_array)
        .ok_or(format!("config dump: no {k}"))?
        .iter()
        .map(|s| s.as_str().map(str::to_string).ok_or(format!("config dump: {k}: not a string")))
        .collect()
}

/// klippy's lists for one MCU from the config dump (as
/// kiln-serial's boards_from_config_dump reads them)
fn board_from_dump(name: &str, m: &Json) -> Result<BoardConfig, String> {
    let mut config = strings(m, "config_cmds")?;
    // _finalize_config added these two; Mcu::finalize_config does again
    if !config.first().is_some_and(|c| c.starts_with("allocate_oids "))
        || !config.last().is_some_and(|c| c.starts_with("finalize_config "))
    {
        return Err(format!("config dump: MCU '{name}': config_cmds not as _finalize_config leaves them"));
    }
    config.remove(0);
    config.pop();
    Ok(BoardConfig {
        name: name.to_string(),
        serial: String::new(),
        baud: 0,
        oid_count: m.get("oid_count").and_then(Json::as_u64).unwrap_or(0) as u32,
        config_cmds: config,
        restart_cmds: strings(m, "restart_cmds")?,
        init_cmds: strings(m, "init_cmds")?,
        expect_crc: m.get("config_crc").and_then(Json::as_u64).map(|c| c as u32),
        responses: Vec::new(),
    })
}

/// Find each ported object in klippy's lists; returns the oids (None: an
/// object without commands) and the config lines claimed.
pub fn reconcile(board: &mut BoardConfig, gens: &[GenCmd]) -> Result<(Vec<Option<u32>>, usize), String> {
    let mut oids: Vec<Option<u32>> = Vec::new();
    let mut last_index: Option<usize> = None;
    // the previous early (construction-time) line: early lines keep their
    // own order, ahead of the callbacks' lines
    let mut last_early: Option<usize> = None;
    let mut claimed = 0;
    for g in gens {
        let g = &resolve_prev(g, oids.last().copied().flatten());
        let Some(first) = g.config.first() else {
            if !g.restart.is_empty() || !g.init.is_empty() {
                return Err(format!("MCU '{}': {}: restart/init commands without a config command", board.name, g.what));
            }
            oids.push(None);
            continue;
        };
        let hits: Vec<(usize, u32)> = board
            .config_cmds
            .iter()
            .enumerate()
            .filter_map(|(i, l)| match_oid(first, l).map(|o| (i, o)))
            .collect();
        let (i, oid) = match hits.as_slice() {
            [one] => *one,
            [] => {
                return Err(format!("MCU '{}': {}: klippy's config has no \"{}\"", board.name, g.what, first));
            }
            // the same text more than once (MCU_trsync's "config_trsync
            // oid=N"): the first one after the previous ported object's,
            // as the callbacks come in registration order (an early line:
            // after the previous early line)
            _ => match hits.iter().find(|(i, o)| {
                let after = if g.early { last_early } else { last_index };
                after.is_none_or(|li| *i > li) && !oids.contains(&Some(*o))
            }) {
                Some(h) => *h,
                None => {
                    return Err(format!(
                        "MCU '{}': {}: \"{}\" more than once, none after line {:?}",
                        board.name, g.what, first, last_index
                    ));
                }
            },
        };
        if oids.contains(&Some(oid)) {
            return Err(format!("MCU '{}': {}: oid {} taken twice", board.name, g.what, oid));
        }
        if !g.early
            && let Some(li) = last_index
            && i <= li
        {
            return Err(format!(
                "MCU '{}': {}: config callback order differs from klippy's (line {} after line {})",
                board.name, g.what, i, li
            ));
        }
        if g.early {
            last_early = Some(i);
        } else {
            last_index = Some(i);
        }
        for c in &g.config[1..] {
            let l = g.line(c, oid);
            if board.config_cmds.iter().filter(|x| **x == l).count() != 1 {
                return Err(format!("MCU '{}': {}: klippy's config has no \"{l}\" (once)", board.name, g.what));
            }
        }
        claimed += g.config.len();
        // an early object's callback lines: in callback order
        for c in &g.late {
            let l = g.line(c, oid);
            let at: Vec<usize> = board.config_cmds.iter().enumerate().filter(|(_, x)| **x == l).map(|(i, _)| i).collect();
            let [j] = at.as_slice() else {
                return Err(format!("MCU '{}': {}: klippy's config has no \"{l}\" (once)", board.name, g.what));
            };
            if let Some(li) = last_index
                && *j <= li
            {
                return Err(format!(
                    "MCU '{}': {}: config callback order differs from klippy's (line {} after line {})",
                    board.name, g.what, j, li
                ));
            }
            last_index = Some(*j);
            claimed += 1;
        }
        for (list, kind) in [(&g.restart, &board.restart_cmds), (&g.init, &board.init_cmds)] {
            for r in list {
                let r = g.line(r, oid);
                if !kind.contains(&r) {
                    return Err(format!("MCU '{}': {}: klippy's restart/init commands have no \"{r}\"", board.name, g.what));
                }
            }
        }
        oids.push(Some(oid));
    }
    Ok((oids, claimed))
}

/// A board's lists from the ported objects alone: oids in create_oid
/// order (construction first, then `_build_config` in callback order),
/// commands in callback order; an object without commands makes no oid.
/// (config, restart, init, oid_count, oids)
#[allow(clippy::type_complexity)]
pub fn generate(gens: &[GenCmd]) -> (Vec<String>, Vec<String>, Vec<String>, u32, Vec<Option<u32>>) {
    let mut oids = vec![None; gens.len()];
    let mut n = 0;
    for at_build in [false, true] {
        for (i, g) in gens.iter().enumerate() {
            if g.oid_at_build == at_build && !g.config.is_empty() {
                oids[i] = Some(n);
                n += 1;
            }
        }
    }
    let gens: Vec<GenCmd> = gens.iter().enumerate().map(|(i, g)| resolve_prev(g, if i > 0 { oids[i - 1] } else { None })).collect();
    let (mut config, mut restart, mut init) = (Vec::new(), Vec::new(), Vec::new());
    for (g, oid) in gens.iter().zip(&oids) {
        if let (true, Some(oid)) = (g.early, *oid) {
            config.extend(g.config.iter().map(|c| g.line(c, oid)));
        }
    }
    // construction-time restart and init commands first
    for (g, oid) in gens.iter().zip(&oids) {
        if let (true, Some(oid)) = (g.early, *oid) {
            restart.extend(g.restart.iter().map(|c| g.line(c, oid)));
            init.extend(g.init.iter().map(|c| g.line(c, oid)));
        }
    }
    for (g, oid) in gens.iter().zip(&oids) {
        let Some(oid) = *oid else { continue };
        if g.early {
            config.extend(g.late.iter().map(|c| g.line(c, oid)));
            continue;
        }
        config.extend(g.config.iter().map(|c| g.line(c, oid)));
        restart.extend(g.restart.iter().map(|c| g.line(c, oid)));
        init.extend(g.init.iter().map(|c| g.line(c, oid)));
    }
    (config, restart, init, n, oids)
}

/// One MCU's config for kiln-serial: klippy's lists with the ported
/// objects found in them, or, when they are all ported objects, the lists
/// generated outright (compared with klippy's). Returns the board, the
/// oids (None: no oid made) and MCUConfigHelper's reserved move slots.
pub fn board_config(
    name: &str,
    serial: &str,
    baud: i64,
    gens: &[GenCmd],
    dump: Option<&Json>,
) -> Result<(BoardConfig, Vec<Option<u32>>, usize), String> {
    let Some(dump) = dump else {
        return Err(format!(
            "MCU '{name}': no klippy config commands for this board (--mcu-config CONFIG.json) for the modules not ported"
        ));
    };
    let mut board = board_from_dump(name, dump)?;
    board.serial = serial.to_string();
    board.baud = baud as u32;
    let (oids, claimed) = reconcile(&mut board, gens)?;
    let ours: usize = gens.iter().map(|g| g.move_slots).sum();
    let klippys = dump.get("reserved_move_slots").and_then(Json::as_u64).map(|k| k as usize);
    if claimed < board.config_cmds.len() {
        // objects of modules not ported: the list stays klippy's (the
        // ported objects' lines in it are the same text), and so does the
        // move slot count, which takes in theirs
        let Some(k) = klippys else { return Err(format!("config dump: MCU '{name}': no reserved_move_slots")) };
        if k < ours {
            return Err(format!("MCU '{name}': {ours} move queue slots reserved by the ported objects, klippy {k} in all"));
        }
        return Ok((board, oids, k));
    }
    let (config, restart, init, oid_count, own) = generate(gens);
    let differs = |what: &str, a: &dyn std::fmt::Debug, b: &dyn std::fmt::Debug| {
        format!("MCU '{name}': generated {what} differ from klippy's: {a:?} / {b:?}")
    };
    if config != board.config_cmds {
        return Err(differs("config commands", &config, &board.config_cmds));
    }
    if restart != board.restart_cmds || init != board.init_cmds {
        return Err(differs("restart/init commands", &(&restart, &init), &(&board.restart_cmds, &board.init_cmds)));
    }
    if oid_count != board.oid_count {
        return Err(differs("oid count", &oid_count, &board.oid_count));
    }
    if klippys.is_some_and(|k| k != ours) {
        return Err(differs("reserved move slots", &ours, &klippys));
    }
    kiln_serial::log::debug(&format!("MCU '{name}': config generated from the ported objects (equal to klippy's)"));
    board.config_cmds = config;
    board.restart_cmds = restart;
    board.init_cmds = init;
    board.oid_count = oid_count;
    Ok((board, own, ours))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn mk(c: &str, r: &str, at_build: bool) -> GenCmd {
        GenCmd::new("t", c.into(), r.into(), at_build, at_build as usize)
    }

    fn dump(cmds: &[&str], restart: &[&str], oid_count: u32) -> Json {
        let mut c = vec![format!("allocate_oids count={oid_count}")];
        c.extend(cmds.iter().map(|s| s.to_string()));
        c.push("finalize_config crc=0".into());
        json!({"config_cmds": c, "restart_cmds": restart, "init_cmds": [], "oid_count": oid_count,
               "reserved_move_slots": 1})
    }

    #[test]
    fn oids_from_klippy_list() {
        assert_eq!(match_oid("config_stepper oid={oid} step_pin=PB13", "config_stepper oid=5 step_pin=PB13"), Some(5));
        assert_eq!(match_oid("config_stepper oid={oid} step_pin=PB13", "config_stepper oid=5 step_pin=PB1"), None);
        assert_eq!(match_oid("config_stepper oid={oid} step_pin=PB1", "config_stepper oid=5 step_pin=PB13"), None);
        let g = [mk("config_stepper oid={oid} step_pin=PB13", "reset_step_clock oid={oid} clock=0", false),
                 mk("config_digital_out oid={oid} pin=PB1 value=1", "update_digital_out oid={oid} value=1", true)];
        let d = dump(&["config_tmcuart oid=0", "config_stepper oid=5 step_pin=PB13", "config_digital_out oid=17 pin=PB1 value=1"],
            &["reset_step_clock oid=5 clock=0", "update_digital_out oid=17 value=1"], 20);
        let (b, oids, slots) = board_config("mcu", "", 0, &g, Some(&d)).unwrap();
        assert_eq!(oids, vec![Some(5), Some(17)]);
        assert_eq!(b.config_cmds.len(), 3);
        assert_eq!(slots, 1);
        // klippy's order differs from the callbacks'
        let d = dump(&["config_digital_out oid=17 pin=PB1 value=1", "config_stepper oid=5 step_pin=PB13"],
            &["reset_step_clock oid=5 clock=0", "update_digital_out oid=17 value=1"], 20);
        assert!(board_config("mcu", "", 0, &g, Some(&d)).unwrap_err().contains("order"));
        // missing, or a restart command missing
        let d = dump(&["config_stepper oid=5 step_pin=PB12"], &["reset_step_clock oid=5 clock=0"], 20);
        assert!(board_config("mcu", "", 0, &g[..1], Some(&d)).unwrap_err().contains("has no"));
        let d = dump(&["config_stepper oid=6 step_pin=PB13"], &["reset_step_clock oid=5 clock=0"], 20);
        assert!(board_config("mcu", "", 0, &g[..1], Some(&d)).unwrap_err().contains("restart"));
        assert!(board_config("mcu", "", 0, &g, None).unwrap_err().contains("--mcu-config"));
    }

    #[test]
    fn query_slot_and_no_oid() {
        // MCU_adc: init line with get_query_slot(oid), batch mode (t = 1);
        // an MCU_adc without samples makes no oid
        let mut adc = GenCmd::new("adc", "config_analog_in oid={oid} pin=PA0".into(), String::new(), true, 0);
        adc.restart.clear();
        adc.init = vec!["query_analog_in oid={oid} clock={query_slot} x=1".into()];
        adc.query_slot = Some(QuerySlot { freq: 144000000., base: 144000000 });
        let g = [mk("config_stepper oid={oid} step_pin=PA7", "reset_step_clock oid={oid} clock=0", false),
                 GenCmd::none("adc PA1"), adc];
        let (config, _, init, n, oids) = generate(&g);
        assert_eq!((n, oids.clone()), (2, vec![Some(0), None, Some(1)]));
        assert_eq!(config[1], "config_analog_in oid=1 pin=PA0");
        assert_eq!(init, vec!["query_analog_in oid=1 clock=145440000 x=1"]);
        // in klippy's list at oid 13: 13 * .01 * 144e6 + 144e6
        let mut d = dump(&["config_stepper oid=0 step_pin=PA7", "config_tmcuart oid=1", "config_analog_in oid=13 pin=PA0"],
            &["reset_step_clock oid=0 clock=0"], 14);
        d["init_cmds"] = json!(["query_analog_in oid=13 clock=162720000 x=1"]);
        let (_, oids, _) = board_config("mcu", "", 0, &g, Some(&d)).unwrap();
        assert_eq!(oids, vec![Some(0), None, Some(13)]);
        d["init_cmds"] = json!(["query_analog_in oid=13 clock=162720001 x=1"]);
        assert!(board_config("mcu", "", 0, &g, Some(&d)).unwrap_err().contains("restart/init"));
    }

    #[test]
    fn repeated_template_in_callback_order() {
        // two endstops with a trsync each, an unported object's trsync
        // between them: each trsync is the first match after its endstop
        let g = [mk("config_endstop oid={oid} pin=PA1 pull_up=0", "endstop_home oid={oid} clock=0", false),
                 mk("config_trsync oid={oid}", "trsync_start oid={oid} report_clock=0", false),
                 mk("config_endstop oid={oid} pin=PA2 pull_up=0", "endstop_home oid={oid} clock=0", false),
                 mk("config_trsync oid={oid}", "trsync_start oid={oid} report_clock=0", false)];
        let d = dump(&["config_endstop oid=0 pin=PB3 pull_up=0", "config_trsync oid=1", "config_endstop oid=2 pin=PA1 pull_up=0",
                       "config_trsync oid=3", "config_endstop oid=4 pin=PA2 pull_up=0", "config_trsync oid=5"],
            &["endstop_home oid=0 clock=0", "trsync_start oid=1 report_clock=0", "endstop_home oid=2 clock=0",
              "trsync_start oid=3 report_clock=0", "endstop_home oid=4 clock=0", "trsync_start oid=5 report_clock=0"], 6);
        let (_, oids, _) = board_config("mcu", "", 0, &g, Some(&d)).unwrap();
        assert_eq!(oids, vec![Some(2), Some(3), Some(4), Some(5)]);
        // a trsync with no match after its endstop
        let d = dump(&["config_trsync oid=1", "config_endstop oid=2 pin=PA1 pull_up=0", "config_trsync oid=3",
                       "config_endstop oid=4 pin=PA2 pull_up=0"],
            &["endstop_home oid=2 clock=0", "trsync_start oid=1 report_clock=0", "trsync_start oid=3 report_clock=0",
              "endstop_home oid=4 clock=0"], 6);
        assert!(board_config("mcu", "", 0, &g, Some(&d)).unwrap_err().contains("none after line"));
        // the same early text twice, after a callback's object: early lines
        // count from the previous early line, not from the callbacks'
        let g = [mk("config_stepper oid={oid} step_pin=PA0", "reset_step_clock oid={oid} clock=0", false),
                 GenCmd::early("mux", "config_digital_out oid={oid} pin=PE7 value=0".into()),
                 GenCmd::early("mux", "config_digital_out oid={oid} pin=PE7 value=0".into())];
        let d = dump(&["config_digital_out oid=1 pin=PE7 value=0", "config_digital_out oid=2 pin=PE7 value=0",
                       "config_tmcuart oid=3 rx_pin=PB11", "config_stepper oid=0 step_pin=PA0"],
            &["reset_step_clock oid=0 clock=0"], 4);
        let (_, oids, _) = board_config("mcu", "", 0, &g, Some(&d)).unwrap();
        assert_eq!(oids, vec![Some(0), Some(1), Some(2)]);
    }

    #[test]
    fn construction_time_lines() {
        // tmc_uart.py: the uart's oid, then its analog mux's select pin
        // (add_config_cmd at construction: before every callback's line),
        // then a stepper
        let uart = GenCmd { restart: Vec::new(), ..mk("config_tmcuart oid={oid} rx_pin=PB11", "", false) };
        let g = [uart, GenCmd::early("mux", "config_digital_out oid={oid} pin=PE7 value=0".into()),
                 mk("config_stepper oid={oid} step_pin=PA0", "reset_step_clock oid={oid} clock=0", false)];
        let (config, _, _, n, oids) = generate(&g);
        assert_eq!(oids, vec![Some(0), Some(1), Some(2)]);
        assert_eq!(n, 3);
        assert_eq!(config, ["config_digital_out oid=1 pin=PE7 value=0", "config_tmcuart oid=0 rx_pin=PB11",
                            "config_stepper oid=2 step_pin=PA0"]);
        // klippy's list in that order reconciles (the early line is not in
        // callback order)
        let d = dump(&["config_digital_out oid=1 pin=PE7 value=0", "config_tmcuart oid=0 rx_pin=PB11",
                       "config_analog_in oid=3 pin=PA0", "config_stepper oid=2 step_pin=PA0"],
            &["reset_step_clock oid=2 clock=0"], 4);
        let (_, oids, _) = board_config("mcu", "", 0, &g, Some(&d)).unwrap();
        assert_eq!(oids, vec![Some(0), Some(1), Some(2)]);
        // as a callback's line it would be out of order
        let mut g2 = g;
        g2[1].early = false;
        assert!(board_config("mcu", "", 0, &g2, Some(&d)).unwrap_err().contains("order"));
    }

    #[test]
    fn early_object_with_callback_line() {
        // the eboard's order (oracle config.json): a digital out's
        // callback, then bus.py's MCU_SPI (config_spi at construction,
        // spi_set_sw_bus from its callback) and lis2dw.py's chip (its
        // config_lis2dw naming the SPI's oid, the query_lis2dw restart
        // command at construction: before every callback's restart line)
        let dout = mk("config_digital_out oid={oid} pin=PB7", "update_digital_out oid={oid} value=1", true);
        let mut spi = GenCmd::early("spi", "config_spi oid={oid} pin=PA4".into());
        spi.late = vec!["spi_set_sw_bus oid={oid} mode=3".into()];
        let mut chip = GenCmd::early("chip", "config_lis2dw oid={oid} bus_oid={prev_oid}".into());
        chip.restart = vec!["query_lis2dw oid={oid} rest_ticks=0".into()];
        let step = mk("config_stepper oid={oid} step_pin=PB14", "reset_step_clock oid={oid} clock=0", false);
        let g = [dout, spi, chip, step];
        let (config, restart, _, n, oids) = generate(&g);
        assert_eq!(oids, vec![Some(3), Some(0), Some(1), Some(2)]);
        assert_eq!(n, 4);
        assert_eq!(config, ["config_spi oid=0 pin=PA4", "config_lis2dw oid=1 bus_oid=0", "config_digital_out oid=3 pin=PB7",
                            "spi_set_sw_bus oid=0 mode=3", "config_stepper oid=2 step_pin=PB14"]);
        assert_eq!(restart, ["query_lis2dw oid=1 rest_ticks=0", "update_digital_out oid=3 value=1", "reset_step_clock oid=2 clock=0"]);
        // reconciled in klippy's list (oids from it, bus_oid the SPI's)
        let d = dump(&["config_spi oid=4 pin=PA4", "config_lis2dw oid=5 bus_oid=4", "config_tmcuart oid=0",
                       "config_digital_out oid=6 pin=PB7", "spi_set_sw_bus oid=4 mode=3", "config_stepper oid=7 step_pin=PB14"],
            &["query_lis2dw oid=5 rest_ticks=0", "update_digital_out oid=6 value=1", "reset_step_clock oid=7 clock=0"], 8);
        let (_, oids, _) = board_config("eboard", "", 0, &g, Some(&d)).unwrap();
        assert_eq!(oids, vec![Some(6), Some(4), Some(5), Some(7)]);
        // the SPI's callback line out of callback order
        let d = dump(&["config_spi oid=4 pin=PA4", "config_lis2dw oid=5 bus_oid=4", "spi_set_sw_bus oid=4 mode=3",
                       "config_digital_out oid=6 pin=PB7", "config_stepper oid=7 step_pin=PB14"],
            &["query_lis2dw oid=5 rest_ticks=0", "update_digital_out oid=6 value=1", "reset_step_clock oid=7 clock=0"], 8);
        assert!(board_config("eboard", "", 0, &g, Some(&d)).unwrap_err().contains("order"));
        // config_lis2dw naming another oid
        let d = dump(&["config_spi oid=4 pin=PA4", "config_lis2dw oid=5 bus_oid=3", "config_digital_out oid=6 pin=PB7",
                       "spi_set_sw_bus oid=4 mode=3", "config_stepper oid=7 step_pin=PB14"],
            &["query_lis2dw oid=5 rest_ticks=0", "update_digital_out oid=6 value=1", "reset_step_clock oid=7 clock=0"], 8);
        assert!(board_config("eboard", "", 0, &g, Some(&d)).unwrap_err().contains("config_lis2dw"));
    }

    #[test]
    fn whole_board_generated() {
        // two steppers (oids at construction) and their enable pins (oids
        // at _build_config), callbacks interleaved as klippy registers them
        let g = [mk("config_stepper oid={oid} step_pin=PA0", "reset_step_clock oid={oid} clock=0", false),
                 mk("config_digital_out oid={oid} pin=PA5", "update_digital_out oid={oid} value=1", true),
                 mk("config_stepper oid={oid} step_pin=PA7", "reset_step_clock oid={oid} clock=0", false),
                 mk("config_digital_out oid={oid} pin=PB1", "update_digital_out oid={oid} value=1", true)];
        let (config, restart, _, n, oids) = generate(&g);
        assert_eq!(oids, vec![Some(0), Some(2), Some(1), Some(3)]);
        assert_eq!(n, 4);
        assert_eq!(config[1], "config_digital_out oid=2 pin=PA5");
        let d = dump(&config.iter().map(String::as_str).collect::<Vec<_>>(), &restart.iter().map(String::as_str).collect::<Vec<_>>(), 4);
        // (klippy's dump says 1 slot: refused, two enable pins take 2)
        assert!(board_config("ifs", "", 0, &g, Some(&d)).unwrap_err().contains("reserved move slots"));
        let mut d2 = d.clone();
        d2["reserved_move_slots"] = json!(2);
        let (b, own, slots) = board_config("ifs", "/dev/ttyS4", 115200, &g, Some(&d2)).unwrap();
        assert_eq!((own, b.oid_count, b.baud, slots), (vec![Some(0), Some(2), Some(1), Some(3)], 4, 115200, 2));
        // klippy counted oids another way: the generated list is refused
        let d = dump(&["config_stepper oid=0 step_pin=PA0", "config_digital_out oid=1 pin=PA5",
                       "config_stepper oid=2 step_pin=PA7", "config_digital_out oid=3 pin=PB1"],
            &["reset_step_clock oid=0 clock=0", "update_digital_out oid=1 value=1",
              "reset_step_clock oid=2 clock=0", "update_digital_out oid=3 value=1"], 4);
        assert!(board_config("ifs", "", 0, &g, Some(&d)).unwrap_err().contains("generated config commands differ"));
    }
}
