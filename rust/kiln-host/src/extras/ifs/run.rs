//! klipper/extras/ifs.py's `_run` (Kiln v1.0.1-next c783e3df): a function
//! under the IFS mutex, its IfsError turned into a G-code error after a
//! best-effort reset (`_reset_after_error`), with `_clear_error` and
//! `_abort_swap`. Ported by package I2 for the commands that only talk
//! over the link (IFS_SEND, IFS_SET_CURRENT, IFS_STOP, IFS_RESET); `op`,
//! `target`, `home=True` (_require_homed's G28 inside the operation) and
//! a swap's abort_gcode for the operations (package I3a, ops.rs).
//! The RESUME check after a swap that failed in a print and the purge
//! test's heat guard (_IFS_RESUME_CHECK, _IFS_HEAT_GUARD; Kiln 4966a53e,
//! issues #131, #133).

use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::CommandError;
use kiln_serial::log;

use super::model::IfsError;
use super::serial;
use super::state::ifs;
use crate::gcode::{cerr, CResult};
use crate::printer::Host;

/// What the function under `_run` raises: an IfsError, or any other
/// exception (a G-code error inside, or a Python error such as
/// UnicodeEncodeError: `except Exception`, cleaned up and raised again)
pub enum Fail {
    Ifs(IfsError),
    Other(CommandError),
}

impl From<CommandError> for Fail {
    #[optimize(size)]
    fn from(e: CommandError) -> Fail {
        Fail::Other(e)
    }
}

/// `_run`'s keyword arguments
pub struct Opts {
    /// wait=: toolhead.wait_moves() first (default True)
    pub wait: bool,
    /// op= (OPERATIONS), "" for a query or a raw command
    pub op: &'static str,
    /// target= (op's slot)
    pub target: i64,
    /// keep_stop=: a stop already requested counts
    pub keep_stop: bool,
    /// home=: G28 first, inside the operation (_require_homed)
    pub home: bool,
}

impl Default for Opts {
    #[optimize(size)]
    fn default() -> Opts {
        Opts { wait: true, op: "", target: 0, keep_stop: false, home: false }
    }
}

// IFS._clear_error: a success, IFS_RESET or IFS_RESET_DRIVER
#[optimize(size)]
pub fn clear_error(h: &mut Host) {
    let s = ifs(h);
    s.error = None;
    s.error_channel = 0;
    s.driver_fault = false;
}

// IFS._end_operation
#[optimize(size)]
pub fn end_operation(h: &mut Host) {
    let s = ifs(h);
    s.operation.clear();
    s.target_channel = 0;
    s.phase.clear();
    s.step_activity = None;
    s.step_channel = 0;
}

// IFS._reset_after_error: the IFS back to idle (F15), or in MCU mode both
// motors off. "" or why that failed; never an IfsError or a G-code error
// (the one that stopped the operation is reported); another exception
// goes on (Err)
#[optimize(size)]
pub fn reset_after_error(h: &mut Host) -> Result<String, CommandError> {
    let r: Result<(), String> = if ifs(h).is_mcu_mode {
        let names = {
            let c = &ifs(h).cfg;
            [c.feeder_name.clone(), c.selector_name.clone()]
        };
        let mut r = Ok(());
        for name in names {
            match h.run_script_from_command(&format!("MANUAL_STEPPER STEPPER={name} ENABLE=0")) {
                Err(e) if crate::gcode::is_internal(&e) => return Err(e),
                Err(e) => {
                    r = Err(e.0);
                    break;
                }
                Ok(()) => {}
            }
        }
        if r.is_ok() {
            let s = ifs(h);
            s.selector_homed = false;
            s.mcu_selected = 0;
        }
        r
    } else {
        match serial::request(h, serial::fcode::RESET) {
            Err(e) if e.msg.starts_with(crate::gcode::INTERNAL) => return Err(CommandError(e.msg)),
            r => r.map(|_| ()).map_err(|e| e.msg),
        }
    };
    match r {
        Ok(()) => Ok(String::new()),
        Err(e) => {
            log::info(&format!("ifs: reset after an error failed: {e}"));
            Ok(e)
        }
    }
}

// IFS._abort_swap: a swap failed after before_gcode ran: abort_gcode
// puts back what it changed; its errors are logged (the IFS error is
// what the user sees)
#[optimize(size)]
fn abort_swap(h: &mut Host) {
    let Some((old, new)) = ifs(h).swap_open.take() else { return };
    let params = vec![("OLD", super::ops::Param::I(old)), ("NEW", super::ops::Param::I(new))];
    if let Err(e) = super::ops::run_template(h, super::ops::T_ABORT, params) {
        log::warning(&format!("ifs: abort_gcode failed: {}", e.0));
    }
}

// IFS._run
#[optimize(size)]
pub fn run<T>(h: &mut Host, opts: Opts, func: impl FnOnce(&mut Host) -> Result<T, Fail>) -> Result<T, CommandError> {
    // A stop pressed while the queued moves of an earlier command run
    // counts for this one: the flag is cleared before the wait, not after
    if !opts.keep_stop {
        ifs(h).stop_requested = false;
    }
    if opts.wait {
        kiln_motion::toolhead::wait_moves(h);
    }
    let mut op = opts.op;
    if matches!(op, "load" | "swap" | "prefeed") && ifs(h).refill_busy {
        // IFS_PREFEED/IFS_SWAP from _do_refill
        op = "refill";
    }
    ifs(h).busy = true;
    if !op.is_empty() {
        end_operation(h);
        let s = ifs(h);
        s.operation = op.to_string();
        s.target_channel = opts.target;
    }
    if opts.home
        && let Err(e) = super::ops::home_printer(h)
    {
        // the finally: no reset, no abort_gcode
        if !op.is_empty() {
            end_operation(h);
        }
        ifs(h).busy = false;
        return Err(e);
    }
    let m = ifs(h).mutex.clone();
    if let Err(e) = m.lock(h) {
        crate::printer::not_ported_pause_pub(&e);
    }
    let r = match func(h) {
        Ok(v) => {
            clear_error(h);
            Ok(v)
        }
        // kiln-host's own limit: the command stops with its text
        Err(Fail::Ifs(e)) if e.not_ported => Err(cerr(e.msg)),
        Err(Fail::Ifs(e)) if e.msg.starts_with(crate::gcode::INTERNAL) => other(h, CommandError(e.msg), &opts),
        Err(Fail::Ifs(e)) => {
            let s = ifs(h);
            s.error = Some(e.msg.clone());
            s.error_channel = 0;
            if !op.is_empty() {
                // The slot the failed step moved, else the target
                s.error_channel = if s.step_channel != 0 { s.step_channel } else { s.target_channel };
                s.driver_fault = e.fault && !s.stop_requested;
            }
            match reset_after_error(h) {
                Err(x) => Err(x),
                Ok(reset) => {
                    abort_swap(h);
                    note_failed_swap(h, opts.op, opts.target);
                    let mut msg = format!("IFS: {}", e.msg);
                    if !reset.is_empty() {
                        msg += &format!(" (reset failed: {reset})");
                    }
                    Err(cerr(msg))
                }
            }
        }
        Err(Fail::Other(e)) => other(h, e, &opts),
    };
    m.unlock();
    if !op.is_empty() {
        end_operation(h);
    }
    ifs(h).busy = false;
    r
}

// _run's `except Exception`: the same clean-up, then raised again
#[optimize(size)]
fn other<T>(h: &mut Host, e: CommandError, opts: &Opts) -> Result<T, CommandError> {
    reset_after_error(h)?;
    abort_swap(h);
    note_failed_swap(h, opts.op, opts.target);
    Err(e)
}

/// _note_failed_swap's test: the slot RESUME waits for (0: none). Only a
/// swap or a load with a target, only while the print holds the printer
/// (asked last, as the Python's `or` does)
#[optimize(size)]
pub(super) fn failed_swap_slot(op: &str, target: i64, holds: impl FnOnce() -> bool) -> i64 {
    if !matches!(op, "swap" | "load") || target == 0 || !holds() {
        return 0;
    }
    target
}

// IFS._note_failed_swap: a swap or load in a print failed (_run, with the
// op and target it was given): RESUME waits for the slot it was loading
#[optimize(size)]
pub fn note_failed_swap(h: &mut Host, op: &str, target: i64) {
    let slot = failed_swap_slot(op, target, || h.ifs_print_holds_printer());
    if slot == 0 {
        return;
    }
    ifs(h).resume_needs = slot;
    log::info(&format!("ifs: {op} to slot {slot} failed in a print: RESUME waits for slot {slot} in the toolhead"));
}

// IFS._resume_clear
#[optimize(size)]
pub fn resume_clear(h: &mut Host, why: &str) {
    let s = ifs(h);
    if s.resume_needs != 0 {
        log::info(&format!("ifs: RESUME no longer waits for slot {}: {why}", s.resume_needs));
        s.resume_needs = 0;
    }
}

/// _set_channel's test: a later load of Kiln's own (any slot: the user
/// chose it), or the slot the failed swap wanted named as loaded
#[optimize(size)]
pub(super) fn set_channel_clears(need: i64, chan: i64, source: &str) -> bool {
    need != 0 && chan != 0 && (chan == need || source == "kiln")
}

/// cmd_RESUME_CHECK's first two tests, before FORCE= is read: no failed
/// colour change; its slot loaded (cleared, why); RESUME waits for it
#[derive(Debug, PartialEq)]
pub(super) enum Check0 {
    Pass,
    Loaded(String),
    Waits(i64),
}

#[optimize(size)]
pub(super) fn resume_check0(need: i64, channel: i64) -> Check0 {
    if need == 0 {
        Check0::Pass
    } else if channel == need {
        Check0::Loaded(format!("slot {need} is loaded"))
    } else {
        Check0::Waits(need)
    }
}

/// cmd_RESUME_CHECK's refusal
#[optimize(size)]
pub(super) fn resume_refusal(need: i64, channel: i64) -> String {
    let now = if channel != 0 {
        format!("slot {channel} is still recorded in the toolhead, maybe already cut")
    } else {
        "no slot is recorded in the toolhead".to_string()
    };
    format!(
        "RESUME refused: the colour change to slot {need} failed, and {now}. Load slot {need} first (IFS_LOAD SLOT={need}, or Load on the screen), then RESUME. To resume anyway: RESUME FORCE=1"
    )
}

// IFS.cmd_RESUME_CHECK (_IFS_RESUME_CHECK, from _KILN_RESUME): refused
// after a failed colour change until its slot is loaded; FORCE=1 resumes
// anyway
#[optimize(size)]
pub fn cmd_resume_check(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let channel = ifs(h).channel;
    let need = match resume_check0(ifs(h).resume_needs, channel) {
        Check0::Pass => return Ok(()),
        Check0::Loaded(why) => {
            resume_clear(h, &why);
            return Ok(());
        }
        Check0::Waits(need) => need,
    };
    let check = Check { minval: Some(Num::I(0)), maxval: Some(Num::I(1)), ..Check::NONE };
    if gcmd.get_int("FORCE", Some(Some(0)), check)?.unwrap() != 0 {
        resume_clear(h, "RESUME FORCE=1");
        h.respond_info(&format!("IFS: resuming with FORCE=1, although slot {need} is not loaded"), true);
        return Ok(());
    }
    Err(cerr(resume_refusal(need, channel)))
}

/// What _IFS_HEAT_GUARD runs (Host; a recording stand-in in the tests)
pub(super) trait Scripts {
    /// gcode.run_script_from_command(script)
    fn run(&mut self, script: &str) -> CResult;
    /// gcode.respond_info(msg)
    fn respond(&mut self, msg: &str);
    /// logging.warning(msg)
    fn warning(&mut self, msg: &str);
}

impl Scripts for Host {
    #[optimize(size)]
    fn run(&mut self, script: &str) -> CResult {
        self.run_script_from_command(script)
    }
    #[optimize(size)]
    fn respond(&mut self, msg: &str) {
        self.respond_info(msg, true);
    }
    #[optimize(size)]
    fn warning(&mut self, msg: &str) {
        log::warning(msg);
    }
}

// IFS.cmd_HEAT_GUARD (_IFS_HEAT_GUARD, IFS_PURGE_TEST's): run MACRO= with
// the other parameters (sorted); when it fails, the nozzle and bed
// heaters off, then its error (a macro has no try/finally)
#[optimize(size)]
pub(super) fn heat_guard<S: Scripts>(s: &mut S, params: &kiln_motion::gcode::Params) -> CResult {
    let mut params: Vec<(String, String)> = params.iter().map(|(k, v)| (k.clone(), v.clone())).collect();
    // params.pop('MACRO', '').strip().upper()
    let macro_name = match params.iter().position(|(k, _)| k == "MACRO") {
        Some(i) => kiln_py::strip(&params.remove(i).1).to_uppercase(),
        None => String::new(),
    };
    if macro_name.is_empty() {
        return Err(cerr("_IFS_HEAT_GUARD: give MACRO="));
    }
    kiln_py::sort(&mut params);
    let mut script = macro_name.clone();
    for (k, v) in &params {
        script.push(' ');
        script.push_str(k);
        script.push('=');
        script.push_str(v);
    }
    let r = s.run(&script);
    if r.is_err() {
        match s.run("M104 S0\nM140 S0") {
            Ok(()) => s.respond(&format!("IFS: {macro_name} stopped: nozzle and bed heaters off")),
            Err(e) => s.warning(&format!("ifs: heaters off after {macro_name} failed: {}", e.0)),
        }
    }
    r
}

// IFS.cmd_HEAT_GUARD
#[optimize(size)]
pub fn cmd_heat_guard(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let params = gcmd.get_command_parameters().clone();
    heat_guard(h, &params)
}

#[cfg(test)]
mod tests {
    use super::*;

    // test_ifs.py "#133: a failed swap outside a print: no check" and the
    // swap/load cases: only a swap or a load with a target in a print
    #[test]
    #[optimize(size)]
    fn failed_swap_slot_as_python() {
        assert_eq!(failed_swap_slot("swap", 3, || true), 3);
        assert_eq!(failed_swap_slot("load", 2, || true), 2);
        assert_eq!(failed_swap_slot("swap", 3, || false), 0);
        assert_eq!(failed_swap_slot("unload", 3, || true), 0);
        assert_eq!(failed_swap_slot("select", 3, || true), 0);
        assert_eq!(failed_swap_slot("refill", 3, || true), 0);
        assert_eq!(failed_swap_slot("swap", 0, || panic!("asked")), 0);
        assert_eq!(failed_swap_slot("", 2, || panic!("asked")), 0);
    }

    // test_ifs.py "#133: a later load of another slot clears it",
    // "IFS_SET_CHANNEL: another slot keeps it, slot 3 clears"
    #[test]
    #[optimize(size)]
    fn set_channel_clears_as_python() {
        assert!(set_channel_clears(3, 3, "user"));
        assert!(set_channel_clears(3, 2, "kiln"));
        assert!(!set_channel_clears(3, 2, "user"));
        assert!(!set_channel_clears(3, 0, "kiln"));
        assert!(!set_channel_clears(0, 3, "kiln"));
    }

    // test_ifs.py "#133: RESUME refused, slot 3 named, FORCE=1 told" and
    // test_pause_park.py FailedSwap: the refusal's text, the loaded slot
    #[test]
    #[optimize(size)]
    fn resume_check_as_python() {
        assert_eq!(resume_check0(0, 4), Check0::Pass);
        assert_eq!(resume_check0(3, 3), Check0::Loaded("slot 3 is loaded".into()));
        assert_eq!(resume_check0(3, 4), Check0::Waits(3));
        assert_eq!(resume_check0(3, 0), Check0::Waits(3));
        assert_eq!(
            resume_refusal(3, 4),
            "RESUME refused: the colour change to slot 3 failed, and slot 4 is still recorded in the toolhead, maybe already cut. Load slot 3 first (IFS_LOAD SLOT=3, or Load on the screen), then RESUME. To resume anyway: RESUME FORCE=1"
        );
        assert_eq!(
            resume_refusal(3, 0),
            "RESUME refused: the colour change to slot 3 failed, and no slot is recorded in the toolhead. Load slot 3 first (IFS_LOAD SLOT=3, or Load on the screen), then RESUME. To resume anyway: RESUME FORCE=1"
        );
    }

    /// _IFS_HEAT_GUARD's G-code: what ran, what was said; the scripts
    /// that fail
    struct Gcode {
        fail: Vec<&'static str>,
        log: Vec<String>,
    }

    impl Scripts for Gcode {
        #[optimize(size)]
        fn run(&mut self, script: &str) -> CResult {
            self.log.push(format!("run {script}"));
            if self.fail.iter().any(|f| script.starts_with(f)) {
                return Err(cerr(format!("{script} failed")));
            }
            Ok(())
        }
        #[optimize(size)]
        fn respond(&mut self, msg: &str) {
            self.log.push(format!("respond {msg}"));
        }
        #[optimize(size)]
        fn warning(&mut self, msg: &str) {
            self.log.push(format!("warning {msg}"));
        }
    }

    #[optimize(size)]
    fn guard(fail: Vec<&'static str>, params: &[(&str, &str)]) -> (CResult, Vec<String>) {
        let p: kiln_motion::gcode::Params = params.iter().map(|(k, v)| (k.to_string(), v.to_string())).collect();
        let mut g = Gcode { fail, log: Vec::new() };
        let r = heat_guard(&mut g, &p);
        (r, g.log)
    }

    // test_ifs.py "#131: heat guard: the macro with its parameters", "a
    // failure: heaters off, then the error"
    #[test]
    #[optimize(size)]
    fn heat_guard_as_python() {
        let (r, log) = guard(vec![], &[("MACRO", "_ifs_purge_test_run"), ("TO", "2"), ("FROM", "1"), ("STEP", "10.0")]);
        assert!(r.is_ok());
        assert_eq!(log, ["run _IFS_PURGE_TEST_RUN FROM=1 STEP=10.0 TO=2"]);
        let (r, log) = guard(vec!["_IFS"], &[("FROM", "1"), ("MACRO", " _IFS_PURGE_TEST_RUN "), ("TO", "2")]);
        assert_eq!(r.unwrap_err().0, "_IFS_PURGE_TEST_RUN FROM=1 TO=2 failed");
        assert_eq!(
            log,
            [
                "run _IFS_PURGE_TEST_RUN FROM=1 TO=2",
                "run M104 S0\nM140 S0",
                "respond IFS: _IFS_PURGE_TEST_RUN stopped: nozzle and bed heaters off",
            ]
        );
        // the heaters off failing too: logged, the macro's error raised
        let (r, log) = guard(vec!["_IFS", "M104"], &[("MACRO", "_IFS_X")]);
        assert_eq!(r.unwrap_err().0, "_IFS_X failed");
        assert_eq!(log[2], "warning ifs: heaters off after _IFS_X failed: M104 S0\nM140 S0 failed");
        // no MACRO, or an empty one: the error, nothing run
        for p in [&[("FROM", "1")][..], &[("MACRO", "  ")][..]] {
            let (r, log) = guard(vec![], p);
            assert_eq!(r.unwrap_err().0, "_IFS_HEAT_GUARD: give MACRO=");
            assert!(log.is_empty());
        }
    }
}
