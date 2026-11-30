//! klipper/extras/ifs.py's `_run` (Kiln v1.0.1-next c783e3df): a function
//! under the IFS mutex, its IfsError turned into a G-code error after a
//! best-effort reset (`_reset_after_error`), with `_clear_error` and
//! `_abort_swap`. Ported by package I2 for the commands that only talk
//! over the link (IFS_SEND, IFS_SET_CURRENT, IFS_STOP, IFS_RESET); `op`,
//! `target`, `home=True` (_require_homed's G28 inside the operation) and
//! a swap's abort_gcode for the operations (package I3a, ops.rs).

use kiln_motion::CommandError;
use kiln_serial::log;

use super::model::IfsError;
use super::serial;
use super::state::ifs;
use crate::gcode::cerr;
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
        Err(Fail::Ifs(e)) if e.msg.starts_with(crate::gcode::INTERNAL) => other(h, CommandError(e.msg)),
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
                    let mut msg = format!("IFS: {}", e.msg);
                    if !reset.is_empty() {
                        msg += &format!(" (reset failed: {reset})");
                    }
                    Err(cerr(msg))
                }
            }
        }
        Err(Fail::Other(e)) => other(h, e),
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
fn other<T>(h: &mut Host, e: CommandError) -> Result<T, CommandError> {
    reset_after_error(h)?;
    abort_swap(h);
    Err(e)
}
