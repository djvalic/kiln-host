//! The printer events Kiln's extras send and listen to (stage 7), with
//! the arguments klippy gives them, so the sending package and the
//! listening ones agree on one shape. A listener registers as any module
//! does (`load::on(p, NAME, ...)` in its load_config) and reads the
//! arguments with the parser here; a sender uses the send function.
//!
//! - `ad5x_weight:sample (eventtime, raw, force)`: ad5x_weight.py
//!   `_monitor_sample` (raw an int, force a float); the nozzle guard and
//!   ad5x_setup listen.
//! - `ifs:loaded (channel)`: ifs.py `_set_loaded` (an int, 0 nothing
//!   loaded); plugins listen (docs/plugin-api.md).
//! - `homing:homing_move_begin` / `_end` (hmove) and
//!   `homing:home_rails_begin` / `_end` (homing, rails): homing.py; sent
//!   by extras/homing.rs, `_begin` with the rails' indices (ad5x_resume
//!   asks for Z's), else without the objects (the nozzle guard takes
//!   `*args`).
//! - `klippy:notify_mcu_error (msg, error)`: klippy.py `_connect`'s MCU
//!   error (live mode, live/mod.rs); ad5x_log dumps its ring with msg.

use kiln_config::printer::EventArg;
use kiln_config::PyVal;

use crate::printer::Host;

pub const WEIGHT_SAMPLE: &str = "ad5x_weight:sample";
pub const IFS_LOADED: &str = "ifs:loaded";
pub const HOMING_MOVE_BEGIN: &str = "homing:homing_move_begin";
pub const HOMING_MOVE_END: &str = "homing:homing_move_end";
pub const HOME_RAILS_BEGIN: &str = "homing:home_rails_begin";
pub const HOME_RAILS_END: &str = "homing:home_rails_end";
pub const NOTIFY_MCU_ERROR: &str = "klippy:notify_mcu_error";

fn float(a: Option<&EventArg>) -> Option<f64> {
    match a {
        Some(EventArg::Val(PyVal::Float(f))) => Some(*f),
        _ => None,
    }
}

fn int(a: Option<&EventArg>) -> Option<i64> {
    match a {
        Some(EventArg::Val(PyVal::Int(i))) => Some(*i),
        _ => None,
    }
}

/// printer.send_event("ad5x_weight:sample", now, raw, force)
pub fn send_weight_sample(h: &mut Host, eventtime: f64, raw: i64, force: f64) -> kiln_config::Result<()> {
    let args = [EventArg::Val(PyVal::Float(eventtime)), EventArg::Val(PyVal::Int(raw)), EventArg::Val(PyVal::Float(force))];
    h.send_event(WEIGHT_SAMPLE, &args)
}

/// A handler's (eventtime, raw, force)
pub fn weight_sample(args: &[EventArg]) -> Option<(f64, i64, f64)> {
    Some((float(args.first())?, int(args.get(1))?, float(args.get(2))?))
}

/// printer.send_event("ifs:loaded", chan)
pub fn send_ifs_loaded(h: &mut Host, channel: i64) -> kiln_config::Result<()> {
    h.send_event(IFS_LOADED, &[EventArg::Val(PyVal::Int(channel))])
}

/// A handler's channel
pub fn ifs_loaded(args: &[EventArg]) -> Option<i64> {
    int(args.first())
}

/// A klippy:notify_mcu_error handler's msg (klippy's second argument is
/// {"error": text}, kiln-host's the text; no Kiln module reads it)
pub fn mcu_error_msg(args: &[EventArg]) -> Option<&str> {
    match args.first() {
        Some(EventArg::Val(PyVal::Str(s))) => Some(s),
        _ => None,
    }
}
