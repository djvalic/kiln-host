//! live/replay.rs in a build without the test-harness feature (the
//! printer's): no replay ever runs, so every hook kiln-host's modules
//! call answers as replay.rs does outside a replay (docs/bleeding-edge.md,
//! "Stage 7 G"). `kiln-host --live-replay` refuses to start (main.rs).

use kiln_reactor::{Completion, ScriptClock};

/// The scenario's plugin modules: none
pub fn plugin_modules() -> Vec<String> {
    Vec::new()
}

/// A replay runs: never
pub fn active() -> bool {
    false
}

pub fn on_out(_msg: &str) {}

pub fn on_shutdown(_in_shutdown_state: bool, _msg: &str) {}

pub fn load_aio(_p: &kiln_config::printer::Printer) {}

/// Only called while a replay runs (virtual_sdcard checks `active()`)
pub fn aio_submit(_c: &Completion<()>) {
    unreachable!("live replay: aio_submit without a replay");
}

pub fn script_clock() -> Option<Box<dyn ScriptClock>> {
    None
}

/// A file under /tmp/: the path itself
pub fn tmp_path(path: &str) -> String {
    path.to_string()
}

pub fn api_uid() -> Option<u64> {
    None
}

pub fn wall_time() -> Option<f64> {
    None
}

pub fn note_motion_queuing(_p: &kiln_config::printer::Printer) {}
