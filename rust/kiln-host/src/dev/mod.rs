//! The devices and processes of Kiln's extras (stage 7), each real or
//! scripted: `tty` (the IFS on stock firmware, the weighing board) and
//! `spawn` (the sound player, the plugins' git jobs). The live replay
//! (live/replay.rs, package L) plugs its scripts in with
//! `tty::set_opener` and `spawn::set_spawner`; everything else uses the
//! real side. Reactor thread only (thread-local state, no atomics).

pub mod spawn;
pub mod tty;
