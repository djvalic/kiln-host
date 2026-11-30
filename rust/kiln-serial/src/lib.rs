//! Klipper MCU link, host side: a port of klippy's `chelper/serialqueue.c`
//! (background I/O thread, blocks, seq/ack/nak, retransmit with RTT/RTO,
//! receive window, command queues ordered by min_clock/req_clock, stats),
//! `serialhdl.py` (connect, identify, response dispatch) and `clocksync.py`
//! (ClockSync, SecondarySync), plus the connect/config/stats/shutdown parts
//! of `mcu.py` that a link needs. Wire protocol: `kiln-proto`.
//!
//! Threads as in klippy: per MCU one serialqueue thread (poll loop) and one
//! dispatch thread (serialhdl `_bg_thread`); one reactor thread for timers
//! (get_clock, Stats). std threads only, no async runtime.
//!
//! Batch mode (klippy `-o`/`-d`: the boards' streams to files, the
//! oracle of the port): `batch`, `SerialReader::connect_file`,
//! `ClockSync::connect_file`, the file branches of `Mcu`.

pub mod batch;
pub mod clocksync;
pub mod log;
pub mod mcu;
pub mod reactor;
pub mod serialhdl;
pub mod serialqueue;
pub mod sys;
pub mod tdd;
pub mod wait;
