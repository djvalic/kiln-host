//! Klipper's motion planning (klippy host side), ported from the pinned
//! Python function by function: toolhead.py (Move, LookAheadQueue,
//! ToolHead's print_time and flush logic, velocity limits),
//! kinematics/corexy.py and cartesian.py (move checks, homing state),
//! kinematics/extruder.py (extruder move checks and junctions),
//! extras/gcode_move.py (G-code coordinates) and the Python half of
//! extras/motion_queuing.py. The C motion code (trapq, itersolve,
//! stepcompress) sits behind [`sink::MoveSink`].
//!
//! See docs/bleeding-edge.md, "Stage 2: kiln-motion".

pub mod config;
pub mod error;
pub mod extruder;
pub mod gcode;
pub mod gcode_move;
pub mod host;
pub mod kinematics;
pub mod lookahead;
pub mod motion_queuing;
pub mod py;
pub mod reactor;
pub mod replay;
pub mod sink;
pub mod toolhead;

pub use error::{CommandError, ConfigError};
pub use sink::{MoveSink, TrapqId, TrapqMove};
