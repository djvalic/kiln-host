//! extras/gcode_move.py: G-code coordinates (absolute/relative, G92,
//! SET_GCODE_OFFSET, saved states) and the speed and extrude factors.
//!
//! The move transform chain: bed_mesh sets its transform at config load
//! (`set_base_transform`, set_move_transform without force); exclude_object
//! sets its own later (`set_move_transform`, force=True) and gets bed_mesh's
//! as its next_transform: while gcode_move calls it, the toolhead's move()
//! and get_position() go through bed_mesh's (`ToolHead::next_transform`).
//! Without a transform, moves go straight to toolhead.move.
//!
//! Moves pause (toolhead._check_pause), so the commands that move are
//! functions over the root ([`MotionRoot`]): gcode_move's part computes
//! the move, the root makes it. A transform is called through an Rc, with
//! no borrow held while the toolhead pauses.

use crate::error::CommandError;
use crate::gcode::{Check, GCodeCommand};
use crate::py;
use crate::toolhead::{self, ThHost, ToolHead};
use std::collections::HashMap;
use std::rc::Rc;

/// A gcode_move move transform (`move_transform.move` /
/// `move_transform.get_position`); the next transform in the chain is the
/// toolhead. `&self`: an implementation keeps its state in cells and holds
/// no borrow across the toolhead's move (it may pause).
pub trait MoveTransform {
    fn move_to(&self, h: &mut dyn ThHost, newpos: &[f64], speed: f64) -> Result<(), CommandError>;
    fn get_position(&self, th: &ToolHead) -> Vec<f64>;
}

/// A transform shared with the toolhead (bed_mesh's)
pub type SharedTransform = Rc<dyn MoveTransform>;

/// The root gcode_move's moving commands run on (toolhead and gcode_move)
pub trait MotionRoot: ThHost {
    fn gm(&mut self) -> &mut GCodeMove;
}

/// SAVE_GCODE_STATE contents
#[derive(Clone, Debug)]
pub struct GCodeState {
    pub absolute_coord: bool,
    pub allow_absolute_extrude: bool,
    pub base_position: Vec<f64>,
    pub last_position: Vec<f64>,
    pub homing_position: Vec<f64>,
    pub speed: f64,
    pub speed_factor: f64,
    pub extrude_factor: f64,
}

/// `class GCodeMove`
pub struct GCodeMove {
    /// move_transform set after the config load (exclude_object's)
    pub transform: Option<Rc<dyn MoveTransform>>,
    /// move_transform set at config load (bed_mesh's); the next transform
    /// of `transform` while that is set (None: the toolhead)
    pub base_transform: Option<SharedTransform>,
    pub is_printer_ready: bool,
    pub absolute_coord: bool,
    pub allow_absolute_extrude: bool,
    pub base_position: Vec<f64>,
    pub last_position: Vec<f64>,
    pub homing_position: Vec<f64>,
    /// axis_map in insertion order
    pub axis_map: Vec<(String, usize)>,
    pub speed: f64,
    pub speed_factor: f64,
    pub extrude_factor: f64,
    pub saved_states: HashMap<String, GCodeState>,
}

impl Default for GCodeMove {
    fn default() -> Self {
        Self::new()
    }
}

impl GCodeMove {
    pub fn new() -> Self {
        GCodeMove {
            transform: None,
            base_transform: None,
            is_printer_ready: false,
            absolute_coord: true,
            allow_absolute_extrude: true,
            base_position: vec![0.0; 4],
            last_position: vec![0.0; 4],
            homing_position: vec![0.0; 4],
            axis_map: vec![("X".into(), 0), ("Y".into(), 1), ("Z".into(), 2), ("E".into(), 3)],
            speed: 25.,
            speed_factor: 1. / 60.,
            extrude_factor: 1.,
            saved_states: HashMap::new(),
        }
    }

    /// _handle_ready()
    pub fn handle_ready(&mut self, th: &ToolHead) {
        self.is_printer_ready = true;
        self.reset_last_position(th);
    }

    /// reset_last_position(): on "toolhead:set_position",
    /// "toolhead:manual_move" and "gcode:command_error"
    pub fn reset_last_position(&mut self, th: &ToolHead) {
        if self.is_printer_ready {
            self.last_position = self.position_with_transform(th);
        }
    }

    /// position_with_transform()
    pub fn position_with_transform(&mut self, th: &ToolHead) -> Vec<f64> {
        if let Some(t) = self.transform.clone() {
            // its next transform: the base one, through the toolhead
            let lent = self.base_transform.is_some();
            if lent {
                th.next_transform.set(self.base_transform.take());
            }
            let pos = t.get_position(th);
            if lent {
                self.base_transform = th.next_transform.take();
            }
            return pos;
        }
        match self.base_transform.as_ref() {
            Some(b) => b.get_position(th),
            None => th.get_position(),
        }
    }

    /// set_move_transform(transform, force=True) after the config load:
    /// returns the old one (None: the base transform or the toolhead,
    /// which become the new one's next transform)
    pub fn set_move_transform(&mut self, transform: Option<Rc<dyn MoveTransform>>) -> Option<Rc<dyn MoveTransform>> {
        std::mem::replace(&mut self.transform, transform)
    }

    /// set_move_transform(transform) at config load (force=False)
    pub fn set_base_transform(&mut self, transform: SharedTransform) -> Result<(), String> {
        if self.transform.is_some() || self.base_transform.is_some() {
            return Err("G-Code move transform already specified".into());
        }
        self.base_transform = Some(transform);
        Ok(())
    }

    /// The base transform to the toolhead until `restore_base_transform`:
    /// for a transform that reads its next transform's position outside
    /// gcode_move (exclude_object's _register_transform)
    pub fn lend_base_transform(&mut self, th: &ToolHead) {
        if let Some(b) = self.base_transform.take() {
            th.next_transform.set(Some(b));
        }
    }

    /// The base transform back from the toolhead
    pub fn restore_base_transform(&mut self, th: &ToolHead) {
        if let Some(b) = th.next_transform.take() {
            self.base_transform = Some(b);
        }
    }

    /// _handle_activate_extruder()
    pub fn handle_activate_extruder(&mut self, th: &ToolHead) {
        self.reset_last_position(th);
        self.extrude_factor = 1.;
        self.base_position[3] = self.last_position[3];
    }

    /// _handle_homing_home_axes(homing_state): axes homed
    pub fn handle_homing_home_axes(&mut self, th: &ToolHead, axes: &[usize]) {
        self.reset_last_position(th);
        for &axis in axes {
            self.base_position[axis] = self.homing_position[axis];
        }
    }

    /// _get_gcode_position()
    pub fn get_gcode_position(&self) -> Vec<f64> {
        let mut p: Vec<f64> =
            self.last_position.iter().zip(&self.base_position).map(|(lp, bp)| lp - bp).collect();
        p[3] /= self.extrude_factor;
        p
    }

    /// _get_gcode_speed()
    pub fn get_gcode_speed(&self) -> f64 {
        self.speed / self.speed_factor
    }

    /// _get_gcode_speed_override()
    pub fn get_gcode_speed_override(&self) -> f64 {
        self.speed_factor * 60.
    }

    /// cmd_G1 (also G0) up to the move: the move to make
    pub fn cmd_g1_begin(&mut self, gcmd: &GCodeCommand) -> Result<(Vec<f64>, f64), CommandError> {
        // Move
        let params = gcmd.get_command_parameters();
        let parse_err = || CommandError(format!("Unable to parse move '{}'", gcmd.commandline));
        for (axis, pos) in &self.axis_map {
            if let Some(raw) = params.get(axis) {
                let mut v = py::parse_float(raw).map_err(|_| parse_err())?;
                let mut absolute_coord = self.absolute_coord;
                if axis == "E" {
                    v *= self.extrude_factor;
                    if !self.allow_absolute_extrude {
                        absolute_coord = false;
                    }
                }
                if !absolute_coord {
                    // value relative to position of last move
                    self.last_position[*pos] += v;
                } else {
                    // value relative to base coordinate position
                    self.last_position[*pos] = v + self.base_position[*pos];
                }
            }
        }
        if let Some(raw) = params.get("F") {
            let gcode_speed = py::parse_float(raw).map_err(|_| parse_err())?;
            if gcode_speed <= 0. {
                return Err(CommandError(format!("Invalid speed in '{}'", gcmd.commandline)));
            }
            self.speed = gcode_speed * self.speed_factor;
        }
        Ok((self.last_position.clone(), self.speed))
    }

    /// cmd_G20
    pub fn cmd_g20(&mut self) -> Result<(), CommandError> {
        // Set units to inches
        Err(CommandError("Machine does not support G20 (inches) command".into()))
    }

    /// cmd_M82: don't force relative distances for extrusion
    pub fn cmd_m82(&mut self) {
        self.allow_absolute_extrude = true;
    }

    /// cmd_M83: force relative distances for extrusion
    pub fn cmd_m83(&mut self) {
        self.allow_absolute_extrude = false;
    }

    /// cmd_G90: absolute coordinates
    pub fn cmd_g90(&mut self) {
        self.absolute_coord = true;
    }

    /// cmd_G91: relative coordinates
    pub fn cmd_g91(&mut self) {
        self.absolute_coord = false;
    }

    /// cmd_G92: set position
    pub fn cmd_g92(&mut self, gcmd: &GCodeCommand) -> Result<(), CommandError> {
        let mut offsets = [None; 4];
        for (i, a) in ["X", "Y", "Z", "E"].iter().enumerate() {
            offsets[i] = gcmd.get_float(a, Some(None), Check::NONE)?;
        }
        for (i, offset) in offsets.iter().enumerate() {
            if let Some(mut offset) = *offset {
                if i == 3 {
                    offset *= self.extrude_factor;
                }
                self.base_position[i] = self.last_position[i] - offset;
            }
        }
        if offsets.iter().all(|o| o.is_none()) {
            let lp: Vec<f64> = self.last_position[..4].to_vec();
            self.base_position[..4].copy_from_slice(&lp);
        }
        Ok(())
    }

    /// cmd_M114: "X:%.3f Y:%.3f Z:%.3f E:%.3f"
    pub fn cmd_m114(&self) -> String {
        let p = self.get_gcode_position();
        format!(
            "X:{} Y:{} Z:{} E:{}",
            py::fmt_f(p[0], 3),
            py::fmt_f(p[1], 3),
            py::fmt_f(p[2], 3),
            py::fmt_f(p[3], 3)
        )
    }

    /// cmd_M220: speed factor override percentage
    pub fn cmd_m220(&mut self, gcmd: &GCodeCommand) -> Result<(), CommandError> {
        let s = gcmd.get_float("S", Some(Some(100.)), Check::above(0.))?.unwrap();
        let value = s / (60. * 100.);
        self.speed = self.get_gcode_speed() * value;
        self.speed_factor = value;
        Ok(())
    }

    /// cmd_M221: extrude factor override percentage
    pub fn cmd_m221(&mut self, gcmd: &GCodeCommand) -> Result<(), CommandError> {
        let new_extrude_factor = gcmd.get_float("S", Some(Some(100.)), Check::above(0.))?.unwrap() / 100.;
        let last_e_pos = self.last_position[3];
        let e_value = (last_e_pos - self.base_position[3]) / self.extrude_factor;
        self.base_position[3] = last_e_pos - e_value * new_extrude_factor;
        self.extrude_factor = new_extrude_factor;
        Ok(())
    }

    /// cmd_SET_GCODE_OFFSET up to the move: the move to make (MOVE=1)
    pub fn cmd_set_gcode_offset_begin(&mut self, gcmd: &GCodeCommand) -> Result<Option<(Vec<f64>, f64)>, CommandError> {
        let mut move_delta = [0., 0., 0., 0.];
        for (pos, axis) in ["X", "Y", "Z", "E"].iter().enumerate() {
            let offset = match gcmd.get_float(axis, Some(None), Check::NONE)? {
                Some(o) => o,
                None => match gcmd.get_float(&format!("{axis}_ADJUST"), Some(None), Check::NONE)? {
                    None => continue,
                    Some(o) => o + self.homing_position[pos],
                },
            };
            let delta = offset - self.homing_position[pos];
            move_delta[pos] = delta;
            self.base_position[pos] += delta;
            self.homing_position[pos] = offset;
        }
        // Move the toolhead the given offset if requested
        if gcmd.get_int("MOVE", Some(Some(0)), Check::NONE)?.unwrap() != 0 {
            let speed = gcmd.get_float("MOVE_SPEED", Some(Some(self.speed)), Check::above(0.))?.unwrap();
            for (pos, delta) in move_delta.iter().enumerate() {
                self.last_position[pos] += delta;
            }
            return Ok(Some((self.last_position.clone(), speed)));
        }
        Ok(None)
    }

    /// cmd_SAVE_GCODE_STATE
    pub fn cmd_save_gcode_state(&mut self, gcmd: &GCodeCommand) -> Result<(), CommandError> {
        let state_name = gcmd.get("NAME", Some("default"))?.unwrap();
        self.saved_states.insert(
            state_name,
            GCodeState {
                absolute_coord: self.absolute_coord,
                allow_absolute_extrude: self.allow_absolute_extrude,
                base_position: self.base_position.clone(),
                last_position: self.last_position.clone(),
                homing_position: self.homing_position.clone(),
                speed: self.speed,
                speed_factor: self.speed_factor,
                extrude_factor: self.extrude_factor,
            },
        );
        Ok(())
    }

    /// cmd_RESTORE_GCODE_STATE up to the move: the move to make (MOVE=1)
    pub fn cmd_restore_gcode_state_begin(&mut self, gcmd: &GCodeCommand) -> Result<Option<(Vec<f64>, f64)>, CommandError> {
        let state_name = gcmd.get("NAME", Some("default"))?.unwrap();
        let Some(state) = self.saved_states.get(&state_name).cloned() else {
            return Err(CommandError(format!("Unknown g-code state: {state_name}")));
        };
        // Restore state
        self.absolute_coord = state.absolute_coord;
        self.allow_absolute_extrude = state.allow_absolute_extrude;
        self.base_position[..4].copy_from_slice(&state.base_position[..4]);
        self.homing_position = state.homing_position.clone();
        self.speed = state.speed;
        self.speed_factor = state.speed_factor;
        self.extrude_factor = state.extrude_factor;
        // Restore the relative E position
        let e_diff = self.last_position[3] - state.last_position[3];
        self.base_position[3] += e_diff;
        // Move the toolhead back if requested
        if gcmd.get_int("MOVE", Some(Some(0)), Check::NONE)?.unwrap() != 0 {
            let speed = gcmd.get_float("MOVE_SPEED", Some(Some(self.speed)), Check::above(0.))?.unwrap();
            self.last_position[..3].copy_from_slice(&state.last_position[..3]);
            return Ok(Some((self.last_position.clone(), speed)));
        }
        Ok(None)
    }
}

/// gcode_move.move_with_transform(newpos, speed)
pub fn move_with_transform(h: &mut dyn MotionRoot, newpos: &[f64], speed: f64) -> Result<(), CommandError> {
    let gm = h.gm();
    if let Some(t) = gm.transform.clone() {
        // its next transform: the base one, through the toolhead
        let base = gm.base_transform.take();
        let lent = base.is_some();
        if lent {
            h.th().next_transform.set(base);
        }
        let r = t.move_to(h, newpos, speed);
        if lent {
            let b = h.th().next_transform.take();
            h.gm().base_transform = b;
        }
        return r;
    }
    match gm.base_transform.clone() {
        Some(b) => b.move_to(h, newpos, speed),
        None => toolhead::move_to(h, newpos, speed),
    }
}

/// cmd_G1 (also G0)
pub fn cmd_g1(h: &mut dyn MotionRoot, gcmd: &GCodeCommand) -> Result<(), CommandError> {
    let (pos, speed) = h.gm().cmd_g1_begin(gcmd)?;
    move_with_transform(h, &pos, speed)
}

/// cmd_SET_GCODE_OFFSET
pub fn cmd_set_gcode_offset(h: &mut dyn MotionRoot, gcmd: &GCodeCommand) -> Result<(), CommandError> {
    if let Some((pos, speed)) = h.gm().cmd_set_gcode_offset_begin(gcmd)? {
        move_with_transform(h, &pos, speed)?;
    }
    Ok(())
}

/// cmd_RESTORE_GCODE_STATE
pub fn cmd_restore_gcode_state(h: &mut dyn MotionRoot, gcmd: &GCodeCommand) -> Result<(), CommandError> {
    if let Some((pos, speed)) = h.gm().cmd_restore_gcode_state_begin(gcmd)? {
        move_with_transform(h, &pos, speed)?;
    }
    Ok(())
}
