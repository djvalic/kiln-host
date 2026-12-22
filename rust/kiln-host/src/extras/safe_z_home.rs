//! Batch hw: extras/safe_z_home.py. G28 homes X and Y through the G28 it
//! replaced, moves to home_xy_position, homes Z, with the optional z hop
//! and the move back. Kiln's ad5x.cfg has [homing_override], which klippy
//! refuses next to it (kiln-config's config error); this runs on a config
//! without it.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::{Cmd, Entry};
use kiln_config::modules::hw_probe::SafeZHoming as Config;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::GCodeCommand;

use crate::gcode::{cerr, CResult};
use crate::printer::Host;

/// safe_z_home.SafeZHoming
pub struct SafeZHoming {
    pub home_x_pos: f64,
    pub home_y_pos: f64,
    pub z_hop: f64,
    pub z_hop_speed: f64,
    pub speed: f64,
    pub move_to_previous: bool,
    /// prev_G28: the G28 handler it replaced
    pub prev_g28: Entry,
}

// safe_z_home.SafeZHoming.__init__
#[optimize(size)]
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("safe_z_home").load_config.unwrap())(p, config)?;
    let c = o.downcast_ref::<Config>().expect("safe_z_home's shape");
    // self.prev_G28 = self.gcode.register_command("G28", None)
    let prev_g28 = p.gcode.removed.get("G28").cloned().expect("G28 was registered before");
    p.gcode.set_handler("G28", Cmd::Ported("safe_z_home:G28"))?;
    super::modules(p).borrow_mut().x.pkg_m1.safe_z_home = Some(SafeZHoming {
        home_x_pos: c.home_x_pos,
        home_y_pos: c.home_y_pos,
        z_hop: c.z_hop,
        z_hop_speed: c.z_hop_speed,
        speed: c.speed,
        move_to_previous: c.move_to_previous,
        prev_g28,
    });
    Ok(o)
}

impl Host {
    /// `SafeZHoming.cmd_G28(gcmd)`
    #[optimize(size)]
    pub fn cmd_g28_safe_z(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let s = self.pkg_m1.safe_z_home.as_ref().expect("safe_z_home");
        let (z_hop, z_hop_speed, speed) = (s.z_hop, s.z_hop_speed, s.speed);
        let (home_x, home_y, move_to_previous) = (s.home_x_pos, s.home_y_pos, s.move_to_previous);
        let prev = s.prev_g28.clone();
        if z_hop != 0.0 {
            let homed = self.mh.th.kin.homed_axes();
            let mut pos = self.mh.th.get_position();
            if !homed.contains('z') {
                // Always perform the z_hop if the Z axis is not homed
                pos[2] = 0.;
                self.toolhead_set_position([pos[0], pos[1], pos[2]], "z")?;
                self.toolhead_manual_move(&[None, None, Some(z_hop)], z_hop_speed)?;
                self.mh.th.kin.clear_homing_state("z");
            } else if pos[2] < z_hop {
                // If the Z axis is homed, and below z_hop, lift it to z_hop
                self.toolhead_manual_move(&[None, None, Some(z_hop)], z_hop_speed)?;
            }
        }
        // Determine which axes we need to home
        let params = gcmd.get_command_parameters();
        let (mut need_x, mut need_y, mut need_z) = (params.contains_key("X"), params.contains_key("Y"), params.contains_key("Z"));
        if !need_x && !need_y && !need_z {
            need_x = true;
            need_y = true;
            need_z = true;
        }
        // Home XY axes if necessary
        let mut new_params = Vec::new();
        if need_x {
            new_params.push(("X", "0".to_string()));
        }
        if need_y {
            new_params.push(("Y", "0".to_string()));
        }
        if !new_params.is_empty() {
            let mut g28_gcmd = Host::create_gcode_command("G28", "G28", new_params);
            self.call(&prev, &mut g28_gcmd)?;
        }
        // Home Z axis if necessary
        if need_z {
            // Throw an error if X or Y are not homed
            let homed = self.mh.th.kin.homed_axes();
            if !homed.contains('x') || !homed.contains('y') {
                return Err(cerr("Must home X and Y axes first"));
            }
            // Move to safe XY homing position
            let prevpos = self.mh.th.get_position();
            self.toolhead_manual_move(&[Some(home_x), Some(home_y)], speed)?;
            // Home Z
            let mut g28_gcmd = Host::create_gcode_command("G28", "G28", vec![("Z", "0".to_string())]);
            self.call(&prev, &mut g28_gcmd)?;
            // Perform Z Hop again for pressure-based probes
            if z_hop != 0.0 {
                let pos = self.mh.th.get_position();
                if pos[2] < z_hop {
                    self.toolhead_manual_move(&[None, None, Some(z_hop)], z_hop_speed)?;
                }
            }
            // Move XY back to previous positions
            if move_to_previous {
                self.toolhead_manual_move(&[Some(prevpos[0]), Some(prevpos[1])], speed)?;
            }
        }
        Ok(())
    }
}
