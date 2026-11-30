//! extras/homing_override.py: G28 runs the configured G-code in place of
//! the normal homing (the template with params and rawparams, through
//! extras/pkg_j.rs).

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::{Cmd, Entry};
use kiln_config::modules::motion::HomingOverride as HomingOverrideConfig;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::GCodeCommand;

use crate::gcode::CResult;
use crate::printer::Host;

/// homing_override.py `HomingOverride`
pub struct HomingOverride {
    pub start_pos: Vec<Option<f64>>,
    pub axes: String,
    pub template_name: String,
    pub script: String,
    pub in_script: bool,
    /// prev_G28: the G28 handler it replaced
    pub prev_g28: Entry,
}

// homing_override.HomingOverride.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("homing_override").load_config.unwrap())(p, config)?;
    let c = o.downcast_ref::<HomingOverrideConfig>().expect("homing_override's shape");
    // self.prev_G28 = self.gcode.register_command("G28", None)
    let prev_g28 = p.gcode.removed.get("G28").cloned().expect("G28 was registered before");
    p.gcode.set_handler("G28", Cmd::Ported("homing_override:G28"))?;
    super::modules(p).borrow_mut().x.pkg_m1.homing_override = Some(HomingOverride {
        start_pos: c.start_pos.clone(),
        axes: c.axes.clone(),
        template_name: c.template.name.clone(),
        script: c.template.script.clone(),
        in_script: false,
        prev_g28,
    });
    Ok(o)
}

impl Host {
    /// `HomingOverride.cmd_G28(gcmd)`
    pub fn cmd_g28_override(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let ho = self.pkg_m1.homing_override.as_ref().expect("homing_override");
        if ho.in_script {
            // Was called recursively - invoke the real G28 command
            let prev = ho.prev_g28.clone();
            return self.call(&prev, gcmd);
        }
        // if no axis is given as parameter we assume the override
        let params = gcmd.get_command_parameters();
        let no_axis = !["X", "Y", "Z"].iter().any(|a| params.contains_key(a));
        let ovr = no_axis || ho.axes.chars().any(|a| params.contains_key(&a.to_string()));
        if !ovr {
            let prev = ho.prev_g28.clone();
            return self.call(&prev, gcmd);
        }
        // Calculate forced position (if configured)
        let mut pos = self.mh.th.get_position();
        let mut homing_axes = String::new();
        for (axis, loc) in ho.start_pos.clone().iter().enumerate() {
            if let Some(l) = loc {
                pos[axis] = *l;
                homing_axes.push(['x', 'y', 'z'][axis]);
            }
        }
        self.toolhead_set_position([pos[0], pos[1], pos[2]], &homing_axes)?;
        // Perform homing: the template with params and rawparams
        let ho = self.pkg_m1.homing_override.as_ref().unwrap();
        let (name, script) = (ho.template_name.clone(), ho.script.clone());
        let script = super::pkg_j::render(self, &name, &script, super::pkg_j::Ctx::Homing(gcmd))?;
        self.pkg_m1.homing_override.as_mut().unwrap().in_script = true;
        let r = self.run_script_from_command(&script);
        if let Some(ho) = self.pkg_m1.homing_override.as_mut() {
            ho.in_script = false;
        }
        r
    }
}
