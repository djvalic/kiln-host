//! extras/exclude_object.py: object definitions, START/END markers,
//! EXCLUDE_OBJECT, and the move transform that drops moves inside an
//! excluded object and catches up the E position after it. The transform
//! sits on gcode_move (kiln-motion's MoveTransform); its next transform is
//! the toolhead (bed_mesh's own transform, a pass-through without a loaded
//! mesh, is stage 4). A tuning tower at the head of the chain keeps the
//! transform from loading or unloading (tuning_tower.rs).

use std::cell::RefCell;
use std::rc::Rc;

use kiln_motion::gcode::GCodeCommand;
use kiln_motion::gcode_move::MoveTransform;
use kiln_motion::py;
use kiln_motion::toolhead::{ThHost, ToolHead};
use kiln_motion::CommandError;
use kiln_serial::log;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::modules::misc;
use kiln_config::printer::{Object, Printer};

use crate::load;
use crate::gcode::{cerr, internal, CResult};
use crate::printer::Host;
use crate::pyval::{self, PyVal};

/// `class ExcludeObject`
pub struct ExcludeObject {
    pub registered: bool,
    pub last_position_extruded: [f64; 4],
    pub last_position_excluded: [f64; 4],
    /// extrusion_offsets: the extruder's (only one extruder here)
    pub offsets: Option<[f64; 4]>,
    pub max_position_extruded: f64,
    pub max_position_excluded: f64,
    pub extruder_adj: f64,
    pub initial_extrusion_moves: i32,
    pub last_position: [f64; 4],
    pub objects: Vec<PyVal>,
    pub excluded_objects: Vec<String>,
    pub current_object: Option<String>,
    pub in_excluded_region: bool,
    pub was_excluded_at_start: bool,
    /// next_transform while registered (None: bed_mesh's base transform
    /// or the toolhead; Some: a transform set before, skew_correction's)
    pub next: Option<Rc<dyn MoveTransform>>,
}

// exclude_object.ExcludeObject.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let c = misc::exclude_object_config(p, config)?;
    load::ported(p, &["EXCLUDE_OBJECT_START", "EXCLUDE_OBJECT_END", "EXCLUDE_OBJECT", "EXCLUDE_OBJECT_DEFINE"])?;
    super::modules(p).borrow_mut().x.excl = Some(ExcludeObject::new());
    load::on(p, "virtual_sdcard:reset_file", |h, _| {
        h.exclude_reset_file();
        Ok(())
    });
    Ok(Rc::new(c))
}

impl ExcludeObject {
    pub fn new() -> Rc<RefCell<ExcludeObject>> {
        Rc::new(RefCell::new(ExcludeObject {
            registered: false,
            last_position_extruded: [0.; 4],
            last_position_excluded: [0.; 4],
            offsets: None,
            max_position_extruded: 0.,
            max_position_excluded: 0.,
            extruder_adj: 0.,
            initial_extrusion_moves: 5,
            last_position: [0.; 4],
            objects: Vec::new(),
            excluded_objects: Vec::new(),
            current_object: None,
            in_excluded_region: false,
            was_excluded_at_start: false,
            next: None,
        }))
    }

    /// _reset_state()
    fn reset_state(&mut self) {
        self.objects.clear();
        self.excluded_objects.clear();
        self.current_object = None;
        self.in_excluded_region = false;
    }

    /// _get_extrusion_offsets()
    fn offsets(&mut self) -> &mut [f64; 4] {
        self.offsets.get_or_insert([0.; 4])
    }

    /// get_position()
    fn get_position(&mut self, th: &ToolHead) -> Vec<f64> {
        let pos = match self.next.clone() {
            Some(t) => t.get_position(th),
            None => th.get_position(),
        };
        let offset = *self.offsets();
        for i in 0..pos.len().min(4) {
            self.last_position[i] = pos[i] + offset[i];
        }
        self.last_position.to_vec()
    }

    /// _normal_move(newpos, speed) up to next_transform.move(tx_pos,
    /// speed): tx_pos
    fn normal_move(&mut self, newpos: &[f64]) -> Vec<f64> {
        let mut offset = *self.offsets();
        if self.initial_extrusion_moves > 0 && self.last_position[3] != newpos[3] {
            // Since the transform is not loaded until there is a request to
            // exclude an object, the transform needs to track a few
            // extrusions to get the state of the extruder
            self.initial_extrusion_moves -= 1;
        }
        self.last_position.copy_from_slice(&newpos[..4]);
        self.last_position_extruded = self.last_position;
        self.max_position_extruded = py::max2(self.max_position_extruded, newpos[3]);
        // The moves right after leaving an excluded object
        if (offset[0] != 0. || offset[1] != 0.)
            && (newpos[0] != self.last_position_excluded[0] || newpos[1] != self.last_position_excluded[1])
        {
            for (i, o) in offset.iter_mut().enumerate() {
                if i != 3 {
                    *o = 0.;
                }
            }
            offset[3] += self.extruder_adj;
            self.extruder_adj = 0.;
        }
        if offset[2] != 0. && newpos[2] != self.last_position_excluded[2] {
            offset[2] = 0.;
        }
        if self.extruder_adj != 0. && newpos[3] != self.last_position_excluded[3] {
            offset[3] += self.extruder_adj;
            self.extruder_adj = 0.;
        }
        *self.offsets() = offset;
        newpos.iter().enumerate().map(|(i, p)| p - offset[i]).collect()
    }

    /// _ignore_move(newpos, speed)
    fn ignore_move(&mut self, newpos: &[f64]) {
        let last_extruded = self.last_position_extruded;
        let last = self.last_position;
        let offset = self.offsets();
        for i in 0..4 {
            if i != 3 {
                offset[i] = newpos[i] - last_extruded[i];
            }
        }
        offset[3] = offset[3] + newpos[3] - last[3];
        self.last_position.copy_from_slice(&newpos[..4]);
        self.last_position_excluded = self.last_position;
        self.max_position_excluded = py::max2(self.max_position_excluded, newpos[3]);
    }

    /// _test_in_excluded_region()
    fn test_in_excluded_region(&self) -> bool {
        self.current_object.as_ref().is_some_and(|c| self.excluded_objects.contains(c))
            && self.initial_extrusion_moves == 0
    }

    /// move(newpos, speed) up to its next_transform.move: the position
    /// to move to (None: the move is ignored)
    fn move_(&mut self, newpos: &[f64]) -> Option<Vec<f64>> {
        if self.test_in_excluded_region() {
            if self.in_excluded_region {
                self.ignore_move(newpos);
            } else {
                // _move_into_excluded_region
                self.in_excluded_region = true;
                self.ignore_move(newpos);
            }
            None
        } else if self.in_excluded_region {
            // _move_from_excluded_region
            self.in_excluded_region = false;
            // compensate for retraction differences between the last
            // object printed and the excluded one
            self.extruder_adj = self.max_position_excluded
                - self.last_position_excluded[3]
                - (self.max_position_extruded - self.last_position_extruded[3]);
            Some(self.normal_move(newpos))
        } else {
            Some(self.normal_move(newpos))
        }
    }

    pub fn get_status(&self) -> PyVal {
        PyVal::dict(vec![
            ("objects", PyVal::List(self.objects.clone())),
            ("excluded_objects", PyVal::List(self.excluded_objects.iter().map(|s| PyVal::str(s)).collect())),
            ("current_object", PyVal::opt_str(&self.current_object)),
        ])
    }

    /// _add_object_definition(definition)
    fn add_object_definition(&mut self, def: PyVal) {
        self.objects.push(def);
        // sorted(..., key=lambda o: o["name"]) (stable)
        kiln_py::sort_by(&mut self.objects, |a, b| obj_name(a).cmp(&obj_name(b)));
    }
}

fn obj_name(o: &PyVal) -> String {
    if let PyVal::Dict(d) = o
        && let Some((_, PyVal::Str(n))) = d.iter().find(|(k, _)| matches!(k, PyVal::Str(s) if s == "name"))
    {
        return n.clone();
    }
    String::new()
}

/// The transform object on gcode_move
struct Transform(Rc<RefCell<ExcludeObject>>);

impl MoveTransform for Transform {
    // move(newpos, speed): the next transform's move with no borrow held
    fn move_to(&self, h: &mut dyn ThHost, newpos: &[f64], speed: f64) -> Result<(), CommandError> {
        let pos = self.0.borrow_mut().move_(newpos);
        let next = self.0.borrow().next.clone();
        match (pos, next) {
            (Some(tx_pos), Some(t)) => t.move_to(h, &tx_pos, speed),
            (Some(tx_pos), None) => kiln_motion::toolhead::move_to(h, &tx_pos, speed),
            (None, _) => Ok(()),
        }
    }
    fn get_position(&self, th: &ToolHead) -> Vec<f64> {
        self.0.borrow_mut().get_position(th)
    }
}

impl Host {
    fn excl(&self) -> Rc<RefCell<ExcludeObject>> {
        self.excl.clone().unwrap()
    }

    /// _register_transform()
    fn register_transform(&mut self) {
        let eo = self.excl();
        if eo.borrow().registered {
            return;
        }
        if self.tuning_tower_active() {
            log::info("The ExcludeObject move transform is not being loaded due to Tuning tower being Active");
            return;
        }
        let prev = self.mh.gm.set_move_transform(Some(Rc::new(Transform(eo.clone()))));
        {
            let mut e = eo.borrow_mut();
            e.next = prev;
            e.registered = true;
            e.offsets = None;
            e.max_position_extruded = 0.;
            e.max_position_excluded = 0.;
            e.extruder_adj = 0.;
            e.initial_extrusion_moves = 5;
            e.last_position = [0.; 4];
            e.get_position(&self.mh.th);
            e.last_position_extruded = e.last_position;
            e.last_position_excluded = e.last_position;
        }
    }

    /// _unregister_transform()
    fn unregister_transform(&mut self) {
        let eo = self.excl();
        if !eo.borrow().registered {
            return;
        }
        if self.tuning_tower_active() {
            log::error("The Exclude Object move transform was not unregistered because it is not at the head of the transform chain.");
            return;
        }
        let next = eo.borrow_mut().next.take();
        self.mh.gm.set_move_transform(next);
        eo.borrow_mut().registered = false;
        self.mh.gm.reset_last_position(&self.mh.th);
    }

    /// _reset_file() (also virtual_sdcard:reset_file)
    pub fn exclude_reset_file(&mut self) {
        if self.excl.is_none() {
            return;
        }
        self.excl().borrow_mut().reset_state();
        self.unregister_transform();
    }

    /// _exclude_object(name)
    fn exclude_one(&mut self, name: &str) {
        self.register_transform();
        self.respond_info(&format!("Excluding object {}", name.to_uppercase()), true);
        let eo = self.excl();
        let mut e = eo.borrow_mut();
        if !e.excluded_objects.iter().any(|n| n == name) {
            e.excluded_objects.push(name.to_string());
            kiln_py::sort(&mut e.excluded_objects);
        }
    }

    /// _unexclude_object(name)
    fn unexclude_one(&mut self, name: &str) {
        self.respond_info(&format!("Unexcluding object {}", name.to_uppercase()), true);
        let eo = self.excl();
        let mut e = eo.borrow_mut();
        if let Some(i) = e.excluded_objects.iter().position(|n| n == name) {
            e.excluded_objects.remove(i);
            kiln_py::sort(&mut e.excluded_objects);
        }
    }

    /// cmd_EXCLUDE_OBJECT_START
    pub fn cmd_exclude_object_start(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let name = gcmd.get("NAME", None)?.unwrap().to_uppercase();
        let eo = self.excl();
        let mut e = eo.borrow_mut();
        if !e.objects.iter().any(|o| obj_name(o) == name) {
            e.add_object_definition(PyVal::dict(vec![("name", PyVal::str(&name))]));
        }
        e.current_object = Some(name);
        e.was_excluded_at_start = e.test_in_excluded_region();
        Ok(())
    }

    /// cmd_EXCLUDE_OBJECT_END
    pub fn cmd_exclude_object_end(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let eo = self.excl();
        let (cur, registered) = {
            let e = eo.borrow();
            (e.current_object.clone(), e.registered)
        };
        if cur.is_none() && registered {
            self.respond_info("EXCLUDE_OBJECT_END called, but no object is currently active", true);
            return Ok(());
        }
        if let Some(name) = gcmd.get_command_parameters().get("NAME").cloned()
            && Some(name.to_uppercase()) != cur
        {
            self.respond_info(
                &format!(
                    "EXCLUDE_OBJECT_END NAME={} does not match the current object NAME={}",
                    name.to_uppercase(),
                    cur.clone().unwrap_or_else(|| "None".into())
                ),
                true,
            );
        }
        eo.borrow_mut().current_object = None;
        Ok(())
    }

    /// cmd_EXCLUDE_OBJECT
    pub fn cmd_exclude_object(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let p = gcmd.get_command_parameters();
        let reset = p.get("RESET").cloned();
        let current = p.get("CURRENT").cloned();
        let name = p.get("NAME").cloned().unwrap_or_default().to_uppercase();
        if reset.as_deref().is_some_and(|s| !s.is_empty()) {
            if !name.is_empty() {
                self.unexclude_one(&name);
            } else {
                self.excl().borrow_mut().excluded_objects.clear();
            }
        } else if !name.is_empty() {
            if !self.excl().borrow().excluded_objects.contains(&name) {
                self.exclude_one(&name);
            }
        } else if current.as_deref().is_some_and(|s| !s.is_empty()) {
            let cur = self.excl().borrow().current_object.clone();
            match cur {
                // a falsy current object (None or '')
                Some(c) if !c.is_empty() => self.exclude_one(&c),
                _ => return Err(cerr("There is no current object to cancel")),
            }
        } else {
            // _list_excluded_objects
            let list = self.excl().borrow().excluded_objects.join(" ");
            self.respond_info(&format!("Excluded objects: {list}"), true);
        }
        Ok(())
    }

    /// cmd_EXCLUDE_OBJECT_DEFINE
    pub fn cmd_exclude_object_define(&mut self, gcmd: &mut GCodeCommand) -> CResult {
        let p = gcmd.get_command_parameters().clone();
        let reset = p.get("RESET").cloned();
        let name = p.get("NAME").cloned().unwrap_or_default().to_uppercase();
        if reset.as_deref().is_some_and(|s| !s.is_empty()) {
            self.exclude_reset_file();
        } else if !name.is_empty() {
            // parameters = gcmd.get_command_parameters().copy() (dict order)
            let mut params: Vec<(String, String)> =
                p.iter().filter(|(k, _)| *k != "NAME").map(|(k, v)| (k.clone(), v.clone())).collect();
            let take = |params: &mut Vec<(String, String)>, k: &str| -> Option<String> {
                let i = params.iter().position(|(kk, _)| kk == k)?;
                Some(params.remove(i).1)
            };
            let center = take(&mut params, "CENTER");
            let polygon = take(&mut params, "POLYGON");
            let mut obj: Vec<(PyVal, PyVal)> = vec![(PyVal::str("name"), PyVal::str(&name))];
            for (k, v) in params {
                obj.push((PyVal::Str(k), PyVal::Str(v)));
            }
            if let Some(c) = center {
                let v = pyval::json_loads(&format!("[{c}]")).map_err(|e| internal(format!("JSONDecodeError: {e}")))?;
                obj.push((PyVal::str("center"), v));
            }
            if let Some(pg) = polygon {
                let v = pyval::json_loads(&pg).map_err(|e| internal(format!("JSONDecodeError: {e}")))?;
                obj.push((PyVal::str("polygon"), v));
            }
            self.excl().borrow_mut().add_object_definition(PyVal::Dict(obj));
        } else {
            // _list_objects
            let objs = self.excl().borrow().objects.clone();
            let list = if p.contains_key("JSON") {
                pyval::json_dumps(&PyVal::List(objs)).map_err(internal)?
            } else {
                objs.iter().map(obj_name).collect::<Vec<_>>().join(" ")
            };
            self.respond_info(&format!("Known objects: {list}"), true);
        }
        Ok(())
    }
}
