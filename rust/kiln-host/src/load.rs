//! The config load through kiln-config's Printer: kiln-host's runtime
//! modules registered over the config shapes of the same name, the build
//! context they fill while klippy's `_read_config` runs (`Build`), and the
//! motion modules (mcu, stepper.py's steppers and enable lines, force_move,
//! manual_stepper, input_shaper, the toolhead with its
//! kinematics and extruder, gcode_move, stepper_enable).
//!
//! The pattern (docs/bleeding-edge.md, "Stage 4 P0"): a module's load
//! function calls the shape (its typed config reader), then builds its
//! runtime state into `Build` (reached once through `p.host`), names the
//! command handlers it implements (`p.gcode.set_handler`) and registers its
//! event handlers (`on`). After the load, Host takes the typed handles out
//! of Build; nothing at runtime looks objects up by name.

use std::any::Any;
use std::cell::{Cell, RefCell};
use std::rc::Rc;

use kiln_chelper::{StepperKinematics, SteppersyncMgr, TrapQ};
use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::core::{Mcu as McuConfig, McuPin};
use kiln_config::modules::motion::{self as smotion, PrinterExtruder, ToolHead as ToolHeadConfig, ToolheadStep};
use kiln_config::modules::motion_stepper::{self as sstepper, MotionObj, PrinterRail, StepperEnablePin};
use kiln_config::printer::{EventArg, Object, Printer};
use kiln_config::{Error, PyVal, Result};
use kiln_motion::host::MotionHost;
use kiln_proto::dict::MessageParser;
use kiln_serial::batch::StartArgs;
use kiln_serial::log;

use crate::endstop::{Endstop, McuEndstop, McuTrsync};
use crate::extras;
use crate::mcu::McuObject;
use crate::mcu_pins::McuDigitalOut;
use crate::printer::{ExtruderStepper, ForceMove, Gen, Host, InputShaper, ManualStepper};
use crate::shaper::AxisInputShaper;
use crate::stepper::{McuStepper, Rail};
use crate::world::*;

/// What the runtime modules build while the config loads (klippy's
/// objects as they are constructed); Host takes it over after the load.
pub struct Build {
    pub start_args: StartArgs,
    pub w: Rc<Guarded<Shared>>,
    /// the reactor (kiln-reactor; the Host is its root once it exists)
    pub reactor: HostReactor,
    /// MCU names in klippy's order ("mcu", then "mcu NAME" in file order)
    pub chips: Vec<String>,
    pub mcu_configs: Vec<Rc<McuConfig>>,
    /// MCU dictionaries (constants and tags before the boards connect)
    pub parsers: Vec<MessageParser>,
    /// per MCU: the ported objects' config callbacks in registration order
    pub gens: Vec<Vec<Gen>>,
    pub mh: Option<MotionHost>,
    /// trapqs of config sections' modules (force_move, manual_stepper),
    /// allocated before the toolhead's in motion_queuing's list
    pub pending_trapqs: Vec<Rc<TrapQ>>,
    /// steppers of kiln-config's MotionState built so far
    pub n_steppers: usize,
    /// entries of MotionState.mcu_objects built so far
    pub n_objects: usize,
    /// endstop config object -> index in x.pkg_m1.endstops
    pub endstop_objs: Vec<(Object, usize)>,
    /// StepperEnablePin object -> enable_pins index (a shared line)
    pub enable_objs: Vec<(*const (), Option<usize>)>,
    pub rails: Vec<Rail>,
    pub manual: Vec<ManualStepper>,
    pub force_move: Option<ForceMove>,
    pub extruder: Option<ExtruderStepper>,
    /// stage 15: [extruder_stepper NAME]
    pub extruder_steppers: Vec<ExtruderStepper>,
    pub shaper: Option<InputShaper>,
    pub x: extras::Modules,
    /// what kiln-host does not port in this config: reported after the
    /// load, so klippy's own config errors come first
    pub limits: Vec<String>,
    /// live mode (package L): the boards on their ports
    pub live: Option<crate::printer::LiveStart>,
}

/// The build context of a printer being loaded
#[optimize(size)]
pub fn build(p: &Printer) -> Rc<RefCell<Build>> {
    let h = p.host.clone().expect("kiln-host: no build context");
    h.downcast::<RefCell<Build>>().unwrap_or_else(|_| panic!("kiln-host: the printer's host is not kiln-host's"))
}

/// The Host of a runtime event's context
#[optimize(size)]
pub fn host_of(cx: &mut dyn Any) -> &mut Host {
    cx.downcast_mut::<Host>().expect("kiln-host: a runtime event sent without the host")
}

/// A kiln-host limit met while loading (not klippy's error): exit 3
#[optimize(size)]
pub fn not_ported(msg: impl Into<String>) -> Error {
    Error { kind: kiln_config::ErrorKind::NotPorted, msg: format!("kiln-host: {} {}", msg.into(), kiln_config::error::NOT_PORTED) }
}

/// printer.register_event_handler(event, f) for a runtime handler
#[optimize(size)]
pub fn on(p: &mut Printer, event: &str, f: fn(&mut Host, &[EventArg]) -> Result<()>) {
    p.register_ctx_event_handler(event, Rc::new(move |cx, args| f(host_of(cx), args).map(|_| None)));
}

/// The same with a closure (a handler that keeps an index or a name)
#[optimize(size)]
pub fn on_with(p: &mut Printer, event: &str, f: impl Fn(&mut Host, &[EventArg]) -> Result<()> + 'static) {
    p.register_ctx_event_handler(event, Rc::new(move |cx, args| f(host_of(cx), args).map(|_| None)));
}

/// `mcu.register_config_callback(obj._build_config)`: an MCU object of a
/// ported module (mcu_pins.rs, or the module's own) as a config callback
/// of MCU `mcu_index` (`mcu_index(p, name)`), where the Python constructs
/// it (setup_pin, the object's __init__): the callbacks' order is
/// klippy's. Config time only (inside a module's load_config).
#[optimize(size)]
pub fn register_gen(p: &Printer, mcu_index: usize, obj: Rc<dyn McuObject>) {
    build(p).borrow_mut().register_gen(mcu_index, obj);
}

/// The number of config callbacks on each MCU so far: a mark for
/// `register_gen_at`
#[optimize(size)]
pub fn gen_marks(p: &Printer) -> Vec<usize> {
    build(p).borrow().gens.iter().map(|g| g.len()).collect()
}

/// `register_gen` at a mark taken earlier: an object klippy constructed
/// before the ones a shape's later setup_pin made (temperature_fan's Fan
/// before its sensor's MCU_adc); the mark moves past it
#[optimize(size)]
pub fn register_gen_at(p: &Printer, mcu_index: usize, marks: &mut [usize], obj: Rc<dyn McuObject>) {
    let b = build(p);
    let mut b = b.borrow_mut();
    let at = marks[mcu_index].min(b.gens[mcu_index].len());
    b.gens[mcu_index].insert(at, Gen::Obj(obj));
    marks[mcu_index] = at + 1;
}

/// The index of an MCU by name ("mcu", "eboard", ...; McuPin.mcu)
#[optimize(size)]
pub fn mcu_index(p: &Printer, name: &str) -> Result<usize> {
    build(p).borrow().chip(name)
}

/// set_handler for commands the port implements under their own name
#[optimize(size)]
pub fn ported(p: &mut Printer, cmds: &[&'static str]) -> Result<()> {
    for c in cmds {
        p.gcode.set_handler(c, Cmd::Ported(c))?;
    }
    Ok(())
}

/// A command error from a runtime handler as klippy's exception
#[optimize(size)]
pub fn cmd_err(e: kiln_motion::CommandError) -> Error {
    if crate::gcode::is_internal(&e) {
        return Error::internal("Exception", e.0.trim_start_matches(crate::gcode::INTERNAL).to_string());
    }
    Error::command(e.0)
}

impl Build {
    #[optimize(size)]
    pub fn new(start_args: StartArgs, reactor: HostReactor) -> Build {
        let mgr: &'static SteppersyncMgr = Box::leak(Box::new(SteppersyncMgr::new()));
        let w = Rc::new(Guarded::new(Shared {
            mgr,
            mcus: Vec::new(),
            steppers: Vec::new(),
            enable_lines: Vec::new(),
            enable_pins: Vec::new(),
            active_cbs: Vec::new(),
            trapqs: Vec::new(),
            pa_cbs: Default::default(),
            next_cb_id: 1,
            shutdown_msg: None,
            sync_print_time: Vec::new(),
        }));
        Build {
            start_args,
            w,
            reactor,
            chips: Vec::new(),
            mcu_configs: Vec::new(),
            parsers: Vec::new(),
            gens: Vec::new(),
            mh: None,
            pending_trapqs: Vec::new(),
            n_steppers: 0,
            n_objects: 0,
            endstop_objs: Vec::new(),
            enable_objs: Vec::new(),
            rails: Vec::new(),
            manual: Vec::new(),
            force_move: None,
            extruder: None,
            extruder_steppers: Vec::new(),
            shaper: None,
            x: extras::Modules::default(),
            limits: Vec::new(),
            live: None,
        }
    }

    /// The index of an MCU by its name (klippy's MCU order)
    #[optimize(size)]
    pub fn chip(&self, name: &str) -> Result<usize> {
        self.chips.iter().position(|c| c == name).ok_or_else(|| not_ported(format!("pin chip '{name}' is not an MCU")))
    }

    /// mcu.register_config_callback(obj._build_config) on MCU `mcu`
    #[optimize(size)]
    pub fn register_gen(&mut self, mcu: usize, obj: Rc<dyn McuObject>) {
        self.gens[mcu].push(Gen::Obj(obj));
    }

    /// Runtime objects for every MCU object the shapes made since the last
    /// call, in creation order (kiln-config's MotionState log): steppers
    /// (stepper.py MCU_stepper.__init__'s syncemitter, PrinterStepper's
    /// stepper_enable and force_move registration), rail endstops
    /// (MCU_endstop with its first MCU_trsync) and the trsyncs
    /// TriggerDispatch.add_stepper adds on other MCUs.
    #[optimize(size)]
    pub fn sync_steppers(&mut self, p: &mut Printer) -> Result<()> {
        let st = sstepper::state(p);
        let all = st.borrow().mcu_objects.clone();
        while self.n_objects < all.len() {
            let o = all[self.n_objects].clone();
            self.n_objects += 1;
            match o {
                MotionObj::Stepper(i) => {
                    let (s, enable) = st.borrow().steppers[i].clone();
                    assert_eq!(i, self.n_steppers, "steppers in creation order");
                    self.n_steppers += 1;
                    self.add_stepper(p, &s, &enable)?;
                }
                MotionObj::Endstop(obj, name) => self.add_endstop(p, &obj, name.as_deref())?,
                MotionObj::Trsync(obj, mcu) => self.add_trsync(p, &obj, &mcu)?,
            }
        }
        self.endstop_steppers(p);
        Ok(())
    }

    /// pins.setup_pin('endstop') on an MCU: MCU_endstop.__init__ (its
    /// TriggerDispatch's MCU_trsync), and query_endstops.register_endstop
    /// when it has a name
    #[optimize(size)]
    fn add_endstop(&mut self, p: &mut Printer, obj: &Object, name: Option<&str>) -> Result<()> {
        let e = self.x.pkg_m1.endstops.len();
        match obj.downcast_ref::<McuPin>() {
            Some(pin) => {
                let mcu = self.chip(&pin.mcu)?;
                let es = Rc::new(McuEndstop::new(mcu, &pin.pin, pin.pullup, pin.invert != 0));
                let first = es.dispatch.trsyncs.borrow()[0].clone();
                self.register_gen(mcu, es.clone());
                self.register_gen(mcu, first.clone());
                trsync_shutdown_handler(p, first);
                self.x.pkg_m1.endstops.push(Endstop::Mcu(es));
            }
            None if obj.downcast_ref::<kiln_config::modules::motion::VirtualEndstop>().is_some_and(|v| {
                v.inner.as_ref().is_some_and(|i| i.downcast_ref::<kiln_config::modules::probe::HomingViaProbe>().is_some())
            }) =>
            {
                self.x.pkg_m1.endstops.push(Endstop::Probe)
            }
            None => self.x.pkg_m1.endstops.push(Endstop::Other(format!("the endstop of {} (not an MCU pin)", name.unwrap_or("?")))),
        }
        self.endstop_objs.push((obj.clone(), e));
        if let (Some(n), Some(qe)) = (name, self.x.pkg_m1.query_endstops.as_mut()) {
            // query_endstops.register_endstop(mcu_endstop, name)
            qe.endstops.push((e, n.to_string()));
        }
        Ok(())
    }

    /// TriggerDispatch.add_stepper's new MCU_trsync on another MCU
    #[optimize(size)]
    fn add_trsync(&mut self, p: &mut Printer, obj: &Object, mcu_name: &str) -> Result<()> {
        let e = self.endstop_index(obj)?;
        let mcu = self.chip(mcu_name)?;
        let Endstop::Mcu(es) = &self.x.pkg_m1.endstops[e] else { return Err(not_ported("a trsync of a non-MCU endstop")) };
        let t = es.dispatch.new_trsync(mcu);
        self.register_gen(mcu, t.clone());
        trsync_shutdown_handler(p, t);
        Ok(())
    }

    /// The index in pkg_m1.endstops of an endstop config object
    #[optimize(size)]
    pub fn endstop_index(&self, obj: &Object) -> Result<usize> {
        self.endstop_objs
            .iter()
            .find(|(o, _)| Rc::ptr_eq(o, obj))
            .map(|(_, e)| *e)
            .ok_or_else(|| not_ported("an endstop not built"))
    }

    /// The trsyncs' steppers (TriggerDispatch.add_stepper, kiln-config's
    /// record) built so far (a stepper is logged before it is added)
    #[optimize(size)]
    fn endstop_steppers(&mut self, p: &Printer) {
        let st = sstepper::state(p);
        for (obj, e) in &self.endstop_objs {
            let Endstop::Mcu(es) = &self.x.pkg_m1.endstops[*e] else { continue };
            for (mcu_name, names) in st.borrow().trsyncs_of(obj) {
                let Some(mcu) = self.chips.iter().position(|c| *c == mcu_name) else { continue };
                for n in names {
                    if let Some(s) = self.w.borrow().stepper_by_name(&n) {
                        es.dispatch.add_stepper(mcu, s);
                    }
                }
            }
        }
    }

    /// A rail's runtime part (GenericPrinterRail)
    #[optimize(size)]
    fn rail(&self, rc: &PrinterRail) -> Result<Rail> {
        let mut steppers = Vec::new();
        for s in &rc.steppers {
            steppers.push(self.stepper_index(&s.name)?);
        }
        let mut endstops = Vec::new();
        for (o, n) in &rc.endstops {
            endstops.push((self.endstop_index(o)?, n.clone()));
        }
        let (position_min, position_max) = rc.get_range();
        Ok(Rail {
            name: rc.name.clone(),
            steppers,
            position_min,
            position_max,
            position_endstop: rc.position_endstop,
            endstops,
            homing_speed: rc.homing_speed,
            second_homing_speed: rc.second_homing_speed,
            homing_retract_speed: rc.homing_retract_speed,
            homing_retract_dist: rc.homing_retract_dist,
            homing_positive_dir: rc.homing_positive_dir,
        })
    }

    #[optimize(size)]
    fn add_stepper(&mut self, p: &mut Printer, sc: &sstepper::McuStepper, enable: &Object) -> Result<()> {
        let mcu = self.chip(&sc.mcu)?;
        let idx;
        {
            let mut w = self.w.borrow_mut();
            let mgr = w.mgr;
            // motion_queuing.allocate_syncemitter(mcu, name)
            if w.mcus[mcu].ss.is_none() {
                w.mcus[mcu].ss = Some(mgr.alloc_steppersync());
            }
            let ss = w.mcus[mcu].ss.unwrap();
            let sname = sc.name.split_whitespace().last().unwrap_or("").to_string();
            let se = ss.alloc_syncemitter(&sname, true).ok_or_else(|| not_ported("steppersync_alloc_syncemitter failed"))?;
            let stepq = se.stepcompress().ok_or_else(|| not_ported("no stepcompress"))?;
            stepq.set_invert_sdir(sc.invert_dir != 0);
            idx = w.steppers.len();
            w.steppers.push(McuStepper {
                name: sc.name.clone(),
                mcu,
                oid: None,
                rotation_dist: sc.rotation_dist,
                steps_per_rotation: sc.steps_per_rotation,
                step_pulse_duration: sc.step_pulse_duration,
                units_in_radians: sc.units_in_radians,
                step_dist: sc.rotation_dist / sc.steps_per_rotation,
                step_pin: sc.step_pin.clone(),
                invert_step: sc.invert_step != 0,
                dir_pin: sc.dir_pin.clone(),
                invert_dir: sc.invert_dir != 0,
                orig_invert_dir: sc.invert_dir != 0,
                step_both_edge: false,
                req_step_both_edge: false,
                mcu_position_offset: 0.,
                se,
                sc: stepq,
                sk: None,
                trapq: None,
                has_tmc: false,
            });
        }
        self.register_gen(mcu, Rc::new(StepperGen { w: self.w.clone(), stepper: idx }));
        // ---- M ----
        // MCU_stepper.__init__: register_event_handler('klippy:connect',
        // self._query_mcu_position) (live mode only does a query)
        on_with(p, "klippy:connect", move |h, _| {
            h.stepper_query_mcu_position(idx).map_err(|e| kiln_config::Error::internal("gcode.CommandError", e))
        });
        if idx == 0 {
            // the first PrinterStepper loads motion_report (its
            // klippy:connect handler after that stepper's)
            on(p, "klippy:connect", |h, _| {
                h.motion_report_connect();
                Ok(())
            });
        }
        // ---- M end ----
        // stepper_enable.setup_enable_pin: one EnablePin per StepperEnablePin
        let key = Rc::as_ptr(enable) as *const ();
        let pin = match self.enable_objs.iter().find(|(k, _)| *k == key) {
            Some((_, pin)) => {
                if let Some(pi) = *pin {
                    self.w.borrow_mut().enable_pins[pi].is_dedicated = false;
                }
                *pin
            }
            None => {
                let sep = enable.downcast_ref::<StepperEnablePin>().ok_or_else(|| not_ported("enable pin object"))?;
                let pin = match &sep.mcu_enable {
                    None => None,
                    Some(o) => {
                        let mp = o.downcast_ref::<McuPin>().ok_or_else(|| not_ported("an enable pin that is not an MCU pin"))?;
                        let pmcu = self.chip(&mp.mcu)?;
                        // ppins.setup_pin('digital_out', ...); setup_max_duration(0.)
                        let out = McuDigitalOut::new(pmcu, &mp.pin, mp.invert != 0);
                        out.setup_max_duration(0.);
                        let mut w = self.w.borrow_mut();
                        let pi = w.enable_pins.len();
                        w.enable_pins.push(EnablePin { out: out.clone(), enable_count: 0, is_dedicated: true });
                        drop(w);
                        self.register_gen(pmcu, out);
                        Some(pi)
                    }
                };
                self.enable_objs.push((key, pin));
                pin
            }
        };
        {
            let mut w = self.w.borrow_mut();
            w.enable_lines.push(EnableLine { stepper: idx, pin, is_enabled: false });
            w.add_active_callback(idx);
        }
        let value = PyVal::Str(sc.name.clone());
        p.gcode.set_mux_handler("SET_STEPPER_ENABLE", &value, Cmd::Ported("SET_STEPPER_ENABLE"))?;
        if let Some(fm) = self.force_move.as_mut() {
            fm.steppers.push(idx);
            // force_move.register_stepper: STEPPER_BUZZ always
            p.gcode.set_mux_handler("STEPPER_BUZZ", &value, Cmd::Ported("STEPPER_BUZZ"))?;
            if fm.enabled {
                p.gcode.set_mux_handler("FORCE_MOVE", &value, Cmd::Ported("FORCE_MOVE"))?;
            }
        }
        Ok(())
    }

    #[optimize(size)]
    pub(crate) fn stepper_index(&self, name: &str) -> Result<usize> {
        self.w.borrow().stepper_by_name(name).ok_or_else(|| not_ported(format!("stepper {name} not built")))
    }

    /// The toolhead (kiln-motion's planner, its Config filled from the
    /// typed values), the trapqs in motion_queuing's order, the
    /// kinematics' steppers and the extruder stepper.
    #[optimize(size)]
    fn build_motion(&mut self, p: &mut Printer) -> Result<()> {
        let th = p.lookup::<ToolHeadConfig>("toolhead")?;
        if th.kin_name != "corexy" && th.kin_name != "cartesian" {
            self.limits.push(format!("kinematics '{}' (corexy and cartesian only)", th.kin_name));
            return Ok(());
        }
        if p.has_object("extruder1") {
            self.limits.push("more than one extruder".into());
            return Ok(());
        }
        let ext = if p.has_object("extruder") { Some(p.lookup::<PrinterExtruder>("extruder")?) } else { None };
        let cfg = motion_config(&th, ext.as_deref());
        let w = self.w.clone();
        let reactor = self.reactor.clone();
        let mut mh = MotionHost::from_config(
            &cfg,
            Box::new(PlannerReactor { reactor: reactor.clone(), priming: None }),
            // ---- L ----
            match self.x.pkg_l.live.as_ref() {
                Some(l) => Box::new(crate::live::LiveClock { mcu: l.mcus[0].mcu.clone() }) as Box<dyn kiln_motion::reactor::McuClock>,
                None => Box::new(BatchClock),
            },
            // ---- L end ----
            Box::new(ChelperSink { w: w.clone() }),
            Box::new(HostObserver { w: w.clone() }),
            Box::new(|m: &str| log::info(m)),
        )
        .map_err(|e| Error::config(e.0))?;
        // motion_queuing.py: reactor.register_timer(flush_handler) at
        // config load, before any other timer kiln-host has; the
        // toolhead keeps its waketime (every write an update_timer)
        let flush_name = if mh.th.mcu.is_fileoutput() { "_flush_handler_debug" } else { "_flush_handler" };
        reactor.register_timer_cell(
            flush_name,
            Rc::new(|h: &mut Host, eventtime| h.mh.th.flush_timer_event(eventtime)),
            mh.th.mq.flush_timer.0.clone(),
        );
        // the modules' trapqs come first in motion_queuing's list
        for (k, tq) in self.pending_trapqs.drain(..).enumerate() {
            let id = mh.th.mq.allocate_trapq_at(k);
            let mut ww = w.borrow_mut();
            assert_eq!(id.0, ww.trapqs.len(), "trapq ids in allocation order");
            ww.trapqs.push(tq);
        }
        // motion_queuing.register_flush_callback(stepper._check_active), all
        // of them behind the toolhead's own
        {
            let (w2, r2) = (w.clone(), reactor.clone());
            mh.th.flush_callbacks.push(Box::new(move |_flush_time, step_gen_time| {
                w2.borrow_mut().check_active_all(step_gen_time, &r2);
            }));
        }
        // corexy.py / cartesian.py (v0.14): the rails' steppers' itersolve,
        // cartesian_stepper_alloc by coefficients, then the toolhead's trapq
        // on each
        for rc in &th.kin.rails {
            let rail = self.rail(rc)?;
            self.rails.push(rail);
        }
        {
            let mut ww = w.borrow_mut();
            for (r, rail) in self.rails.iter().enumerate() {
                for &s in &rail.steppers {
                    let sk = match (th.kin_name.as_str(), r) {
                        ("corexy", 0) => StepperKinematics::cartesian([1., 1., 0.]),
                        ("corexy", 1) => StepperKinematics::cartesian([1., -1., 0.]),
                        (_, 2) => StepperKinematics::cartesian([0., 0., 1.]),
                        (_, 0) => StepperKinematics::cartesian([1., 0., 0.]),
                        _ => StepperKinematics::cartesian([0., 1., 0.]),
                    };
                    ww.steppers[s].setup_itersolve(sk);
                }
            }
            let tq = ww.trapqs[mh.th.trapq.0].clone();
            for rail in &self.rails {
                for &s in &rail.steppers {
                    ww.steppers[s].set_trapq(Some(tq.clone()));
                }
            }
        }
        // extruder.py ExtruderStepper (stepper, kinematics) and
        // PrinterExtruder's trapq
        if let Some(es) = ext.as_ref().and_then(|e| e.extruder_stepper.as_ref()) {
            let s = self.stepper_index(&es.stepper.name)?;
            let sk = StepperKinematics::extruder();
            let etq = mh.th.get_extruder().trapq().expect("extruder trapq");
            let mut ww = w.borrow_mut();
            ww.steppers[s].set_stepper_kinematics(sk.clone());
            let tq = ww.trapqs[etq.0].clone();
            ww.steppers[s].set_trapq(Some(tq));
            drop(ww);
            self.extruder = Some(ExtruderStepper {
                stepper: s,
                sk,
                pressure_advance: 0.,
                smooth_time: 0.,
                config_pa: es.pressure_advance,
                config_smooth_time: es.pressure_advance_smooth_time,
                motion_queue: None,
                name: es.name.clone(),
            });
            for v in [PyVal::None, PyVal::Str(es.name.clone())] {
                p.gcode.set_mux_handler("SET_PRESSURE_ADVANCE", &v, Cmd::Ported("SET_PRESSURE_ADVANCE"))?;
            }
            let v = PyVal::Str(es.name.clone());
            p.gcode.set_mux_handler("SET_EXTRUDER_ROTATION_DISTANCE", &v, Cmd::Ported("SET_EXTRUDER_ROTATION_DISTANCE"))?;
            p.gcode.set_mux_handler("SYNC_EXTRUDER_MOTION", &v, Cmd::Ported("SYNC_EXTRUDER_MOTION"))?;
            // PrinterExtruder's ACTIVATE_EXTRUDER (one extruder: always active)
            p.gcode.set_mux_handler("ACTIVATE_EXTRUDER", &v, Cmd::Ported("ACTIVATE_EXTRUDER"))?;
            // ExtruderStepper._handle_connect
            on(p, "klippy:connect", |h, _| {
                let es = h.extruder.as_ref().unwrap();
                let (pa, st) = (es.config_pa, es.config_smooth_time);
                h.set_pressure_advance(pa, st).map_err(cmd_err)
            });
        }
        self.mh = Some(mh);
        Ok(())
    }
}

/// MCU_trsync.__init__: register_event_handler("klippy:shutdown",
/// self._shutdown)
#[optimize(size)]
pub fn trsync_shutdown_handler(p: &mut Printer, t: Rc<McuTrsync>) {
    on_with(p, "klippy:shutdown", move |_, _| {
        t.shutdown();
        Ok(())
    });
}

/// kiln-motion's Config from the toolhead's and the extruder's typed
/// config: the values as Python's repr (they parse back to the same bits)
#[optimize(size)]
fn motion_config(th: &ToolHeadConfig, ext: Option<&PrinterExtruder>) -> kiln_motion::config::Config {
    let r = kiln_motion::py::repr;
    let mut c = kiln_motion::config::Config::default();
    c.set("printer", "kinematics", &th.kin_name);
    c.set("printer", "max_velocity", &r(th.max_velocity));
    c.set("printer", "max_accel", &r(th.max_accel));
    c.set("printer", "minimum_cruise_ratio", &r(th.min_cruise_ratio));
    c.set("printer", "square_corner_velocity", &r(th.square_corner_velocity));
    c.set("printer", "max_z_velocity", &r(th.kin.max_z_velocity));
    c.set("printer", "max_z_accel", &r(th.kin.max_z_accel));
    for (rail, n) in th.kin.rails.iter().zip(["stepper_x", "stepper_y", "stepper_z"]) {
        let (lo, hi) = rail.get_range();
        c.set(n, "position_min", &r(lo));
        c.set(n, "position_max", &r(hi));
    }
    if let Some(e) = ext {
        c.set("extruder", "nozzle_diameter", &r(e.nozzle_diameter));
        c.set("extruder", "filament_diameter", &r(e.filament_diameter));
        c.set("extruder", "max_extrude_cross_section", &r(e.max_cross_section));
        c.set("extruder", "max_extrude_only_velocity", &r(e.max_e_velocity));
        c.set("extruder", "max_extrude_only_accel", &r(e.max_e_accel));
        c.set("extruder", "max_extrude_only_distance", &r(e.max_e_dist));
        c.set("extruder", "instantaneous_corner_velocity", &r(e.instant_corner_v));
    }
    c
}

/// The MCUs: kiln-config's (mcu.add_printer_objects), then each one's
/// dictionary and clock, and their connect/shutdown/disconnect handlers
/// (mcu.py MCU._connect, _shutdown, _disconnect: one for all MCUs, as they
/// register one after the other).
#[optimize(size)]
pub fn mcu_add_printer_objects(p: &mut Printer, config: &ConfigWrapper) -> Result<()> {
    (p.registry.add_shape("mcu"))(p, config)?;
    // configfile's SAVE_CONFIG, registered before any section (pkg_m)
    crate::extras::pkg_m::mark_save_config(p)?;
    let b = build(p);
    let mut b = b.borrow_mut();
    // ---- L ----
    if let Some(live) = b.live.as_ref().map(|l| l.allow_device) {
        // live mode: the dictionaries come from the boards' identify
        let mut names = Vec::new();
        for (name, o) in p.lookup_objects(Some("mcu")) {
            let m = o.downcast::<McuConfig>().map_err(|_| not_ported(format!("MCU object '{name}'")))?;
            names.push((m.name.clone(), m.serialport.clone(), m.baud, m.restart_method.clone()));
            b.w.borrow_mut().mcus.push(McuRt { name: m.name.clone(), freq: 0., mcu: None, ss: None });
            b.chips.push(m.name.clone());
            b.mcu_configs.push(m);
            b.parsers.push(MessageParser::new(""));
            b.gens.push(Vec::new());
        }
        let l = crate::live::mcu::add_mcus(&b.reactor, &names, live);
        b.x.pkg_l.live = Some(l);
        drop(b);
        on(p, "klippy:mcu_identify", |h, _| crate::live::mcu::identify_all(h));
        on(p, "klippy:connect", |h, _| h.connect_mcus());
        on(p, "klippy:ready", |h, _| {
            crate::live::mcu::ready_all(h);
            Ok(())
        });
        on(p, "klippy:shutdown", |h, _| {
            crate::live::mcu::shutdown_all(h);
            Ok(())
        });
        // the MCUs after the first (the first's comes before error_mcu's,
        // as klippy registers them: error_mcu_load_config)
        on(p, "klippy:analyze_shutdown", |h, _| {
            let n = h.pkg_l.live.as_ref().map(|l| l.mcus.len()).unwrap_or(0);
            for i in 1..n {
                crate::live::mcu::analyze_shutdown(h, i);
            }
            Ok(())
        });
        on(p, "klippy:firmware_restart", |h, _| {
            crate::live::mcu::firmware_restart_all(h);
            Ok(())
        });
        on(p, "klippy:disconnect", |h, _| {
            crate::live::mcu::disconnect_all(h);
            Ok(())
        });
        return Ok(());
    }
    // ---- L end ----
    for (name, o) in p.lookup_objects(Some("mcu")) {
        let m = o.downcast::<McuConfig>().map_err(|_| not_ported(format!("MCU object '{name}'")))?;
        let (_, dict) = b.start_args.files(&m.name);
        let dict = dict.ok_or_else(|| not_ported(format!("No dictionary given for MCU '{}' (-d)", m.name)))?;
        let data = std::fs::read(&dict).map_err(|e| not_ported(format!("{dict}: {e}")))?;
        let mp = MessageParser::from_dict(&data).map_err(|e| not_ported(format!("{dict}: {}", e.0)))?;
        let freq = mp.get_constant_float("CLOCK_FREQ").map_err(|e| not_ported(e.0))?;
        b.w.borrow_mut().mcus.push(McuRt { name: m.name.clone(), freq, mcu: None, ss: None });
        b.chips.push(m.name.clone());
        b.mcu_configs.push(m);
        b.parsers.push(mp);
        b.gens.push(Vec::new());
    }
    drop(b);
    on(p, "klippy:connect", |h, _| h.connect_mcus());
    on(p, "klippy:shutdown", |h, _| {
        if let Some(b) = &h.batch {
            for m in &b.mcus {
                m.shutdown(false);
            }
        }
        Ok(())
    });
    on(p, "klippy:disconnect", |h, _| {
        if let Some(b) = h.batch.take() {
            b.finish();
        }
        Ok(())
    });
    Ok(())
}

// extras/error_mcu.py PrinterMCUError (its analyze_shutdown handler)
#[optimize(size)]
pub fn error_mcu_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = (p.registry.shape("error_mcu").load_config.unwrap())(p, config)?;
    // ---- L ----
    // live mode: the first MCU's _analyze_shutdown was registered before
    // this module loaded (MCU('mcu').__init__ loads error_mcu last)
    if build(p).borrow().live.is_some() {
        on(p, "klippy:analyze_shutdown", |h, _| {
            crate::live::mcu::analyze_shutdown(h, 0);
            Ok(())
        });
    }
    // ---- L end ----
    on(p, "klippy:analyze_shutdown", |h, args| {
        let msg = match args.first() {
            Some(EventArg::Val(PyVal::Str(m))) => m.clone(),
            _ => String::new(),
        };
        // ---- L ----
        // _check_mcu_shutdown (live: an MCU's shutdown with its details)
        if msg == "MCU shutdown"
            && let Some(EventArg::Obj(o)) = args.get(1)
            && let Ok(d) = o.clone().downcast::<kiln_serial::mcu::ShutdownDetails>()
        {
            let new = crate::live::check_mcu_shutdown(&d);
            h.printer.update_error_msg(&msg, &new);
            return Ok(());
        }
        // ---- L end ----
        // _handle_analyze_shutdown: not an "MCU shutdown" here
        let new = format!("{msg}{}", crate::gcode::MESSAGE_SHUTDOWN);
        h.printer.update_error_msg(&msg, &new);
        Ok(())
    });
    // ---- L ----
    // _handle_notify_mcu_error (live mode's connect errors)
    on(p, "klippy:notify_mcu_error", |h, args| {
        let s = |i: usize| match args.get(i) {
            Some(EventArg::Val(PyVal::Str(m))) => m.clone(),
            _ => String::new(),
        };
        let (msg, error) = (s(0), s(1));
        if let Some(new) = crate::live::notify_mcu_error(h, &msg, &error) {
            h.printer.update_error_msg(&msg, &new);
        }
        Ok(())
    });
    // ---- L end ----
    Ok(o)
}

// stepper_enable.PrinterStepperEnable.__init__
#[optimize(size)]
pub fn stepper_enable_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = (p.registry.shape("stepper_enable").load_config.unwrap())(p, config)?;
    ported(p, &["M18", "M84"])?;
    // _handle_request_restart
    on(p, "gcode:request_restart", |h, _| h.motor_off().map_err(cmd_err));
    Ok(o)
}

// force_move.ForceMove.__init__
#[optimize(size)]
pub fn force_move_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let fm = smotion::force_move_config(p, config)?;
    if fm.enable_force_move {
        ported(p, &["SET_KINEMATIC_POSITION"])?;
    }
    let b = build(p);
    let mut b = b.borrow_mut();
    // motion_queuing.allocate_trapq(); cartesian_stepper_alloc(1., 0., 0.)
    let trapq = TrapQ::new();
    b.pending_trapqs.push(trapq.clone());
    let sk = StepperKinematics::cartesian([1., 0., 0.]);
    b.force_move = Some(ForceMove { enabled: fm.enable_force_move, trapq, sk, steppers: Vec::new() });
    Ok(Rc::new(fm))
}

// input_shaper.InputShaper.__init__ (the steppers at klippy:connect)
#[optimize(size)]
pub fn input_shaper_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let is = smotion::input_shaper_config(p, config)?;
    let mut shapers = Vec::new();
    for sp in &is.shapers {
        let axis = sp.axis.chars().next().unwrap_or('x');
        let s = AxisInputShaper::from_values(axis, &sp.shaper_type, sp.damping_ratio, sp.shaper_freq).map_err(Error::config)?;
        shapers.push(s);
    }
    ported(p, &["SET_INPUT_SHAPER"])?;
    build(p).borrow_mut().shaper = Some(InputShaper { shapers, is_sks: Vec::new(), orig_sks: Vec::new() });
    // connect: _update_input_shaping(error=self.printer.config_error)
    on(p, "klippy:connect", |h, _| h.update_input_shaping().map_err(|e| Error::config(e.0)));
    Ok(Rc::new(is))
}

// gcode_move.GCodeMove.__init__: its commands and event handlers
#[optimize(size)]
pub fn gcode_move_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = (p.registry.shape("gcode_move").load_config.unwrap())(p, config)?;
    ported(
        p,
        &[
            "G1", "G20", "G21", "M82", "M83", "G90", "G91", "G92", "M220", "M221", "SET_GCODE_OFFSET", "SAVE_GCODE_STATE",
            "RESTORE_GCODE_STATE", "G0", "M114", "GET_POSITION",
        ],
    )?;
    on(p, "klippy:ready", |h, _| {
        h.mh.gm.handle_ready(&h.mh.th);
        Ok(())
    });
    on(p, "klippy:shutdown", |h, _| {
        h.mh.gm.is_printer_ready = false;
        Ok(())
    });
    on(p, "klippy:analyze_shutdown", |h, _| {
        h.log_gcode_state();
        Ok(())
    });
    on(p, "toolhead:set_position", |h, _| {
        h.mh.gm.reset_last_position(&h.mh.th);
        Ok(())
    });
    on(p, "gcode:command_error", |h, _| {
        h.mh.gm.reset_last_position(&h.mh.th);
        Ok(())
    });
    // _handle_homing_home_axes(homing_state)
    on(p, "homing:home_axes", |h, args| {
        h.mh.gm.reset_last_position(&h.mh.th);
        if let Some(EventArg::Val(PyVal::List(axes))) = args.first() {
            for a in axes {
                if let PyVal::Int(a) = a {
                    let a = *a as usize;
                    h.mh.gm.base_position[a] = h.mh.gm.homing_position[a];
                }
            }
        }
        Ok(())
    });
    Ok(o)
}

// toolhead.add_printer_objects: the toolhead's runtime after its config
// (kinematics steppers), the extruders, then the modules it loads
#[optimize(size)]
pub fn toolhead_add_printer_objects(p: &mut Printer, config: &ConfigWrapper) -> Result<()> {
    let b = build(p);
    smotion::toolhead_add_steps(p, config, &mut |p, step| {
        let mut b = b.borrow_mut();
        b.sync_steppers(p)?;
        match step {
            ToolheadStep::ToolHead => {
                // ToolHeadCommandHelper, ToolHead's shutdown handler
                ported(p, &["G4", "M400", "SET_VELOCITY_LIMIT", "M204"])?;
                on(p, "klippy:shutdown", |h, _| {
                    h.mh.th.handle_shutdown();
                    Ok(())
                });
                Ok(())
            }
            ToolheadStep::Extruders => b.build_motion(p),
        }
    })
}

// extras/garbage_collection.py (its analyze_shutdown log)
/// motion_queuing.load_config: the shape; klippy registers the flush
/// timer here, kiln-host when it builds the toolhead (the live replay
/// numbers it from here: live::replay::note_motion_queuing)
#[optimize(size)]
pub fn motion_queuing_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = (p.registry.shape("motion_queuing").load_config.unwrap())(p, config)?;
    crate::live::replay::note_motion_queuing(p);
    Ok(o)
}

#[optimize(size)]
pub fn garbage_collection_load_config(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let o = (p.registry.shape("garbage_collection").load_config.unwrap())(p, config)?;
    on(p, "klippy:analyze_shutdown", |_, _| {
        log::info("Reactor garbage collection: [0.0, 0.0, 0.0]");
        Ok(())
    });
    // ---- L ----
    // live mode: _handle_ready (Python's gc, a debug line here),
    // _handle_ready_latency (the reactor's latency warnings) and
    // _handle_disconnect
    if build(p).borrow().live.is_some() {
        on(p, "klippy:ready", |_, _| {
            log::debug("Running full garbage collection and freezing");
            Ok(())
        });
        on(p, "klippy:disconnect", |_, _| {
            log::debug("Unfreezing garbage collection");
            Ok(())
        });
        on(p, "klippy:ready", |h, _| {
            h.reactor.register_callback("set_latency_notifier", |h: &mut Host, _| crate::live::set_latency_notifier(h), kiln_reactor::NOW);
            Ok(())
        });
    }
    // ---- L end ----
    Ok(o)
}

/// idle_timeout's "Printing" start, shared with its sync_print_time
/// handler (sent from inside the planner, without a context)
pub type IdleSince = Rc<Cell<Option<f64>>>;
