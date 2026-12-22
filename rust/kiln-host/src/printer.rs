//! The printer in batch mode: klippy.py's startup through kiln-config's
//! Printer (`_read_config` with kiln-host's runtime modules over the config
//! shapes, load.rs; klippy:mcu_identify and klippy:connect; klippy:ready),
//! the G-code commands of the ported motion modules, and the G-code input
//! on the reactor (kiln-reactor: reactor.py with real greenlets; the Host
//! is its root, every pause takes it).
//!
//! Ported here (each function names its Python):
//! - klippy.py `_connect` (the error paths, the ready handlers), `run`'s
//!   klippy:disconnect
//! - stepper_enable.py (enable pins, M18/M84, SET_STEPPER_ENABLE,
//!   set_motors_enable, motor_off), force_move.py (FORCE_MOVE,
//!   SET_KINEMATIC_POSITION, manual_move), manual_stepper.py's dispatch
//!   (the module is extras/manual_stepper.rs since stage 7 K0),
//!   input_shaper.py (connect, SET_INPUT_SHAPER), extruder.py's
//!   ExtruderStepper (SET_PRESSURE_ADVANCE, the connect-time PA), tmc.py's
//!   hooks on the stepper (default pulse duration, the enable callback)
//! - mcu.py MCUConfigHelper._connect for the ported objects (mcu.rs)
//! - gcode.py GCodeIO: `_process_data` (the input fd's handler: 4096-byte
//!   reads, batches under the G-code mutex, the 20-line stop, M112 spotted
//!   at read time) and the batch-mode exit (`_do_debuginput_exit`)
//!
//! The G-code layer is gcode.rs, the stage 3 modules extras/.

use std::cell::RefCell;
use std::rc::Rc;

use kiln_chelper::{StepperKinematics, TrapQ};
use kiln_config::printer::{EventArg, Printer};
use kiln_motion::gcode::{Check, GCodeCommand, Num};
use kiln_motion::gcode_move::{self, GCodeMove, MotionRoot};
use kiln_motion::host::MotionHost;
use kiln_motion::toolhead::{self, ThHost, ToolHead};
use kiln_motion::py;
use kiln_motion::CommandError;
use kiln_proto::dict::MessageParser;
use kiln_serial::batch::{BatchHost, StartArgs};
use kiln_serial::log;

use crate::extras;
use crate::gcode::GCodeDispatch;
use crate::load::Build;
use crate::mcu::{self, BuildCtx, McuObject};
use crate::shaper::AxisInputShaper;
use crate::stepper::{self, Rail};
use crate::world::*;

pub use crate::extras::manual_stepper::ManualStepper;

type CResult = Result<(), CommandError>;

fn cerr(msg: impl Into<String>) -> CommandError {
    CommandError(msg.into())
}

/// force_move.BUZZ_DISTANCE, BUZZ_VELOCITY (BUZZ_DISTANCE / .250)
const BUZZ_DISTANCE: f64 = 1.;
const BUZZ_VELOCITY: f64 = BUZZ_DISTANCE / 0.250;
/// force_move.BUZZ_RADIANS_DISTANCE (math.radians(1.)), its velocity
const BUZZ_RADIANS_DISTANCE: f64 = 1.0f64 * (std::f64::consts::PI / 180.0);
const BUZZ_RADIANS_VELOCITY: f64 = BUZZ_RADIANS_DISTANCE / 0.250;

/// force_move.py `ForceMove`
pub struct ForceMove {
    pub enabled: bool,
    pub trapq: Rc<TrapQ>,
    pub sk: Rc<StepperKinematics>,
    /// register_stepper order
    pub steppers: Vec<usize>,
}

/// Which ExtruderStepper: the extruder's or an [extruder_stepper NAME]'s
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EsKey {
    Main,
    Extra(usize),
}

/// extruder.py `ExtruderStepper`
pub struct ExtruderStepper {
    pub stepper: usize,
    pub sk: Rc<StepperKinematics>,
    pub pressure_advance: f64,
    pub smooth_time: f64,
    pub config_pa: f64,
    pub config_smooth_time: f64,
    /// motion_queue: the extruder it is synced to by SYNC_EXTRUDER_MOTION
    /// (None: its own trapq, set at load)
    pub motion_queue: Option<String>,
    /// the extruder's name (config section)
    pub name: String,
}

/// input_shaper.py `InputShaper`
pub struct InputShaper {
    pub shapers: Vec<AxisInputShaper>,
    pub is_sks: Vec<Rc<StepperKinematics>>,
    pub orig_sks: Vec<Rc<StepperKinematics>>,
}


pub struct Host {
    /// klippy.py's Printer: objects, events, state, the G-code registry
    pub printer: Printer,
    /// gcode.py GCodeDispatch's runtime part
    pub gcode: GCodeDispatch,
    /// GCodeIO.is_printer_ready
    pub gcode_io_ready: bool,
    /// the value a mux command matched (the handler's key)
    pub mux_value: Option<String>,
    // the stage 3 G-code modules (extras/)
    pub arcs: Option<extras::gcode_arcs::ArcSupport>,
    pub fwr: Option<extras::firmware_retraction::FirmwareRetraction>,
    pub excl: Option<Rc<RefCell<extras::exclude_object::ExcludeObject>>>,
    pub tower: Option<Rc<RefCell<extras::tuning_tower::TuningTower>>>,
    pub opt: extras::optional::State,
    pub vsd: Option<extras::virtual_sdcard::VirtualSD>,
    pub pstats: Option<extras::virtual_sdcard::PrintStats>,
    pub pause: Option<extras::pause_resume::PauseResume>,
    pub idle: Option<extras::idle_timeout::IdleTimeout>,
    pub delayed: Vec<extras::delayed_gcode::DelayedGcode>,
    pub responder: Option<extras::respond::HostResponder>,
    pub display: Option<extras::display_status::DisplayStatus>,
    pub savevars: Option<extras::save_variables::SaveVariables>,
    // the wave 2 packages' runtime state (extras/pkg_*.rs)
    pub pkg_h: extras::pkg_h::State,
    pub pkg_o: extras::pkg_o::State,
    pub pkg_t: extras::pkg_t::State,
    pub pkg_m1: extras::pkg_m1::State,
    pub pkg_m2: extras::pkg_m2::State,
    pub pkg_e: extras::pkg_e::State,
    pub pkg_j: extras::pkg_j::State,
    // ---- Stage 6 (W, L, M): each package's runtime state ----
    // ---- W ----
    pub pkg_w: extras::pkg_w::State,
    // ---- W end ----
    // ---- L ----
    pub pkg_l: extras::pkg_l::State,
    // ---- L end ----
    // ---- M ----
    pub pkg_m: extras::pkg_m::State,
    // ---- M end ----
    // ---- Stage 7 (K0 adds every package's field once) ----
    pub pkg_k0: extras::pkg_k0::State,
    pub pkg_u1: extras::pkg_u1::State,
    pub pkg_u2: extras::pkg_u2::State,
    pub pkg_i: extras::pkg_i::State,
    pub pkg_w1: extras::pkg_w1::State,
    pub pkg_w2: extras::pkg_w2::State,
    pub pkg_km1: extras::pkg_km1::State,
    pub pkg_km2: extras::pkg_km2::State,
    pub pkg_p: extras::pkg_p::State,
    pub pkg_r: extras::pkg_r::State,
    pub pkg_s: extras::pkg_s::State,
    pub pkg_v: extras::pkg_v::State,
    pub pkg_n1: extras::pkg_n1::State,
    pub pkg_h1: extras::pkg_h1::State,
    pub pkg_r1: extras::pkg_r1::State,
    pub pkg_d1: extras::pkg_d1::State,
    // ---- Stage 7 end ----
    // batch hw
    pub pkg_hw: extras::pkg_hw::State,
    // batch hw2
    pub pkg_hw2: extras::pkg_hw2::State,
    pub mh: MotionHost,
    pub w: Rc<Guarded<Shared>>,
    /// reactor.py's reactor (kiln-reactor): the Host is its root
    pub reactor: HostReactor,
    /// gcode.py GCodeDispatch.mutex
    pub gcode_mutex: kiln_reactor::Mutex,
    /// gcode.py GCodeIO
    pub gcode_io: GCodeIo,
    pub batch: Option<BatchHost>,
    /// kinematics rails (x, y, z)
    pub rails: Vec<Rail>,
    pub manual: Vec<ManualStepper>,
    pub force_move: Option<ForceMove>,
    pub extruder: Option<ExtruderStepper>,
    /// stage 15: [extruder_stepper NAME]'s ExtruderSteppers
    pub extruder_steppers: Vec<ExtruderStepper>,
    pub shaper: Option<InputShaper>,
    pub n_errors: u64,
    pub n_unknown: u64,
    start_args: Option<StartArgs>,
    chips: Vec<String>,
    mcu_configs: Vec<Rc<kiln_config::modules::core::Mcu>>,
    /// per MCU: the ported objects' config callbacks in registration order
    gens: Vec<Vec<Gen>>,
    /// MCU dictionaries (constants and tags before the boards connect)
    pub(crate) parsers: Vec<MessageParser>,
    /// klippy's config commands per MCU for the modules not ported yet
    /// (the "mcu" object of a config dump, tools/edge-oracle.sh -C)
    mcu_json: Option<serde_json::Value>,
    /// a klippy:ready handler's error (klippy shuts down)
    pub ready_error: Option<kiln_config::Error>,
    /// --stats: seconds in _read_config, and in connect + ready
    pub t_load: f64,
    pub t_connect: f64,
}

/// An MCU object of a ported module: its config callback
/// (`mcu.register_config_callback`), config time only
#[derive(Clone)]
pub enum Gen {
    Obj(Rc<dyn McuObject>),
}

/// Why the start stopped
pub enum StartError {
    /// klippy's own error (config, pins, an exception during connect):
    /// klippy logs it and exits through error_exit
    Klippy(kiln_config::Error),
    /// kiln-host can't go on (a module or case not ported)
    Host(String),
}

/// gcode.py `GCodeIO` (file input)
pub struct GCodeIo {
    /// the input (start_args "gcode_fd": the -i file)
    pub file: Option<std::fs::File>,
    pub fd_handle: Option<kiln_reactor::FdHandle<Host>>,
    pub is_processing_data: bool,
    pub partial_input: String,
    pub pending_commands: Vec<String>,
    pub bytes_read: u64,
    /// input_log: (eventtime, data) of the last 50 reads
    pub input_log: std::collections::VecDeque<(f64, String)>,
    pub pipe_is_active: bool,
    /// --stats: os.read calls
    pub n_reads: u64,
}

/// Greenlet stack size: kiln-reactor's 512 KiB (the oracle files' deepest
/// greenlet uses 28 kB; `--stats` shows the high water)
pub const STACK_SIZE: usize = kiln_reactor::greenlet::DEFAULT_STACK;

/// Live mode's start (package L, live/): the boards on their ports
pub struct LiveStart {
    /// --allow-device: serial devices under /dev/tty* (stage 9)
    pub allow_device: bool,
}

/// What main gives the start
pub struct StartConfig {
    pub config_file: String,
    pub start_args: StartArgs,
    /// the -i file (GCodeIO reads it 4096 bytes at a time); live mode:
    /// the -i file or the -I tty (None: no G-code input)
    pub input: Option<std::fs::File>,
    /// live mode (no -o): None in batch mode
    pub live: Option<LiveStart>,
    pub mcu_json: Option<serde_json::Value>,
    /// klippy.py's start_args (debuginput, debugoutput, ...)
    pub klippy_args: std::collections::HashMap<String, String>,
    /// keep kiln-config's load trace (--config-trace)
    pub trace: bool,
}

impl Host {
    /// klippy start in batch mode up to "klippy:ready": Printer's early
    /// objects, `_read_config` (the runtime modules build into `Build`),
    /// then Host takes the build over for klippy:mcu_identify, connect
    /// and ready. A klippy error comes back with the printer (its state
    /// and log are klippy's).
    pub fn start(sc: StartConfig) -> Result<Host, (StartError, Option<Printer>)> {
        let mut args = sc.klippy_args;
        args.insert("config_file".into(), sc.config_file);
        let mut printer = Printer::new(Rc::new(extras::registry()), args);
        printer.shared.no_trace.set(!sc.trace);
        printer.ready_by_runtime = true;
        printer.log = Rc::new(|lvl, m| match lvl {
            kiln_config::printer::Level::Info => log::info(m),
            kiln_config::printer::Level::Warning => log::warning(m),
            kiln_config::printer::Level::Error => log::error(m),
        });
        // reactor.Reactor(): batch mode's virtual clock (klippy -o), or
        // the live clock
        let live = sc.live;
        let reactor = match crate::live::replay::script_clock() {
            // kiln-host --live-replay: the scripted clock
            Some(c) => HostReactor::new(kiln_reactor::Clock::Script(c)),
            None if live.is_some() => HostReactor::live(),
            None => HostReactor::batch(),
        };
        reactor.set_stack_size(STACK_SIZE);
        // the async pipe first: klippy's run() makes it before _connect
        // registers the other fds
        reactor.setup_async_callbacks();
        {
            let r = reactor.clone();
            printer.reactor_end = Some(Rc::new(move || r.end()));
        }
        let build = Rc::new(RefCell::new(Build::new(sc.start_args, reactor)));
        // stage 7: the Kiln modules' own serial ports (dev/tty.rs) follow
        // --allow-device as the boards do
        crate::dev::tty::set_allow_device(live.as_ref().is_some_and(|l| l.allow_device));
        // Printer.run: "Start printer at ..." (before _connect's config
        // read), each Printer of batch mode too
        crate::live::log_start_printer(build.borrow().reactor.monotonic());
        // configfile's logging.warning() lines (an unreadable SAVE_CONFIG
        // block) go to the log, as klippy's
        *printer.shared.log_hook.borrow_mut() = Some(Rc::new(|m: &str| log::warning(m)));
        // ---- L ----
        if let Some(l) = &live {
            build.borrow_mut().live = Some(crate::printer::LiveStart { allow_device: l.allow_device });
            // configfile.log_config with a log file
            printer.log_config = Some(Rc::new(crate::live::log_config));
        }
        // ---- L end ----
        printer.host = Some(build.clone());
        crate::gcode::add_early_printer_objects(&mut printer);
        let t0 = std::time::Instant::now();
        // plugins-active.cfg written before the config read, as klippy's
        // patch 0009 does (start and RESTART); not in --live-replay
        // (live_replay.py stubs before_config_read)
        kiln_config::modules::kiln_plugins::set_before_read(!crate::live::replay::active());
        let r = printer.read_config();
        let t_load = t0.elapsed().as_secs_f64();
        printer.host = None;
        if let Err(e) = r {
            let err = if e.kind == kiln_config::ErrorKind::NotPorted { StartError::Host(e.msg) } else { StartError::Klippy(e) };
            return Err((err, Some(printer)));
        }
        let b = match Rc::try_unwrap(build) {
            Ok(b) => b.into_inner(),
            Err(_) => return Err((StartError::Host("kiln-host: the build context is still in use".into()), Some(printer))),
        };
        let mut b = b;
        // MCU_steppers of a module kiln-host has no runtime for (they were
        // never built)
        let made = kiln_config::modules::motion_stepper::state(&printer).borrow().steppers.len();
        if b.n_steppers < made {
            b.limits.push(format!("{} stepper(s) of modules without a runtime port", made - b.n_steppers));
        }
        if !b.limits.is_empty() {
            let m = b.limits.iter().map(|l| format!("kiln-host: {l} is not ported")).collect::<Vec<_>>().join("\n");
            return Err((StartError::Host(m), Some(printer)));
        }
        let mut h = match Host::from_build(printer, b, sc.mcu_json, sc.input) {
            Ok(h) => h,
            Err((e, p)) => return Err((StartError::Host(e), Some(p))),
        };
        // ---- L ----
        if live.is_some() {
            // GCodeIO.__init__ (not file input): the tty's fd from the start
            if !h.gcode.is_fileinput && h.gcode_io.file.is_some() {
                h.gcode_io_register_fd();
            }
            // webhooks.ServerSocket (-a, not with file input): W's server
            // with its guards (and live/pty.rs's, checked in main)
            if let Err(e) = crate::extras::webhooks_server::start(&mut h) {
                return Err((StartError::Host(format!("kiln-host: {e}")), Some(h.into_printer())));
            }
            h.t_load = t_load;
            // live/: _connect's identify, connect and ready run in the reactor
            return Ok(h);
        }
        // ---- L end ----
        if let Err(e) = kiln_config::printer::connect_events(&mut h, |h| &mut h.printer) {
            let err = if e.kind == kiln_config::ErrorKind::NotPorted { StartError::Host(e.msg) } else { StartError::Klippy(e) };
            // Printer.run after the reactor: klippy:disconnect
            h.finish();
            return Err((err, Some(h.into_printer())));
        }
        h.ready();
        h.t_load = t_load;
        h.t_connect = t0.elapsed().as_secs_f64() - t_load;
        Ok(h)
    }

    fn from_build(printer: Printer, b: Build, mcu_json: Option<serde_json::Value>, input: Option<std::fs::File>) -> Result<Host, (String, Printer)> {
        let Some(mh) = b.mh else {
            return Err(("kiln-host: the config has no toolhead".into(), printer));
        };
        let x = b.x;
        // toolhead:sync_print_time handlers: called from inside the planner
        // (HostObserver), without a context
        for eh in printer.event_handlers("toolhead:sync_print_time") {
            match eh {
                kiln_config::printer::EventHandler::Ctx(h) => b.w.borrow_mut().sync_print_time.push(h),
                kiln_config::printer::EventHandler::Printer(_) => {
                    return Err(("kiln-host: a toolhead:sync_print_time handler needs the printer".into(), printer));
                }
            }
        }
        let software_version = crate::gcode::software_version(&printer);
        let mut gcode = GCodeDispatch::new(printer.get_start_args().contains_key("debuginput"), software_version);
        gcode.edge_trace = x.edge_trace;
        let gcode_mutex = b.reactor.mutex(false);
        Ok(Host {
            printer,
            gcode,
            gcode_io_ready: false,
            mux_value: None,
            arcs: x.arcs,
            fwr: x.fwr,
            excl: x.excl,
            tower: x.tower,
            opt: x.opt,
            vsd: x.vsd,
            pstats: x.pstats,
            pause: x.pause,
            idle: x.idle,
            delayed: x.delayed,
            responder: x.responder,
            display: x.display,
            savevars: x.savevars,
            pkg_h: x.pkg_h,
            pkg_o: x.pkg_o,
            pkg_t: x.pkg_t,
            pkg_m1: x.pkg_m1,
            pkg_m2: x.pkg_m2,
            pkg_e: x.pkg_e,
            pkg_j: x.pkg_j,
            pkg_w: x.pkg_w,
            pkg_l: x.pkg_l,
            pkg_m: x.pkg_m,
            pkg_k0: x.pkg_k0,
            pkg_u1: x.pkg_u1,
            pkg_u2: x.pkg_u2,
            pkg_i: x.pkg_i,
            pkg_w1: x.pkg_w1,
            pkg_w2: x.pkg_w2,
            pkg_km1: x.pkg_km1,
            pkg_km2: x.pkg_km2,
            pkg_p: x.pkg_p,
            pkg_r: x.pkg_r,
            pkg_s: x.pkg_s,
            pkg_v: x.pkg_v,
            pkg_n1: x.pkg_n1,
            pkg_h1: x.pkg_h1,
            pkg_r1: x.pkg_r1,
            pkg_d1: x.pkg_d1,
            pkg_hw: x.pkg_hw,
            pkg_hw2: x.pkg_hw2,
            mh,
            w: b.w,
            reactor: b.reactor,
            gcode_mutex,
            gcode_io: GCodeIo {
                file: input,
                fd_handle: None,
                is_processing_data: false,
                partial_input: String::new(),
                pending_commands: Vec::new(),
                bytes_read: 0,
                input_log: std::collections::VecDeque::new(),
                pipe_is_active: true,
                n_reads: 0,
            },
            batch: None,
            rails: b.rails,
            manual: b.manual,
            force_move: b.force_move,
            extruder: b.extruder,
            extruder_steppers: b.extruder_steppers,
            shaper: b.shaper,
            n_errors: 0,
            n_unknown: 0,
            start_args: Some(b.start_args),
            chips: b.chips,
            mcu_configs: b.mcu_configs,
            gens: b.gens,
            parsers: b.parsers,
            mcu_json,
            ready_error: None,
            t_load: 0.,
            t_connect: 0.,
        })
    }

    /// The printer back (a failed start)
    pub fn into_printer(self) -> Printer {
        self.printer
    }

    /// Printer.send_event with the host as the runtime handlers' context
    pub fn send_event(&mut self, event: &str, params: &[EventArg]) -> kiln_config::Result<()> {
        kiln_config::printer::send_event_in(self, |h| &mut h.printer, event, params).map(|_| ())
    }

    /// klippy.py `_connect` after the connect handlers: state "ready",
    /// then the klippy:ready handlers (while the state stays ready)
    fn ready(&mut self) {
        self.printer.set_state(kiln_config::printer::MESSAGE_READY);
        for eh in self.printer.event_handlers("klippy:ready") {
            if self.printer.state_message != kiln_config::printer::MESSAGE_READY {
                return;
            }
            let r = match &eh {
                kiln_config::printer::EventHandler::Printer(f) => f(&mut self.printer, &[]).map(|_| ()),
                kiln_config::printer::EventHandler::Ctx(f) => f(self, &[]).map(|_| ()),
            };
            if let Err(e) = r {
                log::error("Unhandled exception during ready callback");
                self.invoke_shutdown(&format!("Internal error during ready callback: {}", e.msg));
                self.ready_error = Some(kiln_config::Error { kind: kiln_config::ErrorKind::Ready, msg: e.msg });
            }
        }
    }

    fn chip(&self, name: &str) -> usize {
        self.chips.iter().position(|c| c == name).unwrap()
    }

    /// The config text of the ported objects, reconciled with klippy's
    /// (mcu.rs), then klippy:mcu_identify + klippy:connect for every MCU
    /// (kiln-serial's BatchHost), then each object's post-connect part
    /// (command lookups, stepcompress_fill) and steppersync's move queue.
    /// The config callbacks are dropped afterwards.
    pub fn connect_mcus(&mut self) -> kiln_config::Result<()> {
        // ---- L ----
        if self.pkg_l.live.is_some() {
            return crate::live::mcu::connect_all(self);
        }
        // ---- L end ----
        let np = |m: String| crate::load::not_ported(m);
        let start_args = self.start_args.take().expect("MCUs connect once");
        let mut boards = Vec::new();
        let mut reserved = vec![0usize; self.chips.len()];
        for m in 0..self.chips.len() {
            let freq = self.w.borrow().mcus[m].freq;
            // batch mode: estimated_print_time is 0
            let ctx = BuildCtx { mp: &self.parsers[m], freq, print_time: 0. };
            let mut cmds = Vec::new();
            for Gen::Obj(o) in &self.gens[m] {
                cmds.push(o.gen_cmd(&ctx)?);
            }
            let mc = &self.mcu_configs[m];
            let dump = self.mcu_json.as_ref().and_then(|j| j.get(&mc.name));
            let (board, oids, slots) = mcu::board_config(&mc.name, &mc.serialport, mc.baud, &cmds, dump).map_err(np)?;
            for (Gen::Obj(o), oid) in self.gens[m].iter().zip(oids) {
                if let Some(oid) = oid {
                    o.set_oid(oid);
                }
            }
            reserved[m] = slots;
            boards.push(board);
        }
        let batch = BatchHost::start(start_args, boards).map_err(|e| np(e.0))?;
        {
            let mut w = self.w.borrow_mut();
            for (m, mcu) in batch.mcus.iter().enumerate() {
                assert_eq!(mcu.name, w.mcus[m].name);
                w.mcus[m].mcu = Some(mcu.clone());
            }
        }
        for (m, mcu) in batch.mcus.iter().enumerate() {
            for Gen::Obj(o) in &self.gens[m] {
                o.connect(mcu).map_err(np)?;
            }
        }
        self.gens = Vec::new();
        // MCUConfigHelper._connect: setup_mcu_movequeue(mcu, serialqueue,
        // move_count - reserved_move_slots)
        let mut w = self.w.borrow_mut();
        for (m, mcu) in batch.mcus.iter().enumerate() {
            let move_count = *mcu.move_count.lock().unwrap();
            if (move_count as usize) < reserved[m] {
                return Err(np(format!("Too few moves available on MCU '{}'", mcu.name)));
            }
            let ss = match w.mcus[m].ss {
                Some(ss) => ss,
                None => {
                    let ss = w.mgr.alloc_steppersync();
                    w.mcus[m].ss = Some(ss);
                    ss
                }
            };
            let sq = mcu.serial.get_serialqueue().ok_or_else(|| np("no serialqueue".into()))?;
            ss.setup_movequeue(movequeue_sink(sq), move_count as usize - reserved[m]);
            let mcu_freq = (1.0 * w.mcus[m].freq) as i64 as f64;
            ss.set_time(0., mcu_freq);
        }
        drop(w);
        self.batch = Some(batch);
        Ok(())
    }

    // ---- the reactor ----

    /// Printer.run(): the reactor until request_exit
    pub fn run(&mut self) {
        // klippy's _connect runs inside the reactor: an exit requested
        // there (a shutdown in a klippy:ready handler: GCodeIO's
        // request_exit) ends the run before any fd is read. kiln-host
        // connects before the reactor runs, and run() would forget it.
        if self.printer.run_result.is_some() {
            return;
        }
        HostReactor::run(self);
        if self.reactor.batch_stuck() {
            panic!("kiln-host: nothing left to run and no timer set (klippy would sleep forever)");
        }
    }

    /// reactor.monotonic()
    pub fn monotonic(&self) -> f64 {
        self.reactor.monotonic()
    }

    /// reactor.pause(waketime) with the Host as the root
    pub fn pause(&mut self, waketime: f64) -> f64 {
        match kiln_reactor::pause(self, waketime) {
            Ok(t) => t,
            Err(e) => not_ported_pause(&e),
        }
    }

    /// `with gcode_mutex` enter
    pub fn gcode_mutex_lock(&mut self) {
        let m = self.gcode_mutex.clone();
        if let Err(e) = m.lock(self) {
            not_ported_pause(&e);
        }
    }

    /// `with gcode_mutex` exit
    pub fn gcode_mutex_unlock(&mut self) {
        self.gcode_mutex.unlock();
    }

    /// klippy:disconnect: gcode's state response, then every board's
    /// queued messages written and its file closed.
    pub fn finish(&mut self) {
        // Printer.run: klippy:firmware_restart is never requested in batch
        // mode; klippy:disconnect (gcode's state response, the MCUs)
        if let Err(e) = self.send_event("klippy:disconnect", &[]) {
            log::error(&format!("Unhandled exception during post run: {}", e.msg));
        }
    }

    /// GCodeIO._handle_ready: the input fd (file input)
    pub fn gcode_io_handle_ready(&mut self) {
        self.gcode_io_ready = true;
        if self.gcode.is_fileinput && self.gcode_io.fd_handle.is_none() {
            self.gcode_io_register_fd();
        }
    }

    pub fn gcode_io_register_fd(&mut self) {
        use std::os::fd::AsRawFd;
        let fd = self.gcode_io.file.as_ref().expect("the G-code input").as_raw_fd();
        let h = self.reactor.register_fd("_process_data", fd, Rc::new(|h: &mut Host, eventtime| h.process_data(eventtime)), None);
        self.gcode_io.fd_handle = Some(h);
    }

    fn gcode_io_unregister_fd(&mut self) {
        if let Some(h) = self.gcode_io.fd_handle.take() {
            self.reactor.unregister_fd(&h);
        }
    }

    /// GCodeIO._process_data(eventtime)
    fn process_data(&mut self, eventtime: f64) {
        use std::io::Read;
        // Read input, separate by newline, and add to pending_commands
        let mut buf = [0u8; 4096];
        let n = match self.gcode_io.file.as_mut().expect("the G-code input").read(&mut buf) {
            Ok(n) => n,
            Err(e) => {
                log::error(&format!("Read g-code\n{e}"));
                return;
            }
        };
        self.gcode_io.n_reads += 1;
        // (str(data.decode()): a split UTF-8 sequence would raise there;
        // the oracle's files are ASCII)
        let data = String::from_utf8_lossy(&buf[..n]).into_owned();
        let io = &mut self.gcode_io;
        io.input_log.push_back((eventtime, data.clone()));
        if io.input_log.len() > 50 {
            io.input_log.pop_front();
        }
        io.bytes_read += data.len() as u64;
        let mut lines: Vec<String> = data.split('\n').map(str::to_string).collect();
        lines[0] = std::mem::take(&mut io.partial_input) + &lines[0];
        io.partial_input = lines.pop().unwrap();
        io.pending_commands.extend(lines.iter().cloned());
        io.pipe_is_active = true;
        // Special handling for debug file input EOF
        if data.is_empty() && self.gcode.is_fileinput {
            self.gcode_io_unregister_fd();
            if !self.gcode_io.is_processing_data {
                self.do_debuginput_exit();
            }
            return;
        }
        // Handle case where multiple commands pending
        if self.gcode_io.pending_commands.len() < 20 {
            // Check for M112 out-of-order
            for line in &lines {
                if is_m112(line) {
                    self.cmd_m112();
                }
            }
        }
        if self.gcode_io.is_processing_data {
            if self.gcode_io.pending_commands.len() >= 20 {
                // Stop reading input
                self.gcode_io_unregister_fd();
            }
            return;
        }
        // Process commands
        self.gcode_io.is_processing_data = true;
        loop {
            let pending = std::mem::take(&mut self.gcode_io.pending_commands);
            if pending.is_empty() {
                break;
            }
            self.gcode_mutex_lock();
            let _ = self.process_commands(&pending, true);
            self.gcode_mutex_unlock();
        }
        self.gcode_io.is_processing_data = false;
        if self.gcode_io.fd_handle.is_none() {
            self.gcode_io_register_fd();
        }
    }

    /// gcode.py `_do_debuginput_exit`: wait while virtual_sdcard prints
    /// (gcode:debuginput_exit), then `request_restart('exit')`
    fn do_debuginput_exit(&mut self) {
        // all(send_event('gcode:debuginput_exit')): virtual_sdcard's
        // _handle_debuginput_exit is the only handler
        while self.vsd.as_ref().is_some_and(|v| v.work_timer.is_some()) || !crate::extras::edge_api::debuginput_exit_ok(self) {
            let t = self.monotonic() + 0.010;
            self.pause(t);
        }
        self.request_restart("exit");
    }

    /// tmc.py _do_enable with the G-code mutex: wait_moves, phase offset
    /// (from extras/tmc.rs's enable callback)
    pub fn tmc_wait_and_sync(&mut self, stepper: usize, stepper_name: &str) {
        log::info(&format!("Pausing toolhead to calculate {stepper_name} phase offset"));
        toolhead::wait_moves(self);
        // tmc.py _handle_sync_mcu_pos (package T, extras/tmc.rs)
        self.tmc_handle_sync_mcu_pos(stepper);
    }

    // ---- G-code ----

    /// The motion commands of stage 2 (gcode_move.py, toolhead.py's
    /// ToolHeadCommandHelper, stepper_enable.py, force_move.py,
    /// manual_stepper.py, input_shaper.py, extruder.py) by name
    pub fn motion_command(&mut self, name: &str, gcmd: &mut GCodeCommand) -> CResult {
        match name {
            "G1" | "G0" => return gcode_move::cmd_g1(self, gcmd),
            "SET_GCODE_OFFSET" => return gcode_move::cmd_set_gcode_offset(self, gcmd),
            "RESTORE_GCODE_STATE" => return gcode_move::cmd_restore_gcode_state(self, gcmd),
            "G4" => {
                // ToolHeadCommandHelper.cmd_G4 (dwell)
                let delay = gcmd.get_float("P", Some(Some(0.)), Check::minval(0.))?.unwrap() / 1000.;
                toolhead::dwell(self, delay);
                return Ok(());
            }
            "M400" => {
                toolhead::wait_moves(self);
                return Ok(());
            }
            "GET_POSITION" => {
                let msg = self.cmd_get_position();
                self.respond_info(&msg, true);
                return Ok(());
            }
            _ => {}
        }
        let gm = &mut self.mh.gm;
        match name {
            "G20" => gm.cmd_g20(),
            "G21" => Ok(()),
            "M82" => {
                gm.cmd_m82();
                Ok(())
            }
            "M83" => {
                gm.cmd_m83();
                Ok(())
            }
            "G90" => {
                gm.cmd_g90();
                Ok(())
            }
            "G91" => {
                gm.cmd_g91();
                Ok(())
            }
            "G92" => gm.cmd_g92(gcmd),
            "M114" => {
                let s = gm.cmd_m114();
                self.respond_raw(&s);
                Ok(())
            }
            "M220" => gm.cmd_m220(gcmd),
            "M221" => gm.cmd_m221(gcmd),
            "SAVE_GCODE_STATE" => gm.cmd_save_gcode_state(gcmd),
            "SET_VELOCITY_LIMIT" => self.cmd_set_velocity_limit(gcmd),
            "M204" => self.cmd_m204(gcmd),
            "M18" | "M84" => self.motor_off(),
            "SET_STEPPER_ENABLE" => {
                let s = self.mux_value.clone().unwrap_or_default();
                self.cmd_set_stepper_enable(gcmd, &s)
            }
            "SET_KINEMATIC_POSITION" => self.cmd_set_kinematic_position(gcmd),
            "FORCE_MOVE" => {
                let s = self.mux_value.clone().unwrap_or_default();
                self.cmd_force_move(gcmd, &s)
            }
            "STEPPER_BUZZ" => {
                let s = self.mux_value.clone().unwrap_or_default();
                self.cmd_stepper_buzz(&s)
            }
            "MANUAL_STEPPER" => {
                let s = self.mux_value.clone().unwrap_or_default();
                let i = self.manual.iter().position(|m| m.name.split_whitespace().nth(1) == Some(s.as_str())).unwrap();
                self.cmd_manual_stepper(gcmd, i)
            }
            "SET_INPUT_SHAPER" => self.cmd_set_input_shaper(gcmd),
            "SET_PRESSURE_ADVANCE" => self.cmd_set_pressure_advance(gcmd),
            "SYNC_EXTRUDER_MOTION" => {
                let s = self.mux_value.clone().unwrap_or_default();
                self.cmd_sync_extruder_motion(gcmd, &s)
            }
            "ACTIVATE_EXTRUDER" => {
                // PrinterExtruder.cmd_ACTIVATE_EXTRUDER: kiln-host has one
                // extruder, the toolhead's (toolhead.get_extruder() is self)
                let s = self.mux_value.clone().unwrap_or_default();
                self.respond_info(&format!("Extruder {s} already active"), true);
                Ok(())
            }
            "SET_EXTRUDER_ROTATION_DISTANCE" => {
                let s = self.mux_value.clone().unwrap_or_default();
                self.cmd_set_e_rotation_distance(gcmd, &s)
            }
            _ => Err(cerr(format!("kiln-host: no handler for {name}"))),
        }
    }

    /// gcode_move.py GCodeMove.cmd_GET_POSITION: the message (the toolhead
    /// always exists here, so no "Printer not ready"). get_mcu_position is
    /// stepper.py's, from the commanded position: no MCU query.
    fn cmd_get_position(&self) -> String {
        let w = self.w.borrow();
        // kin.get_steppers(): each rail's steppers in rail order
        let steppers: Vec<usize> = self.rails.iter().flat_map(|r| r.steppers.iter().copied()).collect();
        let f6 = |v: f64| py::fmt_f(v, 6);
        let mcu_pos: Vec<String> =
            steppers.iter().map(|&s| format!("{}:{}", w.steppers[s].name, w.steppers[s].get_mcu_position(None))).collect();
        let cinfo: Vec<(&str, f64)> =
            steppers.iter().map(|&s| (w.steppers[s].name.as_str(), w.steppers[s].get_commanded_position())).collect();
        let stepper_pos: Vec<String> = cinfo.iter().map(|(a, v)| format!("{a}:{}", f6(*v))).collect();
        // kin.calc_position(dict(cinfo)): the rails' names as keys (the
        // last stepper of a name wins, as dict())
        let mut rail_pos = [0f64; 3];
        for (i, rail) in self.rails.iter().take(3).enumerate() {
            rail_pos[i] = cinfo.iter().rev().find(|(n, _)| *n == rail.name).map(|c| c.1).expect("rail stepper");
        }
        let axes = |names: &str, vals: &[f64]| -> String {
            names.chars().zip(vals).map(|(a, v)| format!("{a}:{}", f6(*v))).collect::<Vec<_>>().join(" ")
        };
        let kin_pos = axes("XYZ", &self.mh.th.kin.calc_position(rail_pos));
        // toolhead.get_position()[:4]
        let th = &self.mh.th.commanded_pos;
        let toolhead_pos = axes("XYZE", &th[..4.min(th.len())]);
        let gm = &self.mh.gm;
        format!(
            "mcu: {}\nstepper: {}\nkinematic: {}\ntoolhead: {}\ngcode: {}\ngcode base: {}\ngcode homing: {}",
            mcu_pos.join(" "),
            stepper_pos.join(" "),
            kin_pos,
            toolhead_pos,
            axes("XYZE", &gm.last_position),
            axes("XYZE", &gm.base_position),
            axes("XYZ", &gm.homing_position)
        )
    }

    /// ToolHeadCommandHelper.cmd_SET_VELOCITY_LIMIT
    fn cmd_set_velocity_limit(&mut self, gcmd: &GCodeCommand) -> CResult {
        let max_velocity = gcmd.get_float("VELOCITY", Some(None), Check::above(0.))?;
        let max_accel = gcmd.get_float("ACCEL", Some(None), Check::above(0.))?;
        let square_corner_velocity = gcmd.get_float("SQUARE_CORNER_VELOCITY", Some(None), Check::minval(0.))?;
        let min_cruise_ratio = gcmd.get_float(
            "MINIMUM_CRUISE_RATIO",
            Some(None),
            Check { minval: Some(Num::F(0.)), below: Some(Num::F(1.)), ..Check::NONE },
        )?;
        let (mv, ma, scv, mcr) =
            self.mh.th.set_max_velocities(max_velocity, max_accel, square_corner_velocity, min_cruise_ratio);
        let msg = format!(
            "max_velocity: {}\nmax_accel: {}\nminimum_cruise_ratio: {}\nsquare_corner_velocity: {}",
            py::fmt_f(mv, 6),
            py::fmt_f(ma, 6),
            py::fmt_f(mcr, 6),
            py::fmt_f(scv, 6)
        );
        // (Kiln: rollover header only, not logged; issue #40)
        if max_velocity.is_none()
            && max_accel.is_none()
            && square_corner_velocity.is_none()
            && min_cruise_ratio.is_none()
        {
            self.respond_info(&msg, false);
        }
        Ok(())
    }

    /// ToolHeadCommandHelper.cmd_M204
    fn cmd_m204(&mut self, gcmd: &GCodeCommand) -> CResult {
        // Use S for accel
        let accel = match gcmd.get_float("S", Some(None), Check::above(0.))? {
            Some(a) => a,
            None => {
                // Use minimum of P and T for accel
                let p = gcmd.get_float("P", Some(None), Check::above(0.))?;
                let t = gcmd.get_float("T", Some(None), Check::above(0.))?;
                match (p, t) {
                    (Some(p), Some(t)) => py::min2(p, t),
                    _ => {
                        let m = format!("Invalid M204 command \"{}\"", gcmd.commandline);
                        self.respond_info(&m, true);
                        return Ok(());
                    }
                }
            }
        };
        self.mh.th.set_max_velocities(None, Some(accel), None, None);
        Ok(())
    }

    // stepper_enable.py

    /// PrinterStepperEnable.set_motors_enable(stepper_names, enable):
    /// `enable` is the int klippy compares with the bool state
    pub(crate) fn set_motors_enable(&mut self, steppers: &[usize], enable: i128) -> Result<bool, CommandError> {
        // Flush steps to ensure all auto enable callbacks invoked
        toolhead::flush_step_generation(self)?;
        let mut print_time = None;
        let mut did_change = false;
        for &s in steppers {
            let (line, is_enabled) = {
                let w = self.w.borrow();
                let l = w.enable_line(s);
                (l, w.enable_lines[l].is_enabled)
            };
            if is_enabled as i128 == enable {
                continue;
            }
            let pt = match print_time {
                Some(pt) => pt,
                None => {
                    // Dwell for sufficient delay from any previous auto enable
                    if enable == 0 {
                        toolhead::dwell(self, DISABLE_STALL_TIME);
                    }
                    let pt = self.mh.th.get_last_move_time();
                    print_time = Some(pt);
                    pt
                }
            };
            let r = self.reactor.clone();
            if enable != 0 {
                self.w.borrow_mut().motor_enable(line, pt, &r);
            } else {
                self.w.borrow_mut().motor_disable(line, pt, &r);
            }
            did_change = true;
        }
        // Dwell to ensure sufficient delay prior to a future auto enable
        if did_change && enable == 0 {
            toolhead::dwell(self, DISABLE_STALL_TIME);
        }
        Ok(did_change)
    }

    /// motor_off (M18, M84, gcode:request_restart)
    pub fn motor_off(&mut self) -> CResult {
        let all: Vec<usize> = self.w.borrow().enable_lines.iter().map(|e| e.stepper).collect();
        self.set_motors_enable(&all, 0)?;
        self.mh.th.kin.clear_homing_state("xyz");
        // batch hw: z_tilt's ZAdjustStatus listens
        self.send_event("stepper_enable:motor_off", &[]).map_err(|e| cerr(e.msg))
    }

    fn cmd_set_stepper_enable(&mut self, gcmd: &GCodeCommand, name: &str) -> CResult {
        let enable = gcmd.get_int("ENABLE", Some(Some(1)), Check::NONE)?.unwrap();
        let s = self.w.borrow().stepper_by_name(name).unwrap();
        self.set_motors_enable(&[s], enable)?;
        log::info(&format!(
            "{} has been manually {}",
            name,
            if enable != 0 { "enabled" } else { "disabled" }
        ));
        Ok(())
    }

    // force_move.py

    /// toolhead.set_position + kin.set_position (the rails' steppers) +
    /// "toolhead:set_position" (gcode_move)
    pub fn toolhead_set_position(&mut self, newpos: [f64; 3], homing_axes: &str) -> CResult {
        toolhead::set_position(self, &newpos, homing_axes)?;
        let mut w = self.w.borrow_mut();
        for rail in &self.rails {
            for &s in &rail.steppers {
                w.steppers[s].set_position(newpos);
            }
        }
        drop(w);
        self.send_event("toolhead:set_position", &[]).map_err(|e| cerr(e.msg))?;
        Ok(())
    }

    fn cmd_set_kinematic_position(&mut self, gcmd: &GCodeCommand) -> CResult {
        self.mh.th.get_last_move_time();
        let curpos = self.mh.th.get_position();
        let x = gcmd.get_float("X", Some(Some(curpos[0])), Check::NONE)?.unwrap();
        let y = gcmd.get_float("Y", Some(Some(curpos[1])), Check::NONE)?.unwrap();
        let z = gcmd.get_float("Z", Some(Some(curpos[2])), Check::NONE)?.unwrap();
        let set_homed = gcmd.get("SET_HOMED", Some("xyz"))?.unwrap().to_lowercase();
        let set_homed_axes: String = "xyz".chars().filter(|a| set_homed.contains(*a)).collect();
        let clear_homed = if !gcmd.get_command_parameters().contains_key("CLEAR_HOMED") {
            // "CLEAR" is an alias for "CLEAR_HOMED"; should deprecate
            gcmd.get("CLEAR", Some(""))?.unwrap().to_lowercase()
        } else {
            gcmd.get("CLEAR_HOMED", Some(""))?.unwrap().to_lowercase()
        };
        let clear_homed_axes: String = "xyz".chars().filter(|a| clear_homed.contains(*a)).collect();
        log::info(&format!(
            "SET_KINEMATIC_POSITION pos={},{},{} set_homed={} clear_homed={}",
            py::fmt_f(x, 3), py::fmt_f(y, 3), py::fmt_f(z, 3), set_homed_axes, clear_homed_axes
        ));
        self.toolhead_set_position([x, y, z], &set_homed_axes)?;
        self.mh.th.kin.clear_homing_state(&clear_homed_axes);
        Ok(())
    }

    fn cmd_force_move(&mut self, gcmd: &GCodeCommand, name: &str) -> CResult {
        let s = self.w.borrow().stepper_by_name(name).unwrap();
        let distance = gcmd.get_float("DISTANCE", None, Check::NONE)?.unwrap();
        let speed = gcmd.get_float("VELOCITY", None, Check::above(0.))?.unwrap();
        let accel = gcmd.get_float("ACCEL", Some(Some(0.)), Check::minval(0.))?.unwrap();
        log::info(&format!(
            "FORCE_MOVE {} distance={} velocity={} accel={}",
            name, py::fmt_f(distance, 3), py::fmt_f(speed, 3), py::fmt_f(accel, 3)
        ));
        // _force_enable
        self.set_motors_enable(&[s], 1)?;
        self.force_manual_move(s, distance, speed, accel)
    }

    // force_move.ForceMove.cmd_STEPPER_BUZZ
    fn cmd_stepper_buzz(&mut self, name: &str) -> CResult {
        let s = self.w.borrow().stepper_by_name(name).unwrap();
        log::info(&format!("Stepper buzz {name}"));
        // _force_enable
        let did_enable = self.set_motors_enable(&[s], 1)?;
        let (mut dist, mut speed) = (BUZZ_DISTANCE, BUZZ_VELOCITY);
        if self.w.borrow().steppers[s].units_in_radians {
            (dist, speed) = (BUZZ_RADIANS_DISTANCE, BUZZ_RADIANS_VELOCITY);
        }
        for _ in 0..10 {
            self.force_manual_move(s, dist, speed, 0.)?;
            toolhead::dwell(self, 0.050);
            self.force_manual_move(s, -dist, speed, 0.)?;
            toolhead::dwell(self, 0.450);
        }
        // _restore_enable
        if did_enable {
            self.set_motors_enable(&[s], 0)?;
        }
        Ok(())
    }

    /// ForceMove.manual_move(stepper, dist, speed, accel)
    fn force_manual_move(&mut self, s: usize, dist: f64, speed: f64, accel: f64) -> CResult {
        toolhead::flush_step_generation(self)?;
        let (fm_sk, fm_tq) = {
            let fm = self.force_move.as_ref().unwrap();
            (fm.sk.clone(), fm.trapq.clone())
        };
        let (prev_sk, prev_trapq) = {
            let mut w = self.w.borrow_mut();
            let st = &mut w.steppers[s];
            let prev_sk = st.set_stepper_kinematics(fm_sk).expect("stepper kinematics");
            let prev_trapq = st.set_trapq(Some(fm_tq.clone()));
            st.set_position([0., 0., 0.]);
            (prev_sk, prev_trapq)
        };
        let (axis_r, accel_t, cruise_t, cruise_v) = stepper::calc_move_time(dist, speed, accel);
        let mut print_time = self.mh.th.get_last_move_time();
        fm_tq.append(print_time, accel_t, cruise_t, accel_t, [0., 0., 0.], [axis_r, 0., 0.], 0., cruise_v, accel);
        print_time = print_time + accel_t + cruise_t + accel_t;
        self.mh.th.mq.note_mcu_movequeue_activity(print_time, true);
        toolhead::dwell(self, accel_t + cruise_t + accel_t);
        toolhead::flush_step_generation(self)?;
        {
            let mut w = self.w.borrow_mut();
            let st = &mut w.steppers[s];
            st.set_trapq(prev_trapq);
            st.set_stepper_kinematics(prev_sk);
        }
        // motion_queuing.wipe_trapq(self.trapq)
        fm_tq.finalize_moves(kiln_motion::reactor::NEVER, 0.);
        Ok(())
    }

    // input_shaper.py

    /// InputShaper._get_input_shaper_stepper_kinematics(stepper)
    fn get_is_sk(&mut self, s: usize) -> Option<Rc<StepperKinematics>> {
        let shaper = self.shaper.as_mut().unwrap();
        let mut w = self.w.borrow_mut();
        let sk = w.steppers[s].sk_rc();
        if shaper.is_sks.iter().any(|x| Rc::ptr_eq(x, &sk)) {
            return Some(sk);
        }
        let is_sk = StepperKinematics::input_shaper();
        w.steppers[s].set_stepper_kinematics(is_sk.clone());
        if is_sk.input_shaper_set_sk(sk.clone()).is_err() {
            w.steppers[s].set_stepper_kinematics(sk);
            return None;
        }
        shaper.orig_sks.push(sk);
        shaper.is_sks.push(is_sk.clone());
        Some(is_sk)
    }

    /// InputShaper._update_input_shaping
    pub fn update_input_shaping(&mut self) -> CResult {
        toolhead::flush_step_generation(self)?;
        let steppers: Vec<usize> = self.rails.iter().flat_map(|r| r.steppers.clone()).collect();
        let mut failed: Vec<usize> = Vec::new();
        for s in steppers {
            if self.w.borrow().steppers[s].trapq.is_none() {
                continue;
            }
            let Some(is_sk) = self.get_is_sk(s) else { continue };
            let shaper = self.shaper.as_mut().unwrap();
            for (i, sh) in shaper.shapers.iter_mut().enumerate() {
                if failed.contains(&i) {
                    continue;
                }
                if !sh.set_shaper_kinematics(&is_sk) {
                    failed.push(i);
                }
            }
        }
        self.mh.th.check_step_generation_scan_windows();
        if !failed.is_empty() {
            let shaper = self.shaper.as_ref().unwrap();
            let names: Vec<String> = failed.iter().map(|&i| shaper.shapers[i].get_name()).collect();
            return Err(cerr(format!("Failed to configure shaper(s) {} with given parameters", names.join(", "))));
        }
        Ok(())
    }

    pub fn cmd_set_input_shaper(&mut self, gcmd: &GCodeCommand) -> CResult {
        if !gcmd.get_command_parameters().is_empty() {
            for i in 0..3 {
                self.shaper.as_mut().unwrap().shapers[i].update(gcmd).map_err(cerr)?;
            }
            self.update_input_shaping()?;
        }
        let reports: Vec<String> = self
            .shaper
            .as_ref()
            .unwrap()
            .shapers
            .iter()
            .enumerate()
            .filter(|(ind, s)| *ind < 2 || s.is_enabled())
            .map(|(_, s)| s.params.report())
            .collect();
        for r in reports {
            self.respond_info(&r, true);
        }
        Ok(())
    }

    // extruder.py ExtruderStepper

    /// The ExtruderStepper of an extruder or [extruder_stepper NAME] by
    /// its name (the mux value)
    pub fn es_key(&self, name: &str) -> Option<EsKey> {
        if self.extruder.as_ref().is_some_and(|e| e.name == name) {
            return Some(EsKey::Main);
        }
        self.extruder_steppers.iter().position(|e| e.name == name).map(EsKey::Extra)
    }

    pub fn es(&self, k: EsKey) -> &ExtruderStepper {
        match k {
            EsKey::Main => self.extruder.as_ref().unwrap(),
            EsKey::Extra(i) => &self.extruder_steppers[i],
        }
    }

    pub fn es_mut(&mut self, k: EsKey) -> &mut ExtruderStepper {
        match k {
            EsKey::Main => self.extruder.as_mut().unwrap(),
            EsKey::Extra(i) => &mut self.extruder_steppers[i],
        }
    }

    /// ExtruderStepper._set_pressure_advance of the extruder's stepper
    pub fn set_pressure_advance(&mut self, pressure_advance: f64, smooth_time: f64) -> CResult {
        self.set_pressure_advance_of(EsKey::Main, pressure_advance, smooth_time)
    }

    /// ExtruderStepper._set_pressure_advance
    pub fn set_pressure_advance_of(&mut self, k: EsKey, pressure_advance: f64, smooth_time: f64) -> CResult {
        let es = self.es(k);
        let mut old_smooth_time = es.smooth_time;
        if !py::truthy(es.pressure_advance) {
            old_smooth_time = 0.;
        }
        let mut new_smooth_time = smooth_time;
        if !py::truthy(pressure_advance) {
            new_smooth_time = 0.;
        }
        let sk = es.sk.clone();
        if new_smooth_time != old_smooth_time {
            // Need full kinematic flush to change the smooth time
            toolhead::flush_step_generation(self)?;
            sk.set_pressure_advance(0., pressure_advance, new_smooth_time);
            self.mh.th.check_step_generation_scan_windows();
        } else {
            let id = {
                let mut w = self.w.borrow_mut();
                let id = w.next_cb_id;
                w.next_cb_id += 1;
                w.pa_cbs.insert(id, (sk, pressure_advance, new_smooth_time));
                id
            };
            self.mh.th.register_lookahead_callback(id);
        }
        let es = self.es_mut(k);
        es.pressure_advance = pressure_advance;
        es.smooth_time = smooth_time;
        Ok(())
    }

    // extruder.ExtruderStepper.cmd_SYNC_EXTRUDER_MOTION
    fn cmd_sync_extruder_motion(&mut self, gcmd: &GCodeCommand, name: &str) -> CResult {
        let k = self.es_key(name).ok_or_else(|| cerr(format!("kiln-host: no extruder stepper '{name}'")))?;
        let ename = gcmd.get("MOTION_QUEUE", None)?.unwrap();
        self.extruder_sync_to(k, &ename)?;
        self.respond_info(&format!("Extruder '{name}' now syncing with '{ename}'"), true);
        Ok(())
    }

    // extruder.ExtruderStepper.sync_to_extruder(extruder_name)
    pub fn extruder_sync_to(&mut self, k: EsKey, extruder_name: &str) -> CResult {
        toolhead::flush_step_generation(self)?;
        let s = self.es(k).stepper;
        if extruder_name.is_empty() {
            self.w.borrow_mut().steppers[s].set_trapq(None);
            self.es_mut(k).motion_queue = None;
            self.mh.th.check_step_generation_scan_windows();
            return Ok(());
        }
        // lookup_object(name) must be a PrinterExtruder: kiln-host's one
        // ("extruder", the toolhead's)
        if extruder_name != "extruder" || self.mh.th.get_extruder().trapq().is_none() {
            return Err(cerr(format!("'{extruder_name}' is not a valid extruder.")));
        }
        let last_position = {
            let e = self.mh.th.get_extruder().as_any_mut();
            e.downcast_mut::<kiln_motion::extruder::PrinterExtruder>().map(|e| e.last_position).unwrap_or(0.)
        };
        let etq = self.mh.th.get_extruder().trapq().expect("extruder trapq");
        {
            let mut w = self.w.borrow_mut();
            let tq = w.trapqs[etq.0].clone();
            let st = &mut w.steppers[s];
            st.set_position([last_position, 0., 0.]);
            st.set_trapq(Some(tq));
        }
        self.es_mut(k).motion_queue = Some(extruder_name.to_string());
        self.mh.th.check_step_generation_scan_windows();
        Ok(())
    }

    // extruder.ExtruderStepper.cmd_SET_E_ROTATION_DISTANCE (the extruder's
    // name: the mux value, as its one registration)
    fn cmd_set_e_rotation_distance(&mut self, gcmd: &GCodeCommand, name: &str) -> CResult {
        let k = self.es_key(name).ok_or_else(|| cerr(format!("kiln-host: no extruder stepper '{name}'")))?;
        let s = self.es(k).stepper;
        let mut rotation_dist = match gcmd.get_float("DISTANCE", Some(None), Check::NONE)? {
            Some(mut rotation_dist) => {
                if rotation_dist == 0. {
                    return Err(cerr("Rotation distance can not be zero"));
                }
                let orig_invert_dir = self.w.borrow().steppers[s].orig_invert_dir;
                let mut next_invert_dir = orig_invert_dir;
                if rotation_dist < 0. {
                    next_invert_dir = !orig_invert_dir;
                    rotation_dist = -rotation_dist;
                }
                toolhead::flush_step_generation(self)?;
                let changed = {
                    let mut w = self.w.borrow_mut();
                    let st = &mut w.steppers[s];
                    st.set_rotation_distance(rotation_dist);
                    st.set_dir_inverted(next_invert_dir)
                };
                if changed {
                    // send_event("stepper:set_dir_inverted", stepper):
                    // TMCCommandHelper._handle_sync_mcu_pos
                    self.tmc_handle_sync_mcu_pos(s);
                }
                rotation_dist
            }
            None => self.w.borrow().steppers[s].rotation_dist,
        };
        let (invert_dir, orig_invert_dir) = {
            let w = self.w.borrow();
            (w.steppers[s].invert_dir, w.steppers[s].orig_invert_dir)
        };
        if invert_dir != orig_invert_dir {
            rotation_dist = -rotation_dist;
        }
        self.respond_info(&format!("Extruder '{name}' rotation distance set to {}", py::fmt_f(rotation_dist, 6)), true);
        Ok(())
    }

    /// cmd_default_SET_PRESSURE_ADVANCE / cmd_SET_PRESSURE_ADVANCE
    fn cmd_set_pressure_advance(&mut self, gcmd: &GCodeCommand) -> CResult {
        let k = match self.mux_value.as_deref() {
            None => EsKey::Main,
            Some(n) => self.es_key(n).ok_or_else(|| cerr(format!("kiln-host: no extruder stepper '{n}'")))?,
        };
        if self.mux_value.is_none() {
            // cmd_default_SET_PRESSURE_ADVANCE: the extruder stepper must
            // move on the toolhead extruder's trapq
            let s = self.extruder.as_ref().unwrap().stepper;
            let etq = self.mh.th.get_extruder().trapq().expect("extruder trapq");
            let w = self.w.borrow();
            let same = w.steppers[s].trapq.as_ref().is_some_and(|t| Rc::ptr_eq(t, &w.trapqs[etq.0]));
            if !same {
                return Err(cerr("Unable to infer active extruder stepper"));
            }
        }
        let es = self.es(k);
        let pressure_advance =
            gcmd.get_float("ADVANCE", Some(Some(es.pressure_advance)), Check::minval(0.))?.unwrap();
        let smooth_time = gcmd
            .get_float(
                "SMOOTH_TIME",
                Some(Some(es.smooth_time)),
                Check { minval: Some(Num::F(0.)), maxval: Some(Num::F(0.200)), ..Check::NONE },
            )?
            .unwrap();
        self.set_pressure_advance_of(k, pressure_advance, smooth_time)?;
        let msg = format!(
            "pressure_advance: {}\npressure_advance_smooth_time: {}",
            py::fmt_f(pressure_advance, 6),
            py::fmt_f(smooth_time, 6)
        );
        // printer.set_rollover_info(name, "%s: %s" % (name, msg)): logged
        log::info(&format!("{}: {msg}", self.es(k).name));
        self.respond_info(&msg, false);
        Ok(())
    }
}

const DISABLE_STALL_TIME: f64 = 0.100;

/// The Host is the reactor's root: every callback gets it, every pause
/// takes it
impl kiln_reactor::Root for Host {
    fn reactor(&self) -> &HostReactor {
        &self.reactor
    }
}

/// The toolhead's pauses: through the Host, no borrow of the toolhead held
impl ThHost for Host {
    fn th(&mut self) -> &mut ToolHead {
        &mut self.mh.th
    }
    fn pause(&mut self, waketime: f64) -> f64 {
        Host::pause(self, waketime)
    }
    fn as_any(&mut self) -> Option<&mut dyn std::any::Any> {
        Some(self)
    }
    // ad5x_envelope's kin.check_move wrapper
    fn check_move_extra(&mut self, mv: &kiln_motion::lookahead::Move) -> Result<(), kiln_motion::CommandError> {
        extras::ad5x_envelope::check_move(self, mv)
    }
}

impl MotionRoot for Host {
    fn gm(&mut self) -> &mut GCodeMove {
        &mut self.mh.gm
    }
}

/// not_ported_pause for the live link's waits
pub fn not_ported_pause_pub(e: &kiln_reactor::ReactorError) -> ! {
    not_ported_pause(e)
}

// ---- L ----
/// Live mode (live/): the private parts of the Host the live MCUs use
impl Host {
    /// The identified dictionary of MCU `i` (batch mode reads it from -d)
    pub fn live_set_parser(&mut self, i: usize, mp: MessageParser) {
        while self.parsers.len() <= i {
            self.parsers.push(MessageParser::new(""));
        }
        self.parsers[i] = mp;
    }
    /// MCU `i`'s config callbacks (the ported objects)
    pub fn live_gens(&self, i: usize) -> Vec<Gen> {
        self.gens.get(i).cloned().unwrap_or_default()
    }
    /// After klippy:connect the config callbacks are dropped
    pub fn live_drop_gens(&mut self) {
        self.gens = Vec::new();
    }
    /// klippy.py `_connect`'s ready part
    pub fn ready_pub(&mut self) {
        self.ready();
    }
    /// Printer.run's reactor (live: no batch "stuck" check)
    pub fn run_live(&mut self) {
        HostReactor::run(self);
    }
}
// ---- L end ----

/// A pause while pauses are disabled (reactor.py raises ReactorError: the
/// exception would end the command or callback): not ported
fn not_ported_pause(e: &kiln_reactor::ReactorError) -> ! {
    let m = format!("kiln-host: a pause while pauses are disabled ({e}) is not ported");
    log::error(&m);
    eprintln!("{m}");
    std::process::exit(3);
}

/// GCodeIO.m112_r: `^(?:[nN][0-9]+)?\s*[mM]112(?:\s|$)`
pub fn is_m112(line: &str) -> bool {
    let b = line.as_bytes();
    let mut i = 0;
    if i < b.len() && (b[i] == b'n' || b[i] == b'N') {
        let j = i + 1;
        let mut k = j;
        while k < b.len() && b[k].is_ascii_digit() {
            k += 1;
        }
        if k > j {
            i = k;
        }
    }
    let rest = &line[i..];
    let rest = rest.trim_start_matches(kiln_motion::py::is_space);
    let rb = rest.as_bytes();
    if rb.len() < 4 || !(rb[0] == b'm' || rb[0] == b'M') || &rb[1..4] != b"112" {
        return false;
    }
    match rest[4..].chars().next() {
        None => true,
        Some(c) => kiln_motion::py::is_space(c),
    }
}
