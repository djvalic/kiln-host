//! Raw declarations, by hand, matching klippy/chelper/__init__.py's cffi
//! `defs_*` (pyhelper, std, stepcompress, steppersync, itersolve, trapq and
//! every kinematics, trdispatch), plus the functions of
//! csrc/kiln_sq_shim.c. Left out: defs_serialqueue (rust/kiln-serial).
#![allow(non_camel_case_types)]

use std::ffi::{c_char, c_double, c_int, c_void};

macro_rules! opaque {
    ($($n:ident),*) => {$(
        #[repr(C)]
        pub struct $n {
            _p: [u8; 0],
            _m: core::marker::PhantomData<(*mut u8, core::marker::PhantomPinned)>,
        }
    )*};
}
opaque!(stepcompress, syncemitter, steppersync, steppersyncmgr, serialqueue,
        stepper_kinematics, trapq, trdispatch, trdispatch_mcu, fastreader,
        command_queue);

/// msgblock.h `struct clock_estimate`
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct clock_estimate {
    pub conv_clock: u64,
    pub conv_time: f64,
    pub est_freq: f64,
}

/// csrc/kiln_sq_shim.c: a trdispatch_mcu's serial side
#[repr(C)]
pub struct kiln_sq_trd {
    pub add_fastreader: unsafe extern "C" fn(ctx: *mut c_void, fr: *mut fastreader),
    pub rm_fastreader: unsafe extern "C" fn(ctx: *mut c_void, fr: *mut fastreader),
    pub get_clock_est: unsafe extern "C" fn(ctx: *mut c_void, ce: *mut clock_estimate),
    pub send_one: unsafe extern "C" fn(ctx: *mut c_void, msg: *const kiln_sq_msg),
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct pull_history_steps {
    pub first_clock: u64,
    pub last_clock: u64,
    pub start_position: i64,
    pub step_count: c_int,
    pub interval: c_int,
    pub add: c_int,
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct pull_move {
    pub print_time: f64,
    pub move_t: f64,
    pub start_v: f64,
    pub accel: f64,
    pub start_x: f64,
    pub start_y: f64,
    pub start_z: f64,
    pub x_r: f64,
    pub y_r: f64,
    pub z_r: f64,
}

/// csrc/kiln_sq_shim.c: one message of a steppersync batch.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct kiln_sq_msg {
    pub min_clock: u64,
    pub req_clock: u64,
    pub len: i32,
    pub msg: [u8; 64],
}

pub type kiln_sq_cb = unsafe extern "C" fn(ctx: *mut c_void, msgs: *const kiln_sq_msg, count: c_int);
pub type logging_cb = unsafe extern "C" fn(msg: *const c_char);

unsafe extern "C" {
    // defs_pyhelper
    pub fn set_python_logging_callback(func: Option<logging_cb>);
    pub fn get_monotonic() -> c_double;
    pub fn set_thread_name(name: *mut c_char) -> c_int;

    // defs_std
    pub fn free(p: *mut c_void);

    // defs_stepcompress
    pub fn stepcompress_fill(sc: *mut stepcompress, oid: u32, max_error: u32,
                             queue_step_msgtag: i32, set_next_step_dir_msgtag: i32);
    pub fn stepcompress_set_invert_sdir(sc: *mut stepcompress, invert_sdir: u32);
    pub fn stepcompress_reset(sc: *mut stepcompress, last_step_clock: u64) -> c_int;
    pub fn stepcompress_set_last_position(sc: *mut stepcompress, clock: u64,
                                          last_position: i64) -> c_int;
    pub fn stepcompress_find_past_position(sc: *mut stepcompress, clock: u64) -> i64;
    pub fn stepcompress_extract_old(sc: *mut stepcompress, p: *mut pull_history_steps,
                                    max: c_int, start_clock: u64, end_clock: u64) -> c_int;

    // defs_steppersync
    pub fn syncemitter_get_stepcompress(se: *mut syncemitter) -> *mut stepcompress;
    pub fn syncemitter_set_stepper_kinematics(se: *mut syncemitter, sk: *mut stepper_kinematics);
    pub fn syncemitter_get_stepper_kinematics(se: *mut syncemitter) -> *mut stepper_kinematics;
    pub fn syncemitter_queue_msg(se: *mut syncemitter, req_clock: u64, data: *mut u32, len: c_int);
    pub fn steppersync_alloc_syncemitter(ss: *mut steppersync, name: *mut c_char,
                                         alloc_stepcompress: c_int) -> *mut syncemitter;
    pub fn steppersync_setup_movequeue(ss: *mut steppersync, sq: *mut serialqueue, move_num: c_int);
    pub fn steppersync_set_time(ss: *mut steppersync, time_offset: f64, mcu_freq: f64);
    pub fn steppersyncmgr_alloc() -> *mut steppersyncmgr;
    pub fn steppersyncmgr_free(ssm: *mut steppersyncmgr);
    pub fn steppersyncmgr_alloc_steppersync(ssm: *mut steppersyncmgr) -> *mut steppersync;
    pub fn steppersyncmgr_gen_steps(ssm: *mut steppersyncmgr, flush_time: f64,
                                    gen_steps_time: f64, clear_history_time: f64)
                                    -> *mut syncemitter;

    // defs_itersolve
    pub fn itersolve_check_active(sk: *mut stepper_kinematics, flush_time: f64) -> f64;
    pub fn itersolve_is_active_axis(sk: *mut stepper_kinematics, axis: c_char) -> i32;
    pub fn itersolve_set_trapq(sk: *mut stepper_kinematics, tq: *mut trapq, step_dist: f64);
    pub fn itersolve_get_trapq(sk: *mut stepper_kinematics) -> *mut trapq;
    pub fn itersolve_calc_position_from_coord(sk: *mut stepper_kinematics,
                                              x: f64, y: f64, z: f64) -> f64;
    pub fn itersolve_set_position(sk: *mut stepper_kinematics, x: f64, y: f64, z: f64);
    pub fn itersolve_get_commanded_pos(sk: *mut stepper_kinematics) -> f64;
    pub fn itersolve_get_gen_steps_pre_active(sk: *mut stepper_kinematics) -> f64;
    pub fn itersolve_get_gen_steps_post_active(sk: *mut stepper_kinematics) -> f64;

    // defs_trapq
    pub fn trapq_alloc() -> *mut trapq;
    pub fn trapq_free(tq: *mut trapq);
    pub fn trapq_append(tq: *mut trapq, print_time: f64,
                        accel_t: f64, cruise_t: f64, decel_t: f64,
                        start_pos_x: f64, start_pos_y: f64, start_pos_z: f64,
                        axes_r_x: f64, axes_r_y: f64, axes_r_z: f64,
                        start_v: f64, cruise_v: f64, accel: f64);
    pub fn trapq_finalize_moves(tq: *mut trapq, print_time: f64, clear_history_time: f64);
    pub fn trapq_set_position(tq: *mut trapq, print_time: f64,
                              pos_x: f64, pos_y: f64, pos_z: f64);
    pub fn trapq_extract_old(tq: *mut trapq, p: *mut pull_move, max: c_int,
                             start_time: f64, end_time: f64) -> c_int;

    // defs_kin_*
    pub fn cartesian_stepper_alloc(axis: c_char) -> *mut stepper_kinematics;
    pub fn generic_cartesian_stepper_alloc(a_x: f64, a_y: f64, a_z: f64) -> *mut stepper_kinematics;
    pub fn generic_cartesian_stepper_set_coeffs(sk: *mut stepper_kinematics,
                                                a_x: f64, a_y: f64, a_z: f64);
    pub fn corexy_stepper_alloc(kind: c_char) -> *mut stepper_kinematics;
    pub fn corexz_stepper_alloc(kind: c_char) -> *mut stepper_kinematics;
    pub fn delta_stepper_alloc(arm2: f64, tower_x: f64, tower_y: f64) -> *mut stepper_kinematics;
    pub fn deltesian_stepper_alloc(arm2: f64, arm_x: f64) -> *mut stepper_kinematics;
    pub fn polar_stepper_alloc(kind: c_char) -> *mut stepper_kinematics;
    pub fn rotary_delta_stepper_alloc(shoulder_radius: f64, shoulder_height: f64,
                                      angle: f64, upper_arm: f64, lower_arm: f64)
                                      -> *mut stepper_kinematics;
    pub fn winch_stepper_alloc(anchor_x: f64, anchor_y: f64, anchor_z: f64) -> *mut stepper_kinematics;

    // defs_kin_extruder
    pub fn extruder_stepper_alloc() -> *mut stepper_kinematics;
    pub fn extruder_stepper_free(sk: *mut stepper_kinematics);
    pub fn extruder_set_pressure_advance(sk: *mut stepper_kinematics, print_time: f64,
                                         pressure_advance: f64, smooth_time: f64);

    // defs_kin_shaper
    pub fn input_shaper_set_shaper_params(sk: *mut stepper_kinematics, axis: c_char,
                                          n: c_int, a: *mut f64, t: *mut f64) -> c_int;
    pub fn input_shaper_set_sk(sk: *mut stepper_kinematics, orig_sk: *mut stepper_kinematics) -> c_int;
    pub fn input_shaper_update_sk(sk: *mut stepper_kinematics);
    pub fn input_shaper_alloc() -> *mut stepper_kinematics;

    // defs_kin_idex
    pub fn dual_carriage_set_sk(sk: *mut stepper_kinematics, orig_sk: *mut stepper_kinematics);
    pub fn dual_carriage_set_transform(sk: *mut stepper_kinematics, axis: c_char,
                                       scale: f64, offs: f64) -> c_int;
    pub fn dual_carriage_alloc() -> *mut stepper_kinematics;

    // defs_trdispatch
    pub fn trdispatch_start(td: *mut trdispatch, dispatch_reason: u32);
    pub fn trdispatch_stop(td: *mut trdispatch);
    pub fn trdispatch_alloc() -> *mut trdispatch;
    pub fn trdispatch_mcu_alloc(td: *mut trdispatch, sq: *mut serialqueue, cq: *mut command_queue,
                                trsync_oid: u32, set_timeout_msgtag: u32, trigger_msgtag: u32,
                                state_msgtag: u32) -> *mut trdispatch_mcu;
    pub fn trdispatch_mcu_setup(tdm: *mut trdispatch_mcu, last_status_clock: u64, expire_clock: u64,
                                expire_ticks: u64, min_extend_ticks: u64);

    // csrc/kiln_sq_shim.c
    pub fn kiln_sq_alloc(cb: kiln_sq_cb, ctx: *mut c_void) -> *mut serialqueue;
    pub fn kiln_sq_alloc_trd(trd: *const kiln_sq_trd, ctx: *mut c_void) -> *mut serialqueue;
    pub fn kiln_sq_free(sq: *mut serialqueue);
    pub fn kiln_fr_prefix(fr: *mut fastreader, prefix: *mut u8) -> c_int;
    pub fn kiln_fr_call(fr: *mut fastreader, eventtime: f64, data: *mut u8, len: c_int);
}
