#!/usr/bin/env python3
# Equivalence vectors for rust/kiln-chelper: runs fixed motion scenarios
# through the pinned klippy's own chelper (cffi, built by chelper's own
# get_ffi() with klippy's flags) and writes every input and output.
#
# usage: $KILN_EDGE_CACHE/venv/bin/python -I rust/kiln-chelper/tests/gen_vectors.py
#   env KILN_CHELPER_KLIPPER: the checkout (default $KILN_EDGE_CACHE/klipper,
#   KILN_EDGE_CACHE default ~/.cache/kiln-edge)
#
# Writes tests/data/vectors.json (scenarios: ops with their inputs as
# exact double bits and klippy's outputs) and ../chelper-source.txt
# (Klipper commit, patch hash, sha256 of each chelper source), which
# build.rs checks so the Rust side is built from the same C.
#
# Messages: steppersync's batches go to a real serialqueue in klippy's
# batch-file mode (one per MCU, one command queue each, so FIFO); the
# payloads of the written blocks, concatenated, are the message bytes.
import hashlib, importlib.util, json, math, os, random, shutil, struct, sys
import tempfile, time

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
CRATE = os.path.dirname(HERE)
KLIPPER = os.environ.get('KILN_CHELPER_KLIPPER', os.path.join(
    os.environ.get('KILN_EDGE_CACHE', os.path.expanduser('~/.cache/kiln-edge')), 'klipper'))
KLIPPY = os.path.join(KLIPPER, 'klippy')

# Same lists as build.rs
SOURCES = ['pyhelper.c', 'stepcompress.c', 'steppersync.c', 'itersolve.c',
           'trapq.c', 'msgblock.c', 'kin_cartesian.c', 'kin_delta.c',
           'kin_deltesian.c', 'kin_polar.c', 'kin_rotary_delta.c',
           'kin_winch.c', 'kin_extruder.c', 'kin_shaper.c', 'kin_idex.c',
           'trdispatch.c']
HEADERS = ['compiler.h', 'list.h', 'serialqueue.h', 'stepcompress.h',
           'steppersync.h', 'itersolve.h', 'pyhelper.h', 'trapq.h',
           'pollreactor.h', 'msgblock.h']

# AD5X: mainboard and eboard at 144 MHz, the FLASHED dictionary's tags
MCU_FREQ = 144000000.
TAG_RESET, TAG_DIR, TAG_STEP = 20, 21, 22
MAX_STEPCOMPRESS_ERROR = 0.000025
MOVE_NUM = 500
BATCH = 0.700 - 0.450       # motion_queuing BGFLUSH_SG_HIGH - _LOW
STEPCOMPRESS_FLUSH_TIME = 0.050
SDS_CHECK_TIME = 0.001


def fbits(x):
    return '%016x' % struct.unpack('<Q', struct.pack('<d', float(x)))[0]


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


# --- klippy's chelper (a scratch copy, so the checkout stays read only) ----
TMP = tempfile.mkdtemp(prefix='kiln-chelper-')
shutil.copytree(os.path.join(KLIPPY, 'chelper'), os.path.join(TMP, 'chelper'))
sys.path.insert(0, TMP)
import chelper  # noqa: E402
ffi, lib = chelper.get_ffi()
sys.path.append(KLIPPY)    # mathutil and its queuelogger (after TMP's chelper)
shaper_defs = load_module('shaper_defs',
                          os.path.join(KLIPPY, 'extras', 'shaper_defs.py'))


class Runner:
    """Executes ops on klippy's chelper and records them with outputs."""
    def __init__(self, name, mcus):
        self.name = name
        self.ops = []
        self.ssm = ffi.gc(lib.steppersyncmgr_alloc(), lib.steppersyncmgr_free)
        self.mcus = {}
        self.objs = {}
        self.se_names = {}
        self.trapqs = []
        self.sks = {}
        self.last_flush = self.last_sg = 0.
        self.kin_flush_delay = SDS_CHECK_TIME
        for m in mcus:
            ss = lib.steppersyncmgr_alloc_steppersync(self.ssm)
            self.mcus[m] = [ss, None, None, None]
        self.mcu_list = list(mcus)

    def connect(self):
        # mcu connect: motion_queuing.setup_mcu_movequeue (after the
        # steppers exist, so set_time reaches their stepcompress)
        for m, st in self.mcus.items():
            ss = st[0]
            fd, path = tempfile.mkstemp(prefix=m + '-', dir=TMP)
            sq = lib.serialqueue_alloc(fd, b'f', 0, m.encode())
            lib.serialqueue_set_clock_est(sq, 1000000000000.,
                                          lib.get_monotonic(), 0)
            lib.steppersync_setup_movequeue(ss, sq, MOVE_NUM)
            st[1:] = [sq, fd, path]
            self.op({'op': 'movequeue', 'mcu': m, 'move_num': MOVE_NUM})
            self.set_time(m, 0., MCU_FREQ)

    def op(self, d):
        self.ops.append(d)
        return d

    # --- setup ---
    def trapq(self, tid):
        tq = ffi.gc(lib.trapq_alloc(), lib.trapq_free)
        self.objs[tid] = tq
        self.trapqs.append(tid)
        self.op({'op': 'trapq_alloc', 'id': tid})

    def stepper(self, sid, mcu, oid, invert=0):
        ss = self.mcus[mcu][0]
        se = lib.steppersync_alloc_syncemitter(ss, sid.encode()[:15], 1)
        sc = lib.syncemitter_get_stepcompress(se)
        max_err = int(MAX_STEPCOMPRESS_ERROR * MCU_FREQ)
        lib.stepcompress_fill(sc, oid, max_err, TAG_STEP, TAG_DIR)
        lib.stepcompress_set_invert_sdir(sc, invert)
        self.objs[sid] = (se, sc, oid)
        self.se_names[se] = sid
        self.op({'op': 'se_alloc', 'id': sid, 'mcu': mcu, 'oid': oid,
                 'max_error': max_err, 'step_tag': TAG_STEP,
                 'dir_tag': TAG_DIR, 'invert': invert})

    def sk(self, kid, kind, *args):
        if kind == 'cartesian':
            # Klipper v0.14: one cartesian_stepper_alloc(a_x, a_y, a_z) for
            # cartesian, corexy and generic cartesian axes
            sk = ffi.gc(lib.cartesian_stepper_alloc(*args), lib.free)
            enc = [fbits(a) for a in args]
        elif kind == 'extruder':
            sk = ffi.gc(lib.extruder_stepper_alloc(),
                        lib.extruder_stepper_free)
            enc = []
        elif kind == 'input_shaper':
            sk = ffi.gc(lib.input_shaper_alloc(), lib.free)
            enc = []
        else:
            raise ValueError(kind)
        self.objs[kid] = sk
        self.sks[kid] = sk
        self.op({'op': 'sk_alloc', 'id': kid, 'kind': kind, 'args': enc})

    def se_set_sk(self, sid, kid):
        lib.syncemitter_set_stepper_kinematics(self.objs[sid][0],
                                               self.objs[kid])
        self.op({'op': 'se_set_sk', 'se': sid, 'sk': kid})

    def set_trapq(self, kid, tid, step_dist):
        tq = self.objs[tid] if tid else ffi.NULL
        lib.itersolve_set_trapq(self.objs[kid], tq, step_dist)
        self.op({'op': 'set_trapq', 'sk': kid, 'tq': tid,
                 'step_dist': fbits(step_dist)})

    def shaper_set_sk(self, kid, orig):
        r = lib.input_shaper_set_sk(self.objs[kid], self.objs[orig])
        self.op({'op': 'shaper_set_sk', 'sk': kid, 'orig': orig, 'out': r})

    def shaper_params(self, kid, axis, A, T):
        r = lib.input_shaper_set_shaper_params(self.objs[kid], axis.encode(),
                                               len(A), list(A), list(T))
        self.op({'op': 'shaper_params', 'sk': kid, 'axis': axis,
                 'A': [fbits(a) for a in A], 'T': [fbits(t) for t in T],
                 'out': r})

    def shaper_update(self, kid):
        lib.input_shaper_update_sk(self.objs[kid])
        self.op({'op': 'shaper_update', 'sk': kid})

    def pa(self, kid, print_time, pa, smooth):
        lib.extruder_set_pressure_advance(self.objs[kid], print_time, pa,
                                          smooth)
        self.op({'op': 'pa', 'sk': kid, 'print_time': fbits(print_time),
                 'pa': fbits(pa), 'smooth': fbits(smooth)})

    def set_time(self, mcu, offset, freq):
        lib.steppersync_set_time(self.mcus[mcu][0], offset, freq)
        self.op({'op': 'set_time', 'mcu': mcu, 'offset': fbits(offset),
                 'freq': fbits(freq)})

    def invert(self, sid, v):
        lib.stepcompress_set_invert_sdir(self.objs[sid][1], v)
        self.op({'op': 'invert', 'se': sid, 'v': v})

    def reset(self, sid, clock):
        # stepper.note_homing_end: stepcompress_reset + reset_step_clock
        se, sc, oid = self.objs[sid]
        r = lib.stepcompress_reset(sc, clock)
        data = [TAG_RESET, oid, clock & 0xffffffff]
        lib.syncemitter_queue_msg(se, clock, data, len(data))
        self.op({'op': 'reset', 'se': sid, 'clock': clock, 'data': data,
                 'out': r})

    def set_last_position(self, sid, clock, pos):
        r = lib.stepcompress_set_last_position(self.objs[sid][1], clock, pos)
        self.op({'op': 'set_last_position', 'se': sid, 'clock': clock,
                 'pos': pos, 'out': r})

    def sk_set_position(self, kid, xyz):
        lib.itersolve_set_position(self.objs[kid], *xyz)
        self.op({'op': 'sk_set_position', 'sk': kid,
                 'xyz': [fbits(v) for v in xyz]})

    def tq_set_position(self, tid, print_time, xyz):
        lib.trapq_set_position(self.objs[tid], print_time, *xyz)
        self.op({'op': 'tq_set_position', 'tq': tid,
                 'print_time': fbits(print_time),
                 'xyz': [fbits(v) for v in xyz]})

    # --- motion ---
    def append(self, tid, pt, accel_t, cruise_t, decel_t, start, axes_r,
               start_v, cruise_v, accel):
        args = [pt, accel_t, cruise_t, decel_t] + list(start) + list(axes_r) \
            + [start_v, cruise_v, accel]
        lib.trapq_append(self.objs[tid], *args)
        self.op({'op': 'append', 'tq': tid, 'args': [fbits(a) for a in args]})

    def gen_steps(self, flush_time, sg_time, clear=0.):
        ret = lib.steppersyncmgr_gen_steps(self.ssm, flush_time, sg_time,
                                           clear)
        out = None if ret == ffi.NULL else self.se_names.get(ret, '?')
        self.op({'op': 'gen_steps', 'flush': fbits(flush_time),
                 'gen': fbits(sg_time), 'clear': fbits(clear), 'out': out})
        if out is not None:
            raise RuntimeError('%s: step generation failed on %s'
                               % (self.name, out))

    def finalize(self, tid, print_time, clear=0.):
        lib.trapq_finalize_moves(self.objs[tid], print_time, clear)
        self.op({'op': 'finalize', 'tq': tid, 'print_time': fbits(print_time),
                 'clear': fbits(clear)})

    def advance(self, flush_time, sg_time=0.):
        # motion_queuing._advance_flush_time (clear_history 0: keep it all)
        flush_time = max(flush_time, self.last_flush,
                         sg_time - STEPCOMPRESS_FLUSH_TIME)
        sg_time = max(sg_time, self.last_sg, flush_time)
        self.gen_steps(flush_time, sg_time)
        self.last_flush, self.last_sg = flush_time, sg_time
        for tid in self.trapqs:
            self.finalize(tid, sg_time - self.kin_flush_delay)

    def flush_until(self, t):
        # _flush_handler_debug: step generation in fixed batches
        while self.last_sg + BATCH < t:
            self.advance(0., self.last_sg + BATCH)

    def flush_all(self, end_time):
        self.flush_until(end_time)
        self.advance(end_time + self.kin_flush_delay + 0.250)

    def scan_windows(self):
        # check_step_generation_scan_windows, recorded as queries
        d = SDS_CHECK_TIME
        for kid in self.sks:
            pre, post = self.q_prepost(kid)
            d = max(d, pre, post)
        self.kin_flush_delay = d

    # --- queries (recorded outputs) ---
    def q_prepost(self, kid):
        sk = self.objs[kid]
        pre = lib.itersolve_get_gen_steps_pre_active(sk)
        post = lib.itersolve_get_gen_steps_post_active(sk)
        self.op({'op': 'q_prepost', 'sk': kid, 'out': [fbits(pre), fbits(post)]})
        return pre, post

    def q_commanded(self, kid):
        v = lib.itersolve_get_commanded_pos(self.objs[kid])
        self.op({'op': 'q_commanded', 'sk': kid, 'out': fbits(v)})

    def q_active(self, kid, t):
        v = lib.itersolve_check_active(self.objs[kid], t)
        self.op({'op': 'q_active', 'sk': kid, 't': fbits(t), 'out': fbits(v)})

    def q_axis(self, kid):
        out = [lib.itersolve_is_active_axis(self.objs[kid], a.encode())
               for a in 'xyz']
        self.op({'op': 'q_axis', 'sk': kid, 'out': out})

    def q_calc(self, kid, xyz):
        v = lib.itersolve_calc_position_from_coord(self.objs[kid], *xyz)
        self.op({'op': 'q_calc', 'sk': kid, 'xyz': [fbits(c) for c in xyz],
                 'out': fbits(v)})

    def q_past(self, sid, clock):
        v = lib.stepcompress_find_past_position(self.objs[sid][1], clock)
        self.op({'op': 'q_past', 'se': sid, 'clock': clock, 'out': int(v)})

    def q_history(self, sid, start, end, mx=100000):
        data = ffi.new('struct pull_history_steps[]', mx)
        n = lib.stepcompress_extract_old(self.objs[sid][1], data, mx,
                                         start, end)
        out = [[d.first_clock, d.last_clock, d.start_position, d.step_count,
                d.interval, d.add] for d in data[0:n]]
        self.op({'op': 'q_history', 'se': sid, 'start': start, 'end': end,
                 'max': mx, 'out': out})
        return out

    def q_trapq(self, tid, start, end, mx=100000):
        data = ffi.new('struct pull_move[]', mx)
        n = lib.trapq_extract_old(self.objs[tid], data, mx, start, end)
        out = [[fbits(getattr(m, f)) for f in (
            'print_time', 'move_t', 'start_v', 'accel', 'start_x', 'start_y',
            'start_z', 'x_r', 'y_r', 'z_r')] for m in data[0:n]]
        self.op({'op': 'q_trapq', 'tq': tid, 'start': fbits(start),
                 'end': fbits(end), 'max': mx, 'out': out})

    def finish(self):
        # Let each serialqueue thread write out, then read the blocks back
        msgs = {}
        for m, (ss, sq, fd, path) in self.mcus.items():
            last = -1
            for _ in range(100):
                time.sleep(0.05)
                size = os.path.getsize(path)
                if size == last:
                    break
                last = size
            lib.serialqueue_exit(sq)
            lib.serialqueue_free(sq)
            os.close(fd)
            with open(path, 'rb') as f:
                raw = f.read()
            payload, count = parse_blocks(raw)
            msgs[m] = {'hex': payload.hex(), 'bytes': len(payload),
                       'messages': count}
        return {'name': self.name, 'mcus': self.mcu_list, 'ops': self.ops,
                'messages': msgs}


def parse_blocks(raw):
    out = bytearray()
    count = 0
    i = 0
    while i < len(raw):
        n = raw[i]
        blk = raw[i:i + n]
        if n < 5 or len(blk) != n or blk[-1] != 0x7e:
            raise RuntimeError('bad block at %d' % i)
        payload = blk[2:-3]
        out += payload
        # count messages: VLQ ints; tag 20/21: 3 ints, 22: 5 ints
        j, ints = 0, []
        while j < len(payload):
            v = 0
            c = payload[j]
            v = c & 0x7f
            if (c & 0x60) == 0x60:
                v |= -0x20
            while c & 0x80:
                j += 1
                c = payload[j]
                v = (v << 7) | (c & 0x7f)
            j += 1
            ints.append(v)
        k = 0
        while k < len(ints):
            k += 5 if ints[k] == TAG_STEP else 3
            count += 1
        i += n
    return bytes(out), count


# --- move generation ---------------------------------------------------------
def plan(dist, start_v, cruise_v, end_v, accel):
    """Toolhead Move.set_junction for one move (end_v clipped to what the
    move can reach)."""
    sv2 = start_v ** 2
    ev2 = min(end_v ** 2, sv2 + 2. * accel * dist)
    sv2 = min(sv2, ev2 + 2. * accel * dist)
    cv2 = min(cruise_v ** 2, (sv2 + ev2) * .5 + accel * dist)
    cv2 = max(cv2, sv2, ev2)
    half_inv_accel = .5 / accel
    accel_d = (cv2 - sv2) * half_inv_accel
    decel_d = (cv2 - ev2) * half_inv_accel
    cruise_d = max(dist - accel_d - decel_d, 0.)
    sv, cv, ev = math.sqrt(sv2), math.sqrt(cv2), math.sqrt(ev2)
    accel_t = accel_d / ((sv + cv) * 0.5) if accel_d else 0.
    cruise_t = cruise_d / cv
    decel_t = decel_d / ((ev + cv) * 0.5) if decel_d else 0.
    return accel_t, cruise_t, decel_t, sv, cv, ev


SQUARE_CORNER_VELOCITY = 25.     # AD5X [printer]


class Toolhead:
    """Appends moves like toolhead.py (and extruder.py for E). One move of
    lookahead: a move is appended once the next one fixes its junction
    speed (toolhead.py's junction deviation formula with the AD5X's
    square_corner_velocity, capped so the next move can still stop), so
    the velocity never jumps at a corner."""
    def __init__(self, r, tq, etq=None, start=(110., 110., 10.), t0=1.0):
        self.r, self.tq, self.etq = r, tq, etq
        self.pos = list(start)      # end of the last move given (pending too)
        self.e = 0.
        self.t = t0                 # end of the last move appended
        self.v = 0.
        self.pending = None

    def move(self, to, speed, accel, end_v=0., e=0.):
        start = list(self.pos)
        d = [to[i] - start[i] for i in range(3)]
        dist = math.sqrt(sum(x * x for x in d))
        if dist < 1e-9:
            if not e:
                return
            # extrude-only move (retract/unretract): E is the move axis,
            # not a kinematic move (toolhead.py skips its trapq)
            self.emit(0.)
            dist = abs(e)
            accel_t, cruise_t, decel_t, sv, cv, ev = plan(
                dist, 0., speed, 0., accel)
            self.append_e(accel_t, cruise_t, decel_t, self.e, e / dist,
                          sv, cv, accel, False)
            self.t += accel_t + cruise_t + decel_t
            self.e += e
            self.after()
            return
        m = {'start': start, 'axes_r': [x / dist for x in d], 'dist': dist,
             'speed': speed, 'accel': accel, 'end_v': end_v, 'e': e,
             'e0': self.e, 'xy': bool(d[0] or d[1])}
        if self.pending is not None:
            p = self.pending
            vj2 = min(p['end_v'] ** 2, p['speed'] ** 2, speed ** 2,
                      2. * accel * dist, self.junction_v2(p, m))
            self.emit(vj2)
        self.pending = m
        self.pos = list(to)
        self.e += e

    @staticmethod
    def junction_v2(p, m):
        cos_theta = -sum(a * b for a, b in zip(p['axes_r'], m['axes_r']))
        sin_d2 = math.sqrt(max(0.5 * (1.0 - cos_theta), 0.))
        cos_d2 = math.sqrt(max(0.5 * (1.0 + cos_theta), 0.))
        one_minus = 1. - sin_d2
        if one_minus > 0. and cos_d2 > 0.:
            accel = min(p['accel'], m['accel'])
            jd = SQUARE_CORNER_VELOCITY ** 2 * (math.sqrt(2.) - 1.) / accel
            return sin_d2 / one_minus * jd * accel
        return float('inf') if cos_d2 <= 0. else 0.

    def emit(self, end_v2):
        p, self.pending = self.pending, None
        if p is None:
            return
        accel_t, cruise_t, decel_t, sv, cv, ev = plan(
            p['dist'], self.v, p['speed'], math.sqrt(end_v2), p['accel'])
        self.r.append(self.tq, self.t, accel_t, cruise_t, decel_t,
                      p['start'], p['axes_r'], sv, cv, p['accel'])
        if self.etq is not None:
            er = p['e'] / p['dist']
            self.append_e(accel_t, cruise_t, decel_t, p['e0'], er, sv, cv,
                          p['accel'], er > 0. and p['xy'])
        self.v = ev
        self.t += accel_t + cruise_t + decel_t
        self.after()

    def after(self):
        self.r.flush_until(self.t - 0.5)

    def append_e(self, accel_t, cruise_t, decel_t, e0, er, sv, cv, accel,
                 can_pa):
        self.r.append(self.etq, self.t, accel_t, cruise_t, decel_t,
                      (e0, 0., 0.), (1., 1. if can_pa else 0., 0.),
                      sv * er, cv * er, accel * er)

    def dwell(self, t):
        self.emit(0.)
        self.v = 0.
        self.t += t

    def stop(self):
        self.emit(0.)
        self.v = 0.

    def flush_all(self):
        # toolhead.flush_step_generation; later moves start where step
        # generation can restart (motion_queuing.calc_step_gen_restart)
        self.stop()
        self.r.flush_all(self.t)
        self.t = max(self.t, self.r.last_sg + self.r.kin_flush_delay)


def xy_mix(th, rnd, n, max_v=600., accel=20000.):
    """Random XY moves: long fast, short, tiny, slow, reversals, axis-only
    (CoreXY: one motor still) and diagonals; some junctions not stopped."""
    for i in range(n):
        kind = rnd.choice(['long', 'long', 'short', 'tiny', 'slow', 'xonly',
                           'yonly', 'diag', 'reverse'])
        x, y, z = th.pos
        if kind == 'long':
            to = (rnd.uniform(5, 215), rnd.uniform(5, 215), z)
            v = rnd.uniform(150, max_v)
        elif kind == 'short':
            to = (x + rnd.uniform(-3, 3), y + rnd.uniform(-3, 3), z)
            v = rnd.uniform(50, 300)
        elif kind == 'tiny':
            to = (x + rnd.uniform(-0.05, 0.05), y + rnd.uniform(-0.05, 0.05), z)
            v = rnd.uniform(5, 100)
        elif kind == 'slow':
            to = (x + rnd.uniform(-2, 2), y + rnd.uniform(-2, 2), z)
            v = rnd.uniform(0.2, 5)
        elif kind == 'xonly':
            to = (rnd.uniform(5, 215), y, z)
            v = rnd.uniform(50, max_v)
        elif kind == 'yonly':
            to = (x, rnd.uniform(5, 215), z)
            v = rnd.uniform(50, max_v)
        elif kind == 'diag':
            dd = rnd.uniform(-40, 40)
            to = (x + dd, y + rnd.choice([dd, -dd]), z)
            v = rnd.uniform(50, max_v)
        else:
            to = (x - rnd.uniform(0.5, 10), y - rnd.uniform(0.5, 10), z)
            v = rnd.uniform(20, 200)
        to = (min(max(to[0], 1.), 219.), min(max(to[1], 1.), 219.), to[2])
        end_v = rnd.choice([0., 0., v * 0.3, v * 0.7, 5.])
        th.move(to, v, accel, end_v)
        if rnd.random() < 0.08:
            th.dwell(rnd.uniform(0.01, 1.5))


def arc(th, cx, cy, r, segs, v, accel, e_per_mm=0.):
    x0, y0, z = th.pos
    a0 = math.atan2(y0 - cy, x0 - cx)
    for i in range(1, segs + 1):
        a = a0 + 2 * math.pi * i / segs
        to = (cx + r * math.cos(a), cy + r * math.sin(a), z)
        seg = math.hypot(to[0] - th.pos[0], to[1] - th.pos[1])
        th.move(to, v, accel, v if i < segs else 0., e=seg * e_per_mm)


def shaper_AT(name, freq, damping=shaper_defs.DEFAULT_DAMPING_RATIO):
    return shaper_defs.init_shaper(name, freq, damping)


# --- scenarios ---------------------------------------------------------------
XY_STEP = 40. / (200 * 16)          # rotation_distance 40, 16 microsteps
Z_STEP = 8. / (200 * 16)
E_STEP = 4.39185 / (200 * 16)


def common_queries(r, kids, sids, t_end):
    for kid in kids:
        r.q_commanded(kid)
        r.q_axis(kid)
        for t in (0.5, 1.0, 2.0, t_end * 0.5, t_end):
            r.q_active(kid, t)
        for xyz in ((0., 0., 0.), (110., 110., 10.), (-3.25, 217.5, 0.125)):
            r.q_calc(kid, xyz)
    for sid in sids:
        hist = r.q_history(sid, 0, 1 << 62)
        clocks = [0, int(1.0 * MCU_FREQ)]
        for h in hist[::max(1, len(hist) // 25)]:
            clocks += [h[0], h[1], (h[0] + h[1]) // 2, h[1] + 1]
        for c in clocks:
            r.q_past(sid, c)
        r.q_history(sid, int(2.0 * MCU_FREQ), int(4.0 * MCU_FREQ))
        r.q_history(sid, 0, 1 << 62, mx=7)


# cartesian.py (v0.14): the coefficients of each axis
AXIS_COEFFS = {'x': (1., 0., 0.), 'y': (0., 1., 0.), 'z': (0., 0., 1.)}


def scen_cartesian():
    r = Runner('cartesian', ['mcu'])
    r.trapq('tq')
    for sid, axis, oid, sd, inv in (('stepper_x', 'x', 0, XY_STEP, 0),
                                    ('stepper_y', 'y', 1, XY_STEP, 1),
                                    ('stepper_z', 'z', 2, Z_STEP, 0)):
        r.stepper(sid, 'mcu', oid, inv)
        r.sk('sk_' + axis, 'cartesian', *AXIS_COEFFS[axis])
        r.se_set_sk(sid, 'sk_' + axis)
        r.set_trapq('sk_' + axis, 'tq', sd)
        r.sk_set_position('sk_' + axis, (110., 110., 10.))
    r.connect()
    r.scan_windows()
    th = Toolhead(r, 'tq')
    rnd = random.Random(1)
    xy_mix(th, rnd, 60)
    for zt in (12., 9.8, 10.2, 10.):    # Z moves, max_z_accel 500
        th.move((th.pos[0], th.pos[1], zt), 25., 500.)
    th.move((th.pos[0], th.pos[1], 10.04), 5., 500.)    # one layer step
    arc(th, 110., 110., 30., 72, 120., 5000.)
    th.move((th.pos[0] + 0.2, th.pos[1], 10.), 0.05, 1000.)  # very slow
    xy_mix(th, rnd, 40)
    th.flush_all()
    common_queries(r, ['sk_x', 'sk_y', 'sk_z'],
                   ['stepper_x', 'stepper_y', 'stepper_z'], th.t)
    r.q_trapq('tq', 0., 1e9)
    r.q_trapq('tq', 2.0, 3.0)
    return r.finish()


def setup_corexy(r, shaper=None):
    r.trapq('tq')
    # corexy.py (v0.14): stepper_x (1, 1, 0), stepper_y (1, -1, 0)
    for sid, coeffs, oid, inv in (('stepper_x', (1., 1., 0.), 0, 0),
                                  ('stepper_y', (1., -1., 0.), 1, 1)):
        k = 'sk_' + sid[-1]
        r.stepper(sid, 'mcu', oid, inv)
        r.sk(k, 'cartesian', *coeffs)
        r.se_set_sk(sid, k)
        r.set_trapq(k, 'tq', XY_STEP)
        r.sk_set_position(k, (110., 110., 10.))
    r.stepper('stepper_z', 'mcu', 2, 0)
    r.sk('sk_z', 'cartesian', *AXIS_COEFFS['z'])
    r.se_set_sk('stepper_z', 'sk_z')
    r.set_trapq('sk_z', 'tq', Z_STEP)
    r.sk_set_position('sk_z', (110., 110., 10.))
    kids = ['sk_x', 'sk_y', 'sk_z']
    if shaper:
        # input_shaper._get_input_shaper_stepper_kinematics + set params
        kids = []
        for s in 'xyz':
            k, isk = 'sk_' + s, 'is_' + s
            r.sk(isk, 'input_shaper')
            r.se_set_sk('stepper_' + s, isk)
            r.set_trapq(isk, 'tq', Z_STEP if s == 'z' else XY_STEP)
            r.shaper_set_sk(isk, k)
            r.sk_set_position(isk, (110., 110., 10.))
            for axis in 'xyz':
                A, T = shaper.get(axis, ([], []))
                r.shaper_params(isk, axis, A, T)
            kids += [k, isk]
    return kids


def scen_corexy():
    r = Runner('corexy_ad5x', ['mcu'])
    kids = setup_corexy(r)
    r.connect()
    r.scan_windows()
    th = Toolhead(r, 'tq')
    rnd = random.Random(2)
    xy_mix(th, rnd, 120)
    arc(th, 100., 120., 15., 48, 250., 20000.)
    th.move((th.pos[0], th.pos[1], 10.2), 25., 500.)
    xy_mix(th, rnd, 30)
    th.flush_all()
    common_queries(r, kids, ['stepper_x', 'stepper_y', 'stepper_z'], th.t)
    r.q_trapq('tq', 0., 1e9)
    return r.finish()


def scen_shaper(name):
    # AD5X: [input_shaper] mzv, shaper_freq_x 60.4, shaper_freq_y 55.0
    # (zv and ei at the same frequencies), damping_ratio 0.1
    shaper = {'x': shaper_AT(name, 60.4), 'y': shaper_AT(name, 55.0)}
    r = Runner('shaper_' + name, ['mcu'])
    kids = setup_corexy(r, shaper)
    r.connect()
    r.scan_windows()
    th = Toolhead(r, 'tq')
    rnd = random.Random(3)
    xy_mix(th, rnd, 80, max_v=400.)
    arc(th, 110., 110., 20., 60, 200., 10000.)
    # disable then re-enable X shaping (SET_INPUT_SHAPER SHAPER_FREQ_X=0)
    th.flush_all()
    for s in 'xy':
        r.shaper_params('is_' + s, 'x', [], [])
        r.shaper_update('is_' + s)
    r.scan_windows()
    xy_mix(th, rnd, 15, max_v=400.)
    th.flush_all()
    for s in 'xy':
        A, T = shaper['x']
        r.shaper_params('is_' + s, 'x', A, T)
        r.shaper_update('is_' + s)
    r.scan_windows()
    xy_mix(th, rnd, 15, max_v=400.)
    th.flush_all()
    common_queries(r, kids, ['stepper_x', 'stepper_y', 'stepper_z'], th.t)
    return r.finish()


def scen_print():
    # Two MCUs as on the AD5X: XY(Z) on the mainboard, extruder on the
    # eboard, extruder trapq with pressure advance 0.04 / 0.040 s
    r = Runner('ad5x_print_pa', ['mcu', 'eboard'])
    kids = setup_corexy(r)
    r.trapq('etq')
    r.stepper('extruder', 'eboard', 0, 1)
    r.sk('sk_e', 'extruder')
    r.se_set_sk('extruder', 'sk_e')
    r.set_trapq('sk_e', 'etq', E_STEP)
    r.sk_set_position('sk_e', (0., 0., 0.))
    r.pa('sk_e', 0., 0.04, 0.040)
    r.connect()
    r.scan_windows()
    th = Toolhead(r, 'tq', 'etq')
    rnd = random.Random(4)
    epm = 0.4 * 0.2 / (math.pi * 0.875 ** 2)      # 0.4 x 0.2 mm line
    # perimeters: squares with corners, not stopped at every junction
    for k in range(3):
        x0, y0 = 60. + k * 0.4, 60. + k * 0.4
        x1, y1 = 160. - k * 0.4, 160. - k * 0.4
        th.move((x0, y0, 10.2), 300., 20000.)
        for p in ((x1, y0), (x1, y1), (x0, y1), (x0, y0)):
            dd = math.hypot(p[0] - th.pos[0], p[1] - th.pos[1])
            th.move((p[0], p[1], 10.2), 200., 5000., end_v=8., e=dd * epm)
    th.move(th.pos, 40., 1000., e=-0.8)            # retract
    th.move((100., 100., 10.4), 25., 500.)          # z hop
    th.move((100., 100., 10.2), 25., 500.)
    th.move(th.pos, 40., 1000., e=0.8)             # unretract
    # infill zigzag at high speed, many reversals
    for i in range(40):
        y = 70. + i * 0.45
        xa, xb = (70., 150.) if i % 2 == 0 else (150., 70.)
        th.move((xa, y, 10.2), 300., 20000., end_v=0.)
        th.move((xb, y, 10.2), 300., 20000., end_v=20., e=80. * epm)
    # PA change on the fly (same smooth time: lookahead callback)
    r.pa('sk_e', th.t, 0.025, 0.040)   # starts with the next move
    arc(th, 110., 110., 12., 64, 80., 5000., e_per_mm=epm)
    # small segments with tiny E (gap fill)
    for i in range(50):
        to = (th.pos[0] + rnd.uniform(-0.3, 0.3),
              th.pos[1] + rnd.uniform(-0.3, 0.3), 10.2)
        dd = math.hypot(to[0] - th.pos[0], to[1] - th.pos[1])
        th.move(to, 60., 5000., end_v=10., e=dd * epm * rnd.uniform(0.5, 1.5))
    th.move(th.pos, 40., 1000., e=-0.8)
    # PA off (smooth time changes: full flush first, as extruder.py)
    th.flush_all()
    r.pa('sk_e', 0., 0., 0.)
    r.scan_windows()
    th.move(th.pos, 40., 1000., e=0.8)
    for i in range(10):
        to = (rnd.uniform(60, 160), rnd.uniform(60, 160), 10.2)
        dd = math.hypot(to[0] - th.pos[0], to[1] - th.pos[1])
        th.move(to, 150., 5000., e=dd * epm)
    th.move(th.pos, 5., 1000., e=25.)              # long purge
    th.move(th.pos, 40., 1000., e=-25.)            # unload-like
    th.flush_all()
    common_queries(r, kids + ['sk_e'],
                   ['stepper_x', 'stepper_y', 'stepper_z', 'extruder'], th.t)
    r.q_trapq('etq', 0., 1e9)
    return r.finish()


def scen_edges():
    r = Runner('edge_cases', ['mcu'])
    r.trapq('tq')
    r.stepper('stepper_x', 'mcu', 3, 0)
    r.sk('sk_x', 'cartesian', *AXIS_COEFFS['x'])
    r.se_set_sk('stepper_x', 'sk_x')
    r.set_trapq('sk_x', 'tq', XY_STEP)
    r.stepper('stepper_g', 'mcu', 4, 0)     # generic cartesian, a = (1,-1,0)
    r.sk('sk_g', 'cartesian', 1., -1., 0.)
    r.se_set_sk('stepper_g', 'sk_g')
    r.set_trapq('sk_g', 'tq', XY_STEP)
    r.connect()
    r.scan_windows()
    # stepper_get_position answer at connect: last position -1234 steps
    r.set_last_position('stepper_x', 0, -1234)
    r.sk_set_position('sk_x', (0., 0., 0.))
    r.sk_set_position('sk_g', (0., 0., 0.))
    th = Toolhead(r, 'tq', start=(0., 0., 0.))
    th.move((50., 0., 0.), 100., 3000.)
    th.move((49.9, 0., 0.), 100., 3000.)            # reversal, 8 steps
    th.move((49.9 + 0.0125, 0., 0.), 1., 3000.)     # exactly one step
    th.move((50., 0., 0.), 0.1, 3000.)              # 0.1 mm/s
    th.dwell(40.)                                    # > 2^32 ticks idle
    th.move((10., 30., 0.), 600., 20000.)
    th.flush_all()
    # homing end: reset the step clock, G92-like position change
    r.reset('stepper_x', 0)
    r.reset('stepper_g', 0)
    t = r.last_sg + 0.5
    r.tq_set_position('tq', t, (0., 0., 0.))
    r.sk_set_position('sk_x', (0., 0., 0.))
    r.sk_set_position('sk_g', (0., 0., 0.))
    th.pos, th.t, th.v = [0., 0., 0.], t + 0.1, 0.
    # direction inverted on the fly (SET_STEPPER... / dir_pin change)
    r.invert('stepper_x', 1)
    th.move((20., 5., 0.), 200., 10000.)
    th.move((0., 0., 0.), 200., 10000.)
    th.flush_all()
    r.invert('stepper_x', 0)
    # clock calibration: offset and frequency change (motion_queuing.stats)
    r.set_time('mcu', 0.002, MCU_FREQ * 1.00001)
    th.move((30., 30., 0.), 300., 10000.)
    for i in range(30):    # many short alternating moves
        th.move((30. + (0.1 if i % 2 else 0.), 30., 0.), 50., 10000.)
    r.set_time('mcu', -0.001, MCU_FREQ * 0.99999)
    th.move((0., 0., 0.), 300., 10000.)
    th.flush_all()
    common_queries(r, ['sk_x', 'sk_g'], ['stepper_x', 'stepper_g'], th.t)
    return r.finish()


def scen_generic():
    # v0.14's generic path (kin_cartesian.c cartesian_stepper_calc_position:
    # coefficients that aren't one of the fast-path axes) and corexz's
    r = Runner('generic_coeffs', ['mcu'])
    r.trapq('tq')
    for sid, coeffs, oid in (('stepper_a', (.5, -1., .25), 0),
                             ('stepper_b', (1., 0., -1.), 1),
                             ('stepper_c', (1., 0., 1.), 2)):
        k = 'sk_' + sid[-1]
        r.stepper(sid, 'mcu', oid, 0)
        r.sk(k, 'cartesian', *coeffs)
        r.se_set_sk(sid, k)
        r.set_trapq(k, 'tq', XY_STEP)
        r.sk_set_position(k, (110., 110., 10.))
    r.connect()
    r.scan_windows()
    th = Toolhead(r, 'tq')
    rnd = random.Random(5)
    xy_mix(th, rnd, 40)
    for zt in (12., 9.8, 10.2, 10.):
        th.move((th.pos[0], th.pos[1], zt), 25., 500.)
    arc(th, 110., 110., 20., 48, 150., 8000.)
    th.flush_all()
    common_queries(r, ['sk_a', 'sk_b', 'sk_c'],
                   ['stepper_a', 'stepper_b', 'stepper_c'], th.t)
    return r.finish()


def sha256f(path):
    with open(path, 'rb') as f:
        return hashlib.sha256(f.read()).hexdigest()


def main():
    chelper_dir = os.path.join(KLIPPY, 'chelper')
    with open(os.path.join(KLIPPER, '.kiln-stamp')) as f:
        commit, patches = f.read().split()[:2]
    scen = [scen_cartesian(), scen_corexy(), scen_shaper('zv'),
            scen_shaper('mzv'), scen_shaper('ei'), scen_print(), scen_edges(),
            scen_generic()]
    gcc = os.popen('gcc -dumpfullversion').read().strip()
    out = {
        'klipper_commit': commit, 'patches_sha256': patches,
        'made_with': 'klippy chelper via cffi %s, python %s, gcc %s' % (
            __import__('cffi').__version__, sys.version.split()[0], gcc),
        'scenarios': scen,
    }
    os.makedirs(os.path.join(HERE, 'data'), exist_ok=True)
    with open(os.path.join(HERE, 'data', 'vectors.json'), 'w') as f:
        json.dump(out, f, separators=(',', ':'))
        f.write('\n')
    with open(os.path.join(CRATE, 'chelper-source.txt'), 'w') as f:
        f.write('# Written by tests/gen_vectors.py with tests/data/vectors.json;'
                ' build.rs\n# refuses to build from a checkout that differs.\n')
        f.write('klipper_commit %s\npatches_sha256 %s\n' % (commit, patches))
        for name in sorted(SOURCES + HEADERS):
            f.write('file %s %s\n' % (sha256f(os.path.join(chelper_dir, name)),
                                      name))
    for s in scen:
        nops = len(s['ops'])
        m = ', '.join('%s %d msgs/%d bytes' % (k, v['messages'], v['bytes'])
                      for k, v in s['messages'].items())
        print('%-16s %5d ops, %s' % (s['name'], nops, m))
    shutil.rmtree(TMP)


if __name__ == '__main__':
    main()
