#!/usr/bin/env python3
# Motion planning oracle for rust/kiln-motion (docs/bleeding-edge.md, stage 2).
#
# Drives the real pinned klippy planning code (toolhead.py, kinematics/
# corexy.py and cartesian.py, kinematics/extruder.py, extras/gcode_move.py,
# extras/motion_queuing.py, gcode.py's parser and dispatch) with no MCU:
# chelper, stepper and mcu are stubs that record what the C side would get.
# Every trapq_append, trapq_set_position, trapq_finalize_moves and
# steppersyncmgr_gen_steps call is written out, with every error and
# response, and the planner state after each line. Floats are written as
# the 16 hex digits of their IEEE-754 bits, so the Rust side can compare
# bit for bit.
#
# usage: motion_ref.py KLIPPY_DIR AD5X_CFG OUTDIR SEQ.gcode...
#   Run with the oracle venv: ~/.cache/kiln-edge/venv/bin/python -I
#   Writes OUTDIR/CONFIG.cfg (the sections used, as read from AD5X_CFG and
#   the test variants), OUTDIR/SEQ.CONFIG.MODE.ref per sequence, config
#   (ad5x, cart) and mode (batch = klippy -o file output, live = pausing),
#   and OUTDIR/digests.txt (lines, bytes and zlib CRC-32 of each .ref; the cargo test
#   checks these without the large .ref files).
import sys, os, struct, types, configparser, logging, zlib

klippy_dir, ad5x_cfg, outdir = sys.argv[1:4]
seqs = sys.argv[4:]
sys.path.insert(0, klippy_dir)
logging.disable(logging.CRITICAL)

def fx(v):
    return struct.pack('>d', float(v)).hex()

REC = []
def rec(*parts):
    REC.append(' '.join(str(p) for p in parts))
def esc(s):
    return s.replace('\\', '\\\\').replace('\n', '\\n')

# --- stub chelper: records the calls the C motion code would get -----------
class Trapq:
    def __init__(self, name):
        self.name = name
TRAPQ_NAMES = ['toolhead', 'extruder']
class FFILib:
    def __init__(self):
        self.ntrapq = 0
    def trapq_alloc(self):
        tq = Trapq(TRAPQ_NAMES[self.ntrapq])
        self.ntrapq += 1
        return tq
    def trapq_free(self, tq):
        pass
    def trapq_append(self, tq, print_time, accel_t, cruise_t, decel_t,
                     sx, sy, sz, rx, ry, rz, start_v, cruise_v, accel):
        rec('A', tq.name, *[fx(v) for v in (
            print_time, accel_t, cruise_t, decel_t, sx, sy, sz, rx, ry, rz,
            start_v, cruise_v, accel)])
    def trapq_set_position(self, tq, print_time, x, y, z):
        rec('P', tq.name, fx(print_time), fx(x), fx(y), fx(z))
    def trapq_finalize_moves(self, tq, print_time, clear_history_time):
        rec('F', tq.name, fx(print_time), fx(clear_history_time))
    def steppersyncmgr_alloc(self):
        return object()
    def steppersyncmgr_free(self, m):
        pass
    def steppersyncmgr_gen_steps(self, mgr, flush_time, step_gen_time,
                                 clear_history_time):
        rec('G', fx(flush_time), fx(step_gen_time), fx(clear_history_time))
        return 0
class FFIMain:
    NULL = None
    def gc(self, obj, free):
        return obj
FFI = None
def get_ffi():
    return FFI
chelper = types.ModuleType('chelper')
chelper.get_ffi = get_ffi
sys.modules['chelper'] = chelper
sys.modules['mcu'] = types.ModuleType('mcu')

# --- stub stepper: rails with their range, no steppers ---------------------
class FakeEndstop:
    def add_stepper(self, s):
        pass
class FakeRail:
    def __init__(self, config):
        self.name = config.get_name()
        self.position_min = config.getfloat('position_min', 0.)
        self.position_max = config.getfloat('position_max',
                                            above=self.position_min)
    def get_name(self, short=False):
        return self.name
    def get_range(self):
        return self.position_min, self.position_max
    def get_steppers(self):
        return []
    def get_endstops(self):
        return [(FakeEndstop(), self.name)]
    def setup_itersolve(self, alloc_func, *params):
        pass
    def set_position(self, coord):
        pass
stepper = types.ModuleType('stepper')
stepper.LookupMultiRail = lambda config, *a, **kw: FakeRail(config)
sys.modules['stepper'] = stepper

import gcode, configfile, toolhead, kinematics.extruder
from extras import gcode_move, motion_queuing

# --- fake reactor, mcu, heaters and printer ---------------------------------
class Timer:
    def __init__(self, callback, waketime):
        self.callback = callback
        self.waketime = waketime
class NoPause:
    def __enter__(self):
        return self
    def __exit__(self, *a):
        return False
class FakeMutex:
    def __enter__(self):
        return self
    def __exit__(self, *a):
        return False
class FakeReactor:
    NOW = 0.
    NEVER = 9999999999999999.
    def __init__(self):
        self.now = 1000.
        self.timers = []
    def monotonic(self):
        return self.now
    def pause(self, waketime):
        # Wakes 1 ms late, so a pause always moves the clock on (a loop
        # that pauses until a rounding-level wait passes still ends)
        rec('W', fx(waketime))
        self.now = max(self.now, waketime) + PAUSE_LATENCY
        return self.now
    def register_timer(self, callback, waketime=NEVER):
        t = Timer(callback, waketime)
        self.timers.append(t)
        return t
    def unregister_timer(self, t):
        self.timers.remove(t)
    def update_timer(self, t, waketime):
        t.waketime = waketime
    def assert_no_pause(self):
        return NoPause()
    def mutex(self, is_locked=False):
        return FakeMutex()
    def run_timers(self):
        # Run due timers in registration order until a pass runs none
        for _ in range(100000):
            ran = False
            for t in list(self.timers):
                if t not in self.timers or t.waketime > self.now:
                    continue
                ran = True
                t.waketime = self.NEVER
                w = t.callback(self.now)
                if t in self.timers:
                    t.waketime = w
            if not ran:
                return
        raise Exception("timers never settle")
EST_OFFSET = 990.
PAUSE_LATENCY = 0.001
class FakeMCU:
    error = Exception
    def __init__(self, fileoutput):
        self.fileoutput = fileoutput
    def is_fileoutput(self):
        return self.fileoutput
    def estimated_print_time(self, eventtime):
        return eventtime - EST_OFFSET
class FakeHeater:
    can_extrude = True
class FakeHeaters:
    def setup_heater(self, config, gcode_id):
        return FakeHeater()
class FakePrinter:
    command_error = gcode.CommandError
    config_error = configparser.Error
    def __init__(self, fileoutput):
        self.reactor = FakeReactor()
        self.objects = {'mcu': FakeMCU(fileoutput), 'heaters': FakeHeaters(),
                        'pins': types.SimpleNamespace(error=Exception)}
        self.handlers = {}
    def get_reactor(self):
        return self.reactor
    def get_start_args(self):
        return {}
    def lookup_object(self, name, default=configfile.sentinel):
        if name in self.objects:
            return self.objects[name]
        if default is configfile.sentinel:
            raise self.config_error("Unknown config object '%s'" % (name,))
        return default
    def lookup_objects(self, module=None):
        return [(n, o) for n, o in self.objects.items() if n == module]
    def add_object(self, name, obj):
        self.objects[name] = obj
    def load_object(self, config, section):
        if section in self.objects:
            return self.objects[section]
        if section == 'motion_queuing':
            obj = motion_queuing.load_config(config.getsection(section))
        else:
            raise Exception("load_object %s not stubbed" % (section,))
        self.objects[section] = obj
        return obj
    def register_event_handler(self, event, callback):
        self.handlers.setdefault(event, []).append(callback)
    def send_event(self, event, *params):
        if event == 'toolhead:sync_print_time':
            rec('Y', *[fx(p) for p in params])
        return [cb(*params) for cb in self.handlers.get(event, [])]
    def set_rollover_info(self, name, info, log=True):
        pass
    def invoke_shutdown(self, msg, details={}):
        rec('X', esc(msg))
    def request_exit(self, result):
        pass

# --- config: the sections the motion code reads ------------------------------
SECTIONS = ['printer', 'stepper_x', 'stepper_y', 'stepper_z', 'extruder']
def read_ad5x(path):
    fc = configparser.RawConfigParser(
        strict=False, inline_comment_prefixes=(';', '#'))
    fc.read_string(open(path).read())
    out = configparser.RawConfigParser(strict=False)
    for s in SECTIONS:
        out.add_section(s)
        for k, v in fc.items(s):
            out.set(s, k, v)
    return out
def cart_variant(base):
    # Cartesian, every optional motion limit at its default, smaller limits
    v = configparser.RawConfigParser(strict=False)
    for s in SECTIONS:
        v.add_section(s)
        for k, val in base.items(s):
            v.set(s, k, val)
    v.set('printer', 'kinematics', 'cartesian')
    v.set('printer', 'max_velocity', '300')
    v.set('printer', 'max_accel', '3000')
    for k in ('minimum_cruise_ratio', 'max_z_velocity', 'max_z_accel',
              'square_corner_velocity'):
        v.remove_option('printer', k)
    for k in ('max_extrude_only_distance', 'max_extrude_cross_section',
              'max_extrude_only_velocity', 'max_extrude_only_accel',
              'instantaneous_corner_velocity'):
        v.remove_option('extruder', k)
    v.set('printer', 'max_z_velocity', '5')
    v.set('printer', 'max_z_accel', '100')
    return v
# Only the options the planner reads go to the Rust side
KEEP = {
    'printer': ['kinematics', 'max_velocity', 'max_accel',
                'minimum_cruise_ratio', 'square_corner_velocity',
                'max_z_velocity', 'max_z_accel'],
    'stepper_x': ['position_min', 'position_max'],
    'stepper_y': ['position_min', 'position_max'],
    'stepper_z': ['position_min', 'position_max'],
    'extruder': ['nozzle_diameter', 'filament_diameter',
                 'max_extrude_cross_section', 'max_extrude_only_velocity',
                 'max_extrude_only_accel', 'max_extrude_only_distance',
                 'instantaneous_corner_velocity'],
}
def write_cfg(fc, path):
    with open(path, 'w') as f:
        f.write("# written by motion_ref.py from klipper/ad5x.cfg\n")
        for s in SECTIONS:
            f.write("[%s]\n" % (s,))
            for k in KEEP[s]:
                if fc.has_option(s, k):
                    f.write("%s: %s\n" % (k, fc.get(s, k)))
            f.write("\n")

# --- one run ------------------------------------------------------------------
def state(th, gm, mq, printer):
    kin = th.kin
    timers = [t.waketime for t in printer.reactor.timers]
    vals = ([th.print_time] + list(th.commanded_pos) + list(gm.last_position)
            + list(gm.base_position) + list(gm.homing_position)
            + [gm.speed, gm.speed_factor, gm.extrude_factor,
               th.max_velocity, th.max_accel, th.min_cruise_ratio,
               th.square_corner_velocity, th.junction_deviation,
               th.mcr_pseudo_accel, th.lookahead.junction_flush,
               th.need_check_pause, th.check_stall_time,
               mq.last_flush_time, mq.last_step_gen_time,
               mq.need_flush_time, mq.need_step_gen_time,
               printer.reactor.now]
            + [v for l in kin.limits for v in l] + timers)
    rec('S', th.special_queuing_state or '-', len(th.lookahead.queue),
        int(gm.absolute_coord), int(gm.allow_absolute_extrude),
        int(mq.do_kick_flush_timer), th.print_stall, len(timers),
        *[fx(v) for v in vals])

class Completion:
    # A drip completion that never completes; wait() is a reactor pause
    def __init__(self, reactor):
        self.reactor = reactor
    def test(self):
        return False
    def wait(self, waketime=None):
        self.reactor.pause(waketime)

def run(fc, seq_lines, live):
    global FFI, REC
    REC = []
    FFI = (FFIMain(), FFILib())
    printer = FakePrinter(fileoutput=not live)
    gc = gcode.GCodeDispatch(printer)
    printer.add_object('gcode', gc)
    gc.register_output_handler(lambda msg: rec('R', esc(msg)))
    access = {}
    root = configfile.ConfigWrapper(printer, fc, access, 'printer')
    th = toolhead.ToolHead(root)
    printer.add_object('toolhead', th)
    toolhead.ToolHeadCommandHelper(root)
    ext = kinematics.extruder.PrinterExtruder(root.getsection('extruder'), 0)
    printer.add_object('extruder', ext)
    gm = gcode_move.load_config(root.getsection('gcode_move'))
    printer.add_object('gcode_move', gm)
    mq = printer.lookup_object('motion_queuing')
    printer.send_event('klippy:ready')
    REC = []
    for lineno, line in enumerate(seq_lines, 1):
        line = line.rstrip('\n')
        if not line.strip() or line.startswith('#'):
            continue
        rec('L', lineno)
        try:
            if line.startswith('@'):
                directive(line[1:].split(), th, gm, mq, ext, printer)
            else:
                gc.run_script(line)
        except gcode.CommandError as e:
            rec('E', esc(str(e)))
        state(th, gm, mq, printer)
    return REC

def directive(args, th, gm, mq, ext, printer):
    d = args[0]
    def fl(s):
        return None if s == '_' else float(s)
    if d == 'SETPOS':
        axes = '' if args[1] == '-' else args[1]
        pos = [float(v) for v in args[2:6]]
        th.set_position(pos, homing_axes=axes)
    elif d == 'UNHOME':
        th.kin.clear_homing_state(args[1])
    elif d == 'COLD':
        ext.heater.can_extrude = False
    elif d == 'HOT':
        ext.heater.can_extrude = True
    elif d == 'TIME':
        v = float(args[1][1:])
        if args[1][0] == '+':
            printer.reactor.now += v
        else:
            printer.reactor.now = v
    elif d == 'TIMERS':
        printer.reactor.run_timers()
    elif d == 'FLUSH':
        th.flush_step_generation()
    elif d == 'LMT':
        rec('T', fx(th.get_last_move_time()))
    elif d == 'LACB':
        cid = args[1]
        th.register_lookahead_callback(lambda t: rec('C', cid, fx(t)))
    elif d == 'LJS':
        th.limit_next_junction_speed(float(args[1]))
    elif d == 'MANUAL':
        th.manual_move([fl(v) for v in args[1:5]], float(args[5]))
    elif d == 'DWELL':
        th.dwell(float(args[1]))
    elif d == 'WAIT':
        th.wait_moves()
    elif d == 'DRIP':
        pos = [float(v) for v in args[1:4]] + [0.]
        th.drip_move(pos, float(args[4]), Completion(printer.reactor))
    elif d == 'CALC':
        names = ['stepper_x', 'stepper_y', 'stepper_z']
        r = th.kin.calc_position(dict(zip(names, map(float, args[1:4]))))
        rec('K', *[fx(v) for v in r])
    elif d == 'STATS':
        is_active, msg = th.stats(printer.reactor.now)
        rec('Q', int(is_active), esc(msg))
    else:
        raise Exception("unknown directive %s" % (d,))

def main():
    base = read_ad5x(ad5x_cfg)
    configs = {'ad5x': base, 'cart': cart_variant(base)}
    os.makedirs(outdir, exist_ok=True)
    for name, fc in configs.items():
        write_cfg(fc, os.path.join(outdir, name + '.cfg'))
        # The Rust side reads only what write_cfg kept: run on the same
        fc2 = configparser.RawConfigParser(strict=False)
        fc2.read(os.path.join(outdir, name + '.cfg'))
        fc2.add_section('gcode_move')
        fc2.add_section('motion_queuing')
        configs[name] = fc2
    total = 0
    digests = []
    for seq in seqs:
        lines = open(seq).readlines()
        sname = os.path.basename(seq).rsplit('.', 1)[0]
        for cname, fc in configs.items():
            for mode in ('batch', 'live'):
                out = run(fc, lines, mode == 'live')
                total += sum(1 for l in out if l.startswith('A '))
                name = '%s.%s.%s' % (sname, cname, mode)
                text = ('\n'.join(out) + '\n').encode()
                with open(os.path.join(outdir, name + '.ref'), 'wb') as f:
                    f.write(text)
                digests.append('%s %d %d %08x' % (name, len(out), len(text),
                                                 zlib.crc32(text)))
    with open(os.path.join(outdir, 'digests.txt'), 'w') as f:
        f.write('\n'.join(digests) + '\n')
    print("motion_ref: %d sequences x %d configs x 2 modes, %d trapq moves"
          % (len(seqs), len(configs), total))

main()
