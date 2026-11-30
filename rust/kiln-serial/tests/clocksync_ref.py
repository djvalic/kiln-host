#!/usr/bin/env python3
# Expected values for tests/clocksync.rs: feed recorded get_clock samples
# (the bench reference session's BOARD.clock.txt: send time, 32-bit clock,
# receive time, as the pty proxy saw them) through klippy's own
# clocksync.py and write what it computes, float bits exact.
#
# usage: clocksync_ref.py KLIPPY_DIR REF_DIR OUT_DIR
# (KLIPPY_DIR: the pinned klippy, e.g. ~/.cache/kiln-edge/klipper/klippy)
#
# Per board, OUT_DIR/BOARD.samples.txt (the input: "sent clock32 received")
# and OUT_DIR/BOARD.expect.txt, one line per sample:
#   "est F C T" (serial.set_clock_est(freq, conv_time, conv_clock) bits)
#   or "none" (sample ignored), then " clock_est A B C" (bits), and for the
#   secondaries " adj O F" (calibrate_clock(0., sent + 0.5) bits).
# The connect sequence is replayed as ClockSync.connect does it: the first
# sample stands for get_uptime, the next 8 come with last_prediction_time
# = -9999.
import os, struct, sys

def bits(x):
    return '%016x' % struct.unpack('<Q', struct.pack('<d', float(x)))[0]

class Reactor:
    def register_timer(self, cb, waketime=None):
        return None

class Serial:
    def __init__(self):
        self.est = None
    def set_clock_est(self, freq, conv_time, conv_clock):
        self.est = (freq, conv_time, conv_clock)

def samples(path):
    out = []
    for l in open(path):
        if l.startswith('#'):
            continue
        a, c, r, rtt = l.split()
        out.append((float(a), int(c), float(r)))
    return out

def main():
    kdir, ref, outd = sys.argv[1:]
    sys.path.insert(0, kdir)
    import clocksync
    os.makedirs(outd, exist_ok=True)
    main_cs = None
    for b in ['mcu', 'eboard', 'ifs']:
        smp = samples(os.path.join(ref, b + '.clock.txt'))
        with open(os.path.join(outd, b + '.samples.txt'), 'w') as f:
            for a, c, r in smp:
                f.write('%s %d %s\n' % (repr(a), c, repr(r)))
        cs = clocksync.ClockSync(Reactor()) if b == 'mcu' else \
            clocksync.SecondarySync(Reactor(), main_cs)
        ser = Serial()
        cs.serial = ser
        cs.mcu_freq = 50000000.
        # connect(): get_uptime
        a, c, r = smp[0]
        cs.last_clock = c
        cs.clock_avg = cs.last_clock
        cs.time_avg = a
        cs.clock_est = (cs.time_avg, cs.clock_avg, cs.mcu_freq)
        cs.prediction_variance = (.001 * cs.mcu_freq)**2
        if b != 'mcu':
            cs.clock_adj = (0., cs.mcu_freq)
        with open(os.path.join(outd, b + '.expect.txt'), 'w') as f:
            for i, (a, c, r) in enumerate(smp[1:]):
                if i < 8:
                    cs.last_prediction_time = -9999.
                ser.est = None
                cs._handle_clock({'clock': c, '#sent_time': a, '#receive_time': r})
                line = 'none' if ser.est is None else 'est %s %s %s' % (
                    bits(ser.est[0]), bits(ser.est[1]), ser.est[2])
                line += ' clock_est %s %s %s' % tuple(bits(x) for x in cs.clock_est)
                if b != 'mcu':
                    o, fr = cs.calibrate_clock(0., a + 0.5)
                    line += ' adj %s %s' % (bits(o), bits(fr))
                f.write(line + '\n')
        if b == 'mcu':
            main_cs = cs

if __name__ == '__main__':
    main()
