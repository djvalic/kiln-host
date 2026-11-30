#!/usr/bin/env python3
"""Kiln's own modules are built for size: #[optimize(size)] on each of
their functions (what opt-level "s" sets per function under fat LTO; a
crate of their own would need the Host interface turned around first).
docs/bleeding-edge.md, "Stage 7 F part 1" (the measurements) and
"Stage 7 G" (applied).

usage: rust/optsize.py [--check] [FILE...]
  default the Kiln module files (KILN_MODULES below)
  --check  change nothing: list the functions without the attribute,
           exit 1 if there are any

Only Kiln's modules: never motion, the reactor, gcode dispatch or the
other klippy-equivalent paths (those stay at opt-level 3).
"""
import glob
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
KILN_MODULES = [
    'kiln-host/src/extras/ad5x_*.rs',
    'kiln-host/src/extras/ifs/*.rs',
    'kiln-host/src/extras/pcb_fan_watch.rs',
    'kiln-host/src/extras/pkg_i.rs',
    'kiln-host/src/extras/pkg_km1.rs',
    'kiln-host/src/extras/pkg_km2.rs',
    'kiln-host/src/extras/pkg_p.rs',
    'kiln-host/src/extras/pkg_r.rs',
    'kiln-host/src/extras/pkg_s.rs',
    'kiln-host/src/extras/pkg_w1.rs',
    'kiln-host/src/extras/pkg_w2.rs',
    'kiln-host/src/extras/pkg_n1.rs',
    'kiln-host/src/extras/pkg_h1.rs',
    'kiln-host/src/extras/pkg_r1.rs',
    'kiln-host/src/extras/pkg_d1.rs',
    'kiln-host/src/extras/spoolman_slots.rs',
    'kiln-config/src/modules/kiln*.rs',
]
ATTR = '#[optimize(size)]'
FN = re.compile(r'^(\s*)(pub(\([^)]*\))?\s+)?(const\s+)?(async\s+)?(unsafe\s+)?(extern\s+"C"\s+)?fn\s+\w')


def has_body(lines, i):
    """the fn at line i has a body (not a trait method's declaration)"""
    for j in range(i, min(len(lines), i + 40)):
        s = lines[j].split('//')[0]
        if '{' in s:
            return True
        if s.rstrip().endswith(';'):
            return False
    return False


def process(path, check):
    lines = open(path).read().split('\n')
    out, missing = [], []
    for i, line in enumerate(lines):
        m = FN.match(line)
        if m and has_body(lines, i):
            # the attribute may sit above other attributes (#[test], ...)
            k = len(out) - 1
            while k >= 0 and out[k].strip().startswith('#[') and ATTR not in out[k]:
                k -= 1
            if not (k >= 0 and ATTR in out[k]):
                missing.append((i + 1, line.strip()))
                out.append(m.group(1) + ATTR)
        out.append(line)
    if not check and missing:
        open(path, 'w').write('\n'.join(out))
    return missing


def main():
    args = sys.argv[1:]
    check = args[:1] == ['--check']
    if check:
        args = args[1:]
    files = args or sorted(f for g in KILN_MODULES for f in glob.glob(os.path.join(HERE, g)))
    total = 0
    for f in files:
        for n, text in process(f, check):
            total += 1
            if check:
                print(f'{os.path.relpath(f, HERE)}:{n}: no {ATTR}: {text}')
    if check:
        print(f'optsize: {len(files)} files, {total} functions without {ATTR}')
        sys.exit(1 if total else 0)
    print(f'optsize: {len(files)} files, {total} functions marked')


if __name__ == '__main__':
    main()
