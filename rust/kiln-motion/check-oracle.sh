#!/bin/bash
# Acceptance check for kiln-motion against the real pinned klippy planner.
#
# usage: rust/kiln-motion/check-oracle.sh [--update] [--mips HOST_DIR]
#   Uses the oracle's pinned klippy ($KILN_EDGE_CACHE/klipper/klippy, made
#   by tools/edge-oracle.sh) and venv ($KILN_EDGE_CACHE/venv);
#   KILN_EDGE_CACHE default ~/.cache/kiln-edge.
#
# 1. tests/motion_ref.py drives toolhead.py, kinematics/corexy.py and
#    cartesian.py, kinematics/extruder.py, extras/gcode_move.py and
#    extras/motion_queuing.py (chelper, stepper and mcu stubbed) through
#    every tests/seq/*.gcode, configs ad5x (klipper/ad5x.cfg) and cart,
#    batch and live mode; full streams go to rust/target/motion-oracle.
# 2. Their digests must equal tests/data/digests.txt (--update copies the
#    new ones and the configs there instead).
# 3. cargo test (unit tests and the in-process equivalence test).
# 4. kiln-motion-replay output equals every Python stream byte for byte.
# 5. --mips: the same with the MIPS build (rust/build.sh) under
#    qemu-mipsel-static -cpu P5600.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
CACHE=${KILN_EDGE_CACHE:-$HOME/.cache/kiln-edge}
PY=$CACHE/venv/bin/python
KLIPPY=$CACHE/klipper/klippy
update=0 mips=
while [ $# -gt 0 ]; do
    case $1 in
        --update) update=1 ;;
        --mips) mips=$2; shift ;;
        *) sed -n '2,20p' "$0" >&2; exit 2 ;;
    esac
    shift
done
[ -f "$KLIPPY/toolhead.py" ] || { echo "no $KLIPPY: run tools/edge-oracle.sh first" >&2; exit 1; }
out=$repo/rust/target/motion-oracle
rm -rf "$out"; mkdir -p "$out"
"$PY" -I "$here/tests/motion_ref.py" "$KLIPPY" "$repo/klipper/ad5x/ad5x.cfg" "$out" "$here"/tests/seq/*.gcode
if [ $update = 1 ]; then
    cp "$out"/ad5x.cfg "$out"/cart.cfg "$out"/digests.txt "$here/tests/data/"
fi
for f in ad5x.cfg cart.cfg digests.txt; do
    cmp -s "$out/$f" "$here/tests/data/$f" || { echo "FAIL: tests/data/$f differs from the oracle (--update?)"; exit 1; }
done
cd "$here"
cargo build --release --locked --quiet -p kiln-motion
cargo test --release --locked --quiet -p kiln-motion 2>&1 | grep -E 'test result: |motion oracle|FAILED|panicked' | grep -v ' 0 passed' || true
cargo test --release --locked --quiet -p kiln-motion >/dev/null 2>&1 || { echo "FAIL: cargo test"; exit 1; }
compare() { # BINARY [RUNNER...]
    local bin=$1; shift
    local n=0 bad=0 t; t=$(mktemp)
    while read -r name _; do
        IFS=. read -r seq cfg mode <<<"$name"
        "$@" "$bin" "tests/data/$cfg.cfg" "tests/seq/$seq.gcode" "$mode" > "$t"
        n=$((n + 1))
        cmp -s "$t" "$out/$name.ref" || { bad=$((bad + 1)); echo "DIFF $name"; }
    done < tests/data/digests.txt
    rm -f "$t"
    echo "$n runs, $bad differ, $(cat "$out"/*.ref | grep -c '^A ') trapq moves"
    [ $bad = 0 ]
}
echo -n "x86-64: "; compare ../target/release/kiln-motion-replay
if [ -n "$mips" ]; then
    "$repo/rust/build.sh" "$here" "$mips" >/dev/null 2>&1
    bin=../target/mipsel-kiln-linux-gnu/release/kiln-motion-replay
    readelf -A "$bin" | grep -E 'ISA:|FP ABI'
    readelf -h "$bin" | grep -o nan2008
    echo -n "mips (qemu P5600): "
    compare "$bin" qemu-mipsel-static -cpu P5600 -L "$mips/mipsel-buildroot-linux-gnu/sysroot"
fi
echo "kiln-motion: equal to klippy"
