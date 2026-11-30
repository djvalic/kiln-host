#!/bin/bash
# Acceptance check for kiln-proto against Klipper's own parsedump.py.
#
# usage: rust/kiln-proto/check-oracle.sh [ORACLE_DIR...]
#   default dirs: $KILN_EDGE_CACHE/oracle-check $KILN_EDGE_CACHE/oracle
#   (made by tools/edge-oracle.sh). Uses the oracle's klippy
#   ($KILN_EDGE_CACHE/stage/klippy) and venv ($KILN_EDGE_CACHE/venv);
#   KILN_EDGE_CACHE default ~/.cache/kiln-edge.
#
# 1. cargo test (unit tests, Klipper encodings, identify, oracle streams).
# 2. Per board stream: kiln-parsedump vs parsedump.py run now, stdout and
#    stderr each byte for byte, and vs the stored BOARD.txt; decode and
#    re-encode of every block gives the same bytes.
# 3. Synthetic streams (tests/synth.py, encoded by Klipper's msgproto.py;
#    every command/response, odd ints, buffers, ?N enums, output(),
#    unknown ids, garbage) for each board dictionary, three seeds.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../.." && pwd)
CACHE=${KILN_EDGE_CACHE:-$HOME/.cache/kiln-edge}
PY=$CACHE/venv/bin/python
KLIPPY=$CACHE/stage/klippy
[ -f "$KLIPPY/parsedump.py" ] || KLIPPY=$CACHE/klipper/klippy
[ -x "$PY" ] || PY=python3
dicts=$repo/data/mcu-dicts
dict_for() { # board -> dictionary path
    case $1 in
        ifs) echo "$dicts/$(cat "$dicts/FLASHED_IFS")/ifs.dict" ;;
        *) echo "$dicts/$(cat "$dicts/FLASHED")/$1.dict" ;;
    esac
}
if [ $# -gt 0 ]; then dirs=("$@"); else dirs=("$CACHE/oracle-check" "$CACHE/oracle"); fi

cd "$here"
cargo build --release --locked --quiet -p kiln-proto
bin=$repo/rust/target/release/kiln-parsedump
rc=0
out=$(KILN_ORACLE_REQUIRED=1 KILN_ORACLE_DIRS=$(IFS=:; echo "${dirs[*]}") \
    cargo test --release --locked --quiet -p kiln-proto -- --nocapture 2>&1) || rc=$?
grep -E 'test result: |oracle:|FAILED|panicked' <<<"$out" | grep -v ' 0 passed' || true
[ $rc = 0 ] || { echo "$out" | tail -30; echo "FAIL: cargo test"; exit 1; }

tmp=$(mktemp -d); trap 'rm -rf "$tmp"' EXIT
fail=0 streams=0 lines=0
cmp_run() { # label dict stream [stored.txt]
    local label=$1 dict=$2 stream=$3 stored=${4:-}
    "$PY" "$KLIPPY/parsedump.py" "$dict" "$stream" >"$tmp/py.out" 2>"$tmp/py.err" || true
    "$bin" "$dict" "$stream" >"$tmp/rs.out" 2>"$tmp/rs.err" || true
    local ok=yes
    cmp -s "$tmp/py.out" "$tmp/rs.out" || { echo "DIFF stdout: $label"; ok=no; }
    cmp -s "$tmp/py.err" "$tmp/rs.err" || { echo "DIFF stderr: $label"; ok=no; }
    if [ -n "$stored" ]; then
        cat "$tmp/rs.err" "$tmp/rs.out" >"$tmp/rs.both" # oracle stored 2>&1
        cmp -s "$stored" "$tmp/rs.out" || cmp -s "$stored" "$tmp/rs.both" \
            || { echo "DIFF stored: $label"; ok=no; }
    fi
    local rt; rt=$("$bin" --roundtrip "$dict" "$stream") || ok=no
    case $rt in *mismatched=0*) ;; *) ok=no ;; esac
    streams=$((streams + 1)); lines=$((lines + $(wc -l <"$tmp/py.out")))
    [ $ok = yes ] && echo "ok   $label: $(wc -l <"$tmp/py.out") lines; $rt" || fail=1
}

for d in "${dirs[@]}"; do
    [ -d "$d" ] || { echo "FAIL: no oracle dir $d"; exit 1; }
    for case in "$d"/*/; do
        for f in out.serial:mainboard out.serial-eboard:eboard out.serial-ifs:ifs; do
            s=$case${f%%:*} b=${f##*:}
            [ -f "$s" ] || continue
            cmp_run "$(basename "$d")/$(basename "$case")/$b" "$(dict_for "$b")" "$s" "$case$b.txt"
        done
    done
done
for b in mainboard eboard ifs; do
    for seed in 1 2 3; do
        "$PY" -I "$here/tests/synth.py" "$KLIPPY" "$(dict_for "$b")" \
            "$tmp/synth.dict" "$tmp/synth.serial" "$seed"
        cmp_run "synth/$b/seed$seed" "$tmp/synth.dict" "$tmp/synth.serial"
    done
done
echo "streams: $streams, decoded lines: $lines"
[ $fail = 0 ] && echo "PASS: kiln-parsedump equals parsedump.py" || { echo "FAIL"; exit 1; }
