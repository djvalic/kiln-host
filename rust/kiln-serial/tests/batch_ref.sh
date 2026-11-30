#!/bin/bash
# Test data for tests/batch.rs (the batch-mode preamble): copies an oracle
# run of tools/edge-oracle/00-preamble.gcode (empty G-code: the streams hold
# only what klippy sends at startup) and the resolved config's "mcu" part.
#
# usage: tests/batch_ref.sh [ORACLE_DIR]   (default $KILN_EDGE_CACHE/oracle;
#        run tools/edge-oracle.sh first)
set -euo pipefail
ORACLE=${1:-${KILN_EDGE_CACHE:-$HOME/.cache/kiln-edge}/oracle}
OUT=$(cd "$(dirname "$0")" && pwd)/data/batch
mkdir -p "$OUT"
for f in out.serial out.serial-eboard out.serial-ifs mainboard.txt eboard.txt ifs.txt manifest.txt; do
    cp "$ORACLE/00-preamble/$f" "$OUT/"
done
python3 -c 'import json, sys
d = json.load(open(sys.argv[1]))
json.dump({"format": d["format"], "mcu": d["mcu"]}, open(sys.argv[2], "w"), indent=1)
open(sys.argv[2], "a").write("\n")' "$ORACLE/config.json" "$OUT/config.json"
echo "batch_ref: $OUT"
