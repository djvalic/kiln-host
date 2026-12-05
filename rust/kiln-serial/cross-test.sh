#!/bin/bash
# Cross-build kiln-serial's tests for the AD5X (as rust/build.sh does for
# a crate) and run them under qemu-mipsel-static (P5600: MIPS32r5, FP64,
# NaN2008): the clocksync and serialqueue replays, batch output, and the
# serial port's termios (tests/baud.rs: MIPS termios2, TCGETS2/TCSETS2).
# tests/thread.rs checks the live RTO (rto == the 25 ms minimum), which
# qemu's slower round trips can push above it.
#
# usage: rust/kiln-serial/cross-test.sh HOST_DIR [TEST_FILTER...]
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
host=$(cd "$1" && pwd)
shift
sysroot=$host/mipsel-buildroot-linux-gnu/sysroot
# the workspace's toolchain and Cargo.lock; the test harness unwinds (the
# workspace's release profile aborts)
cd "$here/.."
out=$(PATH=$host/bin:$PATH cargo test --release --locked -p kiln-serial --no-run \
	--config 'profile.release.panic="unwind"' \
	-Zbuild-std -Zjson-target-spec \
	--target "$here/../targets/mipsel-kiln-linux-gnu.json" \
	--message-format=json 2>/dev/null |
	jq -r 'select(.profile.test == true and .executable != null) | .executable')
[ -n "$out" ] || { echo "cross-test: build failed" >&2; exit 1; }
command -v qemu-mipsel-static >/dev/null || { echo "no qemu-mipsel-static"; exit 1; }
fail=0
for t in $out; do
	echo "== $(basename "$t")"
	"$host/bin/mipsel-buildroot-linux-gnu-readelf" -A "$t" | grep -E 'ISA:|FP ABI'
	(cd "$here" && qemu-mipsel-static -cpu P5600 -L "$sysroot" "$t" "$@") || fail=1
done
exit $fail
