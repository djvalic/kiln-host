#!/bin/bash
# Cross-build kiln-host's unit tests (both binaries: kiln-host and the
# kiln-api-replay test tool) for the AD5X, as rust/build.sh builds the
# crate, and run them under qemu-mipsel-static (P5600: MIPS32r5, FP64,
# NaN2008): the json vectors from CPython, the webhooks module, the
# replay scripts against klippy's recorded output.
#
# usage: rust/kiln-host/cross-test.sh HOST_DIR [TEST_FILTER...]
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
host=$(cd "$1" && pwd)
shift
sysroot=$host/mipsel-buildroot-linux-gnu/sysroot
cd "$here/.."
# the test harness unwinds (the workspace's release profile aborts); the
# oracle's test harness feature (docs/bleeding-edge.md, "Stage 7 G") for
# kiln-api-replay and the replays' tests
out=$(PATH=$host/bin:$PATH cargo test --release --locked -p kiln-host --bins --no-run --features test-harness \
	--config 'profile.release.panic="unwind"' \
	-Zbuild-std -Zjson-target-spec \
	--target "$here/../targets/mipsel-kiln-linux-gnu.json" \
	--message-format=json 2>/dev/null |
	sed -n 's/.*"executable":"\([^"]*\)".*/\1/p')
[ -n "$out" ] || { echo "cross-test: build failed" >&2; exit 1; }
# both test binaries (kiln-api-replay only exists with the harness)
case $out in *kiln_api_replay-*) ;; *) echo "cross-test: no kiln-api-replay tests (the test-harness feature?)" >&2; exit 1 ;; esac
command -v qemu-mipsel-static >/dev/null || { echo "no qemu-mipsel-static"; exit 1; }
# a child the kernel starts through binfmt has no -L or -cpu: qemu takes
# them from here (real_devnull_unreadable's bwrap runs the test binary)
export QEMU_LD_PREFIX="$sysroot" QEMU_CPU=P5600
# where bwrap works, a test that needs it must not pass as skipped
if [ "$(id -u)" != 0 ] && bwrap --dev-bind / / true 2>/dev/null; then
	export KILN_TEST_NO_SKIP=1
fi
for t in $out; do
	echo "== $(basename "$t")"
	"$host/bin/mipsel-buildroot-linux-gnu-readelf" -A "$t" | grep -E 'ISA:|FP ABI'
	qemu-mipsel-static -cpu P5600 -L "$sysroot" "$t" "$@"
done
