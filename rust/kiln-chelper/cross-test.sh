#!/bin/bash
# Cross-build kiln-chelper's tests for the AD5X (as rust/build.sh does for
# a crate) and run them under qemu-mipsel-static (P5600: MIPS32r5, FP64,
# NaN2008), against the same x86-64-made klippy vectors.
#
# usage: rust/kiln-chelper/cross-test.sh HOST_DIR   (Buildroot output/host)
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
host=$(cd "$1" && pwd)
sysroot=$host/mipsel-buildroot-linux-gnu/sysroot
# the workspace's toolchain (rust/rust-toolchain.toml) and Cargo.lock; the
# test harness unwinds (the workspace's release profile aborts)
cd "$here/.."
out=$(PATH=$host/bin:$PATH cargo test --release --locked -p kiln-chelper --no-run \
	--config 'profile.release.panic="unwind"' \
	-Zbuild-std -Zjson-target-spec \
	--target "$here/../targets/mipsel-kiln-linux-gnu.json" \
	--message-format=json 2>/dev/null |
	sed -n 's/.*"executable":"\([^"]*\)".*/\1/p')
command -v qemu-mipsel-static >/dev/null || { echo "no qemu-mipsel-static"; exit 1; }
for t in $out; do
	echo "== $(basename "$t")"
	"$host/bin/mipsel-buildroot-linux-gnu-readelf" -A "$t" | grep -E 'ISA:|FP ABI'
	qemu-mipsel-static -cpu P5600 -L "$sysroot" "$t" --nocapture
done
