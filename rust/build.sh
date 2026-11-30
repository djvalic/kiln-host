#!/bin/bash
# Cross-build Rust crates for the AD5X (Ingenic X2600: MIPS32r5, FP64,
# NaN2008, glibc). Rust's mipsel-unknown-linux-gnu is Tier 3 and built for
# r2 with legacy NaN, so we use our own target spec and build std ourselves.
#
# usage: rust/build.sh CRATE_DIR HOST_DIR [CARGO_ARGS...]
#   CRATE_DIR: a crate of the workspace (rust/NAME: builds that package) or
#   rust/ itself (the whole workspace). Output:
#   rust/target/mipsel-kiln-linux-gnu/release/.
#   HOST_DIR: Buildroot's output/host (has the mipsel-buildroot-linux-gnu-gcc
#   cross compiler and the sysroot).
# The toolchain is rust/rust-toolchain.toml's (the nightly that
# buildroot/package/kiln-rust pins, with rust-src); rustup installs it on
# first use. Cargo.lock is the pin (--locked). The profile is the
# workspace's release profile (rust/Cargo.toml), as Buildroot builds it;
# std is built without its default features (no backtrace symbolizer, no
# unwinding: panic = "abort").
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
crate=$(cd "$1" && pwd); host=$(cd "$2" && pwd)
shift 2
sysroot=$host/mipsel-buildroot-linux-gnu/sysroot
py=$(ls "$sysroot/usr/include" | sed -n 's/^python\(3\.[0-9]*\)$/\1/p' | head -1)
if [ "$crate" = "$here" ]; then
	sel=(--workspace)
else
	pkg=$(sed -n '/^\[package\]/,/^\[/s/^name *= *"\([^"]*\)".*/\1/p' "$crate/Cargo.toml" | head -1)
	[ -n "$pkg" ] || { echo "build.sh: no [package] name in $crate/Cargo.toml" >&2; exit 2; }
	sel=(-p "$pkg")
fi
# --profile release-dbg (or another) in CARGO_ARGS replaces --release
prof=--release
for a in "$@"; do case $a in --profile|--profile=*) prof= ;; esac; done
cd "$here"
PATH=$host/bin:$PATH \
PYO3_CROSS=1 PYO3_CROSS_LIB_DIR=$sysroot/usr/lib PYO3_CROSS_PYTHON_VERSION=$py \
	cargo build $prof --locked "${sel[@]}" \
	-Zbuild-std=std,panic_abort -Zbuild-std-features= -Zjson-target-spec \
	--target "$here/targets/mipsel-kiln-linux-gnu.json" "$@"
