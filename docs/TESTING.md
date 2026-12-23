# How the port is checked

The rule: kiln-host is right when it does exactly what Python klippy does.
Not "close", not "works on my printer": the same bytes to the boards, the
same log lines, the same errors, the same API answers. Python klippy is the
reference (the oracle) and every check compares against it.

## The oracle: Klipper's batch mode

Klipper can run without a printer: `klippy.py printer.cfg -i FILE.gcode -o
out.serial -d mcu.dict` writes the command stream it would send to each
board. Kiln OS's oracle runs Kiln's own Python klippy (upstream Klipper at
the pin plus Kiln's patches and extras) this way on the laptop, in a
sandbox that recreates the printer's paths and config, for a set of G-code
files. kiln-host runs the same files and config.

Compared, per board:
- the MCU messages, decoded per object id: byte for byte, no clock
  tolerance;
- a float trace of every value handed to Klipper's C helpers (trapq,
  step generation): bit for bit on x86-64;
- the G-code responses and log, exit code, and the files klippy writes
  (`variables.cfg`, save state).

The file sets cover motion, G-code, macros (Jinja2 templates), homing,
probing and bed mesh, heaters, fans and outputs, the TMC drivers, the
accelerometer, the API (webhooks), Kiln OS's own modules (IFS
filament changer, nozzle guard, resume, wizard and others), and the
print paths: sliced files as OrcaSlicer writes them, Kiln OS's print
start, and the commands Fluidd, Mainsail and HelixScreen send.

## Config cases

461 config variants (Kiln OS's config with plugins on and off, broken
configs, wrong values) are loaded by both hosts: the same errors and
warnings, word for word, and the same objects. A config kiln-host can't
handle is refused with a clear message, never guessed.

## Live behaviour: replays

Batch mode has no real time. For what depends on timing (timers, the
reactor, serial retransmits, the IFS conversation, heaters' control
loops), Python klippy runs against scripted boards and records a trace;
kiln-host replays the same scenario and must give the same trace. 180
scenarios at the time of writing, each also run with deliberate changes
to show that the comparison notices them. A test rig with fake boards and
Moonraker, Fluidd, Mainsail and HelixScreen checks the whole stack.

## x86-64 and MIPS

Every oracle comparison runs twice: the x86-64 build, and the printer's
MIPS build (`rust/build.sh`, MIPS32r5, FP64, NaN2008) under
`qemu-mipsel-static -cpu P5600`. On MIPS the MCU messages are still byte
for byte; the float trace may differ by at most 3 ulp where the printer's
glibc math functions (exp, pow, sin, ...) round differently from the
laptop's. qemu checks correctness, not timing: timing is measured on the
printer.

## Mutants

A check that never fails proves nothing. For every ported piece the code
is changed on purpose (an operator, an order, a constant, a skipped
branch) and the change must make a check fail. The rig's checks run a
list of such mutants on every run.

## Coverage of Kiln OS's Python

Kiln OS's own Python (its klippy extras and their tests) is listed item by
item: 2156 of 2156 items are mapped to a test or justified (for example
code only reachable on hardware that the AD5X doesn't have).

## On the printer

Batch files were also run on the printer itself (kiln-host's output equal
to Python klippy's on the same printer), and kiln-host has run live on a
real AD5X (start, homing, heating, fans, an IFS unload and load). Real
test prints start with Kiln OS v1.2.0-rc2, where kiln-host is an opt-in
choice. The port of bleeding-edge 977eab87, in Kiln OS v1.3.1-rc1, is
installed on a real AD5X and passed the install check there (Klipper
ready, the version, status and log checks; the check moves and heats
nothing). It hasn't printed yet, and the changes since then haven't run
on a printer.

## What runs here and what needs Kiln OS

In this repository: `cargo build`, `cargo test --workspace` (and with
`--features kiln-host/test-harness,kiln-config/test-harness`), the MIPS
build with `rust/build.sh`, and the qemu test runs
(`rust/kiln-chelper/cross-test.sh`, `rust/kiln-host/cross-test.sh`). The
tests use data from klippy that is stored in the repository
(`rust/*/tests/data`, `data/`). kiln-motion's longest sequence,
`tests/seq/11-dense-curves.gcode`, is made by `tests/gen_dense.py`
(curves, retracts, layer changes), not sliced from a model.

The oracle itself (making those references with Python klippy) needs the
Kiln OS tree and its tools: `tools/edge-oracle*`, and the scripts kept here
for reference, `rust/kiln-proto/check-oracle.sh`,
`rust/kiln-motion/check-oracle.sh`, `rust/kiln-serial/tests/batch_ref.sh`,
and the `*.py` reference generators under `rust/*/tests/`. Comments in the
code that point at `docs/bleeding-edge.md` or `tools/` refer to the Kiln OS
tree (https://github.com/kilnos-labs/kiln-os).
