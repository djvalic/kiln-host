# Klipper's chelper C (vendored)

The files in `klippy/chelper/` are Klipper's own C helpers, unchanged,
from upstream Klipper commit 29d4ec2d6d840ee839333306003a400da186d41d
(https://github.com/Klipper3d/klipper/tree/29d4ec2d6d840ee839333306003a400da186d41d/klippy/chelper).
Klipper is by Kevin O'Connor and contributors, licensed under the GNU
GPLv3 (`COPYING`); each file keeps its own header.

`../../build.rs` compiles them with klippy's own flags and refuses to
build unless every file's sha256 matches `../../chelper-source.txt`,
the list the equivalence vectors (`tests/data/vectors.json`) were made
with. `.kiln-stamp` holds the Klipper commit and the hash of Kiln OS's
Klipper patches the vectors were made with (none of those patches touches
chelper). To build from another Klipper checkout instead, set
`KILN_CHELPER_KLIPPER` to it (it needs a `.kiln-stamp` too).
