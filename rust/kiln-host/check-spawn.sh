#!/bin/bash
# dev/spawn.rs starts children through posix_spawn, not fork (a fork from
# klippy with mlockall on copies the locked pages' mappings; std's Command
# falls back to fork when it must, e.g. a pre_exec closure or a bare
# program name with a replaced PATH), and start_new_session is
# POSIX_SPAWN_SETSID (docs/bleeding-edge.md, "Stage 7 K0"). Runs kiln-host's
# test dev::spawn::tests::setsid_in_child (two spawns: one with a new
# session, one without) under strace (x86-64) or qemu-mipsel's -strace
# (the MIPS build: the flags the program asks the kernel for) and checks:
#   - every process the test's process makes (a clone without
#     CLONE_THREAD, fork or vfork) is a clone with CLONE_VM and
#     CLONE_VFORK (glibc's posix_spawn), two of them;
#   - exactly one of those children calls setsid() (the new session).
# usage: rust/kiln-host/check-spawn.sh [--mips HOST_DIR]
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
mips=
[ "${1:-}" = --mips ] && mips=$(cd "$2" && pwd)
cd "$here/.."
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
test=dev::spawn::tests::setsid_in_child
if [ -z "$mips" ]; then
    command -v strace >/dev/null || { echo "check-spawn: needs strace" >&2; exit 1; }
    bin=$(cargo test --release --locked -p kiln-host --bin kiln-host --no-run --message-format=json 2>/dev/null |
        sed -n 's/.*"executable":"\([^"]*\)".*/\1/p')
    strace -f -qq -e trace=clone,clone3,fork,vfork,setsid -o "$tmp/trace" "$bin" "$test" --test-threads=1 -q > "$tmp/out" 2>&1
    label=x86-64
else
    sysroot=$mips/mipsel-buildroot-linux-gnu/sysroot
    bin=$(PATH=$mips/bin:$PATH cargo test --release --locked -p kiln-host --bin kiln-host --no-run \
        --config 'profile.release.panic="unwind"' -Zbuild-std -Zjson-target-spec \
        --target "$here/../targets/mipsel-kiln-linux-gnu.json" --message-format=json 2>/dev/null |
        sed -n 's/.*"executable":"\([^"]*\)".*/\1/p')
    # the result from a plain run (qemu's trace lines interleave with the
    # test's output), the trace from a second one
    qemu-mipsel-static -cpu P5600 -L "$sysroot" "$bin" "$test" --test-threads=1 -q > "$tmp/out" 2>&1
    QEMU_STRACE=1 qemu-mipsel-static -cpu P5600 -L "$sysroot" "$bin" "$test" --test-threads=1 -q > "$tmp/trace" 2>&1
    label=mips
fi
grep -q 'test result: ok. 1 passed' "$tmp/out" || { cat "$tmp/out" | tail -20; echo "check-spawn: $label: the test failed" >&2; exit 1; }
python3 - "$tmp/trace" "$label" <<'EOF'
import re, sys
lines = open(sys.argv[1], errors='replace').read().split('\n')
label = sys.argv[2]
# qemu's -strace can put a second process's call on the same line, after
# an unfinished one (a vfork child's setsid after the parent's "wait4(...)"):
# a call starts at the line's start or right after a ')'
CALL = re.compile(r'(?:^|(?<=\)))(\d+) (clone3|clone|fork|vfork|setsid)\((.*)')
RES = re.compile(r'= (\d+)')
pending = {}
calls = []      # (pid, name, args, result)
for l in lines:
    m = CALL.search(l)
    if m:
        pid, name, rest = int(m.group(1)), m.group(2), m.group(3)
        if '<unfinished' in rest:
            pending[pid] = (name, rest)
            continue
        r = RES.search(rest)
        calls.append((pid, name, rest, int(r.group(1)) if r else None))
        continue
    m = re.match(r'^(\d+) <\.\.\. (clone3|clone|fork|vfork) resumed>.*= (\d+)', l)
    if m and int(m.group(1)) in pending:
        name, rest = pending.pop(int(m.group(1)))
        calls.append((int(m.group(1)), name, rest, int(m.group(3))))
# the test process: the first pid seen, and its threads
first = calls[0][0] if calls else None
group = {first}
for pid, name, args, res in calls:
    if pid in group and name.startswith('clone') and 'CLONE_THREAD' in args and res:
        group.add(res)
children, bad = [], []
for pid, name, args, res in calls:
    if pid not in group or name == 'setsid':
        continue
    if name.startswith('clone') and 'CLONE_THREAD' in args:
        continue
    if name.startswith('clone') and 'CLONE_VM' in args and 'CLONE_VFORK' in args:
        children.append(res)
    else:
        bad.append('%s(%s' % (name, args[:120]))
setsids = [pid for pid, name, args, res in calls if name == 'setsid' and pid in children]
ok = not bad and len(children) == 2 and len(setsids) == 1
print('%s spawn: %d children by posix_spawn (clone CLONE_VM|CLONE_VFORK), %d by fork, %d setsid in a child: %s'
      % (label, len(children), len(bad), len(setsids), 'ok' if ok else 'WRONG'))
for b in bad:
    print('    not posix_spawn:', b)
sys.exit(0 if ok else 1)
EOF
