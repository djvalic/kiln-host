// Builds Klipper's chelper C (vendor/klipper: the pinned upstream files)
// into one static library, with klippy's own compile flags
// (klippy/chelper/__init__.py COMPILE_ARGS), as an LTO partial link so
// -fwhole-program keeps only the __visible functions, as in c_helper.so.
//
// The checkout: $KILN_CHELPER_KLIPPER, default vendor/klipper (Klipper's
// chelper files at the pinned commit). The build fails unless its .kiln-stamp
// (Klipper commit + patch hash) and every source file's sha256 match
// chelper-source.txt, which tests/gen_vectors.py writes together with the
// equivalence vectors.
use std::env;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::Command;

// klippy/chelper SOURCE_FILES minus serialqueue.c and pollreactor.c (the
// serial side is rust/kiln-serial; csrc/kiln_sq_shim.c stands in for the
// serialqueue functions steppersync.c and trdispatch.c call).
const SOURCES: &[&str] = &[
    "pyhelper.c", "stepcompress.c", "steppersync.c", "itersolve.c", "trapq.c",
    "msgblock.c", "kin_cartesian.c", "kin_corexy.c", "kin_corexz.c",
    "kin_delta.c", "kin_deltesian.c", "kin_polar.c", "kin_rotary_delta.c",
    "kin_winch.c", "kin_extruder.c", "kin_shaper.c", "kin_idex.c",
    "kin_generic.c", "trdispatch.c",
];
const HEADERS: &[&str] = &[
    "compiler.h", "list.h", "serialqueue.h", "stepcompress.h", "steppersync.h",
    "itersolve.h", "pyhelper.h", "trapq.h", "pollreactor.h", "msgblock.h",
];
// COMPILE_ARGS minus "-shared -o", plus "-r -nostdlib" (partial link)
const COMPILE_ARGS: &[&str] = &[
    "-Wall", "-g", "-O2", "-fPIC", "-flto", "-fwhole-program",
    "-fno-use-linker-plugin",
];
const SSE_FLAGS: &[&str] = &["-mfpmath=sse", "-msse2"];
// The AD5X (Ingenic X2600), as rust/targets/mipsel-kiln-linux-gnu.json
const KILN_MIPS_FLAGS: &[&str] = &[
    "-march=mips32r5", "-mhard-float", "-mfp64", "-mnan=2008", "-mabs=2008",
];

fn main() {
    let crate_dir = PathBuf::from(env::var("CARGO_MANIFEST_DIR").unwrap());
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    let target = env::var("TARGET").unwrap();
    let arch = env::var("CARGO_CFG_TARGET_ARCH").unwrap();
    println!("cargo:rerun-if-env-changed=KILN_CHELPER_KLIPPER");
    println!("cargo:rerun-if-changed=chelper-source.txt");
    println!("cargo:rerun-if-changed=csrc/kiln_sq_shim.c");
    println!("cargo:rerun-if-changed=build.rs");

    let klipper = match env::var_os("KILN_CHELPER_KLIPPER") {
        Some(p) => PathBuf::from(p),
        None => crate_dir.join("vendor/klipper"),
    };
    let chelper = klipper.join("klippy/chelper");
    if !chelper.join("stepcompress.c").exists() {
        fail(&format!(
            "no chelper sources at {} (vendor/klipper has them; \
             KILN_CHELPER_KLIPPER names another Klipper checkout)",
            klipper.display()));
    }

    // --- source check against chelper-source.txt ----------------------------
    let stamp_path = klipper.join(".kiln-stamp");
    println!("cargo:rerun-if-changed={}", stamp_path.display());
    let stamp = fs::read_to_string(&stamp_path).unwrap_or_default();
    let mut sw = stamp.split_whitespace();
    let (commit, patches) = (sw.next().unwrap_or("?"), sw.next().unwrap_or("?"));
    let lock = fs::read_to_string(crate_dir.join("chelper-source.txt"))
        .unwrap_or_else(|_| fail("chelper-source.txt missing (run tests/gen_vectors.py)"));
    let mut want_files = Vec::new();
    let mut problems = Vec::new();
    for line in lock.lines() {
        let f: Vec<&str> = line.split_whitespace().collect();
        match f.as_slice() {
            ["klipper_commit", v] if *v != commit =>
                problems.push(format!("Klipper commit {commit}, tests made with {v}")),
            ["patches_sha256", v] if *v != patches =>
                problems.push(format!("patches sha256 {patches}, tests made with {v}")),
            ["file", sha, name] => want_files.push((name.to_string(), sha.to_string())),
            _ => {}
        }
    }
    let mut have: Vec<&str> = SOURCES.iter().chain(HEADERS).copied().collect();
    have.sort();
    let mut listed: Vec<&str> = want_files.iter().map(|(n, _)| n.as_str()).collect();
    listed.sort();
    if have != listed {
        problems.push(format!("file list differs: build {have:?}, lock {listed:?}"));
    }
    for (name, sha) in &want_files {
        let p = chelper.join(name);
        println!("cargo:rerun-if-changed={}", p.display());
        let got = fs::read(&p).map(|d| hex(&sha256(&d))).unwrap_or_else(|_| "missing".into());
        if &got != sha {
            problems.push(format!("{name}: sha256 {got}, tests made with {sha}"));
        }
    }
    if !problems.is_empty() {
        fail(&format!(
            "chelper source at {} differs from what tests/data/vectors.json \
             was made with:\n  {}\nRegenerate: tests/gen_vectors.py (then \
             review the diff of chelper-source.txt and vectors.json).",
            chelper.display(), problems.join("\n  ")));
    }

    // --- compiler (cc crate finds it; flags are klippy's, not cc's) ---------
    let mut ccb = cc::Build::new();
    let is_kiln = target.contains("kiln") || arch == "mips";
    let cc_env_set = ["CC", &format!("CC_{target}"), &format!("CC_{}", target.replace('-', "_"))]
        .iter().any(|v| env::var_os(v).is_some());
    if is_kiln && !cc_env_set {
        ccb.compiler("mipsel-buildroot-linux-gnu-gcc");
        ccb.archiver("mipsel-buildroot-linux-gnu-ar");
    }
    let tool = ccb.get_compiler();
    let gcc = tool.path().to_path_buf();
    let mut args: Vec<String> = Vec::new();
    if is_kiln {
        args.extend(KILN_MIPS_FLAGS.iter().map(|s| s.to_string()));
    } else if gcc_accepts(&gcc, SSE_FLAGS) {
        // klippy: check_gcc_option(SSE_FLAGS)
        args.extend(SSE_FLAGS.iter().map(|s| s.to_string()));
    }
    args.extend(COMPILE_ARGS.iter().map(|s| s.to_string()));
    let flags = args.join(" ");

    let obj = out.join("kiln_chelper.o");
    let mut cmd = Command::new(&gcc);
    cmd.args(&args).args(["-r", "-nostdlib", "-I"]).arg(&chelper)
        .arg("-o").arg(&obj);
    for s in SOURCES {
        cmd.arg(chelper.join(s));
    }
    cmd.arg(crate_dir.join("csrc/kiln_sq_shim.c"));
    run(&mut cmd, "compile chelper");

    let lib = out.join("libkiln_chelper.a");
    let _ = fs::remove_file(&lib);
    let mut ar = ccb.get_archiver();
    ar.arg("crs").arg(&lib).arg(&obj);
    run(&mut ar, "archive chelper");

    let version = Command::new(&gcc).arg("-dumpfullversion").output()
        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
        .unwrap_or_default();
    let mut info = format!(
        "klipper_commit {commit}\npatches_sha256 {patches}\nchelper_dir {}\n\
         cc {} {version}\ncflags {flags} -r -nostdlib\ntarget {target}\nsources",
        chelper.display(), gcc.display());
    for s in SOURCES {
        info.push(' ');
        info.push_str(s);
    }
    info.push_str(" +csrc/kiln_sq_shim.c\n");
    fs::write(out.join("chelper-build.txt"), &info).unwrap();
    println!("cargo:rustc-env=KILN_CHELPER_KLIPPER_COMMIT={commit}");
    println!("cargo:rustc-env=KILN_CHELPER_PATCHES_SHA256={patches}");
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=kiln_chelper");
    println!("cargo:rustc-link-lib=m");
}

fn fail(msg: &str) -> ! {
    eprintln!("kiln-chelper: {msg}");
    panic!("kiln-chelper: {msg}");
}

fn run(cmd: &mut Command, what: &str) {
    let st = cmd.status().unwrap_or_else(|e| fail(&format!("{what}: {e}: {cmd:?}")));
    if !st.success() {
        fail(&format!("{what} failed ({st}): {cmd:?}"));
    }
}

fn gcc_accepts(gcc: &Path, opts: &[&str]) -> bool {
    Command::new(gcc).args(opts).args(["-S", "-o", "/dev/null", "-xc", "/dev/null"])
        .stdout(std::process::Stdio::null()).stderr(std::process::Stdio::null())
        .status().map(|s| s.success()).unwrap_or(false)
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

// SHA-256 (FIPS 180-4); small enough to keep the build free of extra crates.
fn sha256(data: &[u8]) -> [u8; 32] {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
        0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
        0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
        0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
        0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
        0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
        0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
        0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
        0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
        0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c,
        0x1f83d9ab, 0x5be0cd19,
    ];
    let mut msg = data.to_vec();
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&((data.len() as u64) * 8).to_be_bytes());
    for chunk in msg.chunks(64) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes(chunk[4 * i..4 * i + 4].try_into().unwrap());
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16].wrapping_add(s0).wrapping_add(w[i - 7]).wrapping_add(s1);
        }
        let mut v = h;
        for i in 0..64 {
            let s1 = v[4].rotate_right(6) ^ v[4].rotate_right(11) ^ v[4].rotate_right(25);
            let ch = (v[4] & v[5]) ^ (!v[4] & v[6]);
            let t1 = v[7].wrapping_add(s1).wrapping_add(ch).wrapping_add(K[i]).wrapping_add(w[i]);
            let s0 = v[0].rotate_right(2) ^ v[0].rotate_right(13) ^ v[0].rotate_right(22);
            let maj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
            let t2 = s0.wrapping_add(maj);
            v = [t1.wrapping_add(t2), v[0], v[1], v[2], v[3].wrapping_add(t1), v[4], v[5], v[6]];
        }
        for i in 0..8 {
            h[i] = h[i].wrapping_add(v[i]);
        }
    }
    let mut r = [0u8; 32];
    for i in 0..8 {
        r[4 * i..4 * i + 4].copy_from_slice(&h[i].to_be_bytes());
    }
    r
}
