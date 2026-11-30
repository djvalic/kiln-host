// The greenlet shim (csrc/kiln_greenlet.c) with the AD5X's flags on the
// Kiln target, as kiln-chelper builds chelper.
fn main() {
    println!("cargo:rerun-if-changed=csrc/kiln_greenlet.c");
    // the selftest's wrong build (check.sh --wrong-fp)
    println!("cargo:rerun-if-env-changed=KILN_REACTOR_WRONG_FP");
    let target = std::env::var("TARGET").unwrap();
    let arch = std::env::var("CARGO_CFG_TARGET_ARCH").unwrap();
    let mut b = cc::Build::new();
    b.file("csrc/kiln_greenlet.c").opt_level(2).warnings(true);
    if target.contains("kiln") || arch == "mips" {
        b.compiler("mipsel-buildroot-linux-gnu-gcc");
        b.archiver("mipsel-buildroot-linux-gnu-ar");
        for f in ["-march=mips32r5", "-mhard-float", "-mfp64", "-mnan=2008", "-mabs=2008"] {
            b.flag(f);
        }
    }
    if std::env::var_os("KILN_REACTOR_WRONG_FP").is_some() {
        b.define("KILN_GL_WRONG_FP", None);
    }
    b.compile("kiln_greenlet");
}
