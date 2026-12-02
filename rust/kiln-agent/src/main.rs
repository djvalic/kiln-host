//! kiln-agent: S68ad5x-update-agent's request loop in Rust (docs/
//! bleeding-edge.md, "Stage 13"). The init script starts it with the
//! owner's switch (/data/ad5x/kiln-agent.enable) and runs its own loop
//! again when this ends other than after a reboot or power-off (exit 0).
//!
//!   kiln-agent run  [--script PATH]   the loop (a round every 3 s)
//!   kiln-agent once [--script PATH]   one round (tests)
//!
//! PATH is the init script (default /etc/init.d/S68ad5x-update-agent):
//! the IFS switch's job and the requests this leaves to the shell run as
//! "PATH ifs-job ..." and "PATH step ...".

mod agent;
mod sys;
mod text;

use std::process::exit;

const SCRIPT: &str = "/etc/init.d/S68ad5x-update-agent";

fn usage() -> ! {
    eprintln!("usage: kiln-agent run|once [--script PATH]");
    exit(2)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mode = match args.first().map(String::as_str) {
        Some("run") => "run",
        Some("once") => "once",
        Some("--version") => {
            println!("kiln-agent {}", env!("CARGO_PKG_VERSION"));
            return;
        }
        _ => usage(),
    };
    let mut script = SCRIPT.to_string();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--script" if i + 1 < args.len() => {
                script = args[i + 1].clone();
                i += 2;
            }
            _ => usage(),
        }
    }
    if !script.starts_with('/') {
        eprintln!("kiln-agent: --script needs an absolute path");
        exit(2);
    }
    // files this creates are readable by klipper and www-data (S68's umask)
    sys::umask(0o022);
    sys::tzset();
    let mut a = match agent::Agent::from_env(script) {
        Ok(a) => a,
        Err(e) => {
            eprintln!("kiln-agent: {e}");
            exit(2)
        }
    };
    let logp = a.log_path();
    std::panic::set_hook(Box::new(move |info| {
        if let Ok(mut f) = sys::append_nofollow(&logp) {
            use std::io::Write;
            let _ = writeln!(f, "{} kiln-agent: {}", sys::now_stamp(), info);
        }
    }));
    if mode == "once" {
        a.agent_once();
        return;
    }
    let parent = sys::getppid();
    sys::die_with_parent();
    if sys::getppid() != parent {
        exit(3);
    }
    loop {
        a.reap();
        if a.agent_once().is_some() {
            // S68's "exit 0" after a reboot or power-off
            exit(0);
        }
        std::thread::sleep(std::time::Duration::from_secs(3));
    }
}
