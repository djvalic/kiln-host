//! The oracle's test module tools/edge-oracle/kiln/edge_p.py (stage 7 P):
//! EDGE_P WAIT=1 (ad5x_plugins' jobs and update.sh runs to their end),
//! ANSWER=TEXT (root's answer to the request), BACK=DIR (a clone one
//! commit back), SHOW=PATH (a file's lines), ORIGIN=DIR URL=URL (the
//! clone's origin set to URL), LOCK=PATH / UNLOCK=PATH (an empty file made
//! / removed), CHECKOUT=DIR REF=REF (the clone at REF), COPY=SRC TO=DST
//! (a file written over another: a hand edit), APPEND=SRC TO=DST (a file
//! added at another's end). The batch clock
//! is not wall time: before each pause the running git process is waited
//! for (wall time), as klippy's poll timer would see it end in wall time.

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};
use kiln_config::pyos;
use kiln_motion::gcode::GCodeCommand;

use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;

// edge_p.EdgeP.__init__
pub fn load_config(p: &mut Printer, _config: &ConfigWrapper) -> kiln_config::Result<Object> {
    p.lookup_object("gcode")?;
    p.register_command("EDGE_P")?;
    load::ported(p, &["EDGE_P"])?;
    Ok(Rc::new(()))
}

// EdgeP._wait
fn wait(h: &mut Host, cond: &dyn Fn(&mut Host) -> bool, what: &str) -> CResult {
    let end = std::time::Instant::now() + std::time::Duration::from_secs(60);
    while cond(h) {
        if std::time::Instant::now() > end {
            return Err(cerr(format!("EDGE_P: {what}")));
        }
        super::ad5x_plugins::wait_child(h, 1.);
        let t = h.monotonic() + 0.05;
        h.pause(t);
    }
    Ok(())
}

// EdgeP.cmd_EDGE_P
pub fn cmd_edge_p(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    let Some(agent) = super::ad5x_plugins::agent_dir(h) else {
        return Err(cerr("kiln-host: EDGE_P needs [ad5x_plugins]"));
    };
    if let Some(path) = gcmd.get("SHOW", Some("\0"))?.filter(|s| s != "\0") {
        let text = std::fs::read_to_string(&path).unwrap_or_else(|_| "missing".into());
        h.respond_info(&format!("edge_p: {path}\n{text}"), true);
        return Ok(());
    }
    if let Some(d) = gcmd.get("BACK", Some("\0"))?.filter(|s| s != "\0") {
        let git = |a: &[&str]| std::process::Command::new("git").arg("-C").arg(&d).args(a).output();
        match git(&["reset", "-q", "--hard", "HEAD~1"]) {
            Ok(o) if o.status.success() => {}
            _ => return Err(cerr(format!("EDGE_P: git reset in {d} failed"))),
        }
        let rev = git(&["rev-parse", "--short", "HEAD"]).map_err(|e| cerr(e.to_string()))?;
        h.respond_info(&format!("edge_p: {d} back at {}", kiln_py::strip(&String::from_utf8_lossy(&rev.stdout))), true);
        return Ok(());
    }
    if let Some(d) = gcmd.get("ORIGIN", Some("\0"))?.filter(|s| s != "\0") {
        let url = gcmd.get("URL", None)?.unwrap_or_default();
        match std::process::Command::new("git").args(["-C", &d, "remote", "set-url", "origin", &url]).status() {
            Ok(st) if st.success() => {}
            _ => return Err(cerr(format!("EDGE_P: git remote set-url in {d} failed"))),
        }
        h.respond_info(&format!("edge_p: {d} origin {url}"), true);
        return Ok(());
    }
    if let Some(d) = gcmd.get("CHECKOUT", Some("\0"))?.filter(|s| s != "\0") {
        let r = gcmd.get("REF", None)?.unwrap_or_default();
        match std::process::Command::new("git").args(["-C", &d, "checkout", "-q", &r]).status() {
            Ok(st) if st.success() => {}
            _ => return Err(cerr(format!("EDGE_P: git checkout in {d} failed"))),
        }
        h.respond_info(&format!("edge_p: {d} at {r}"), true);
        return Ok(());
    }
    if let Some(src) = gcmd.get("COPY", Some("\0"))?.filter(|s| s != "\0") {
        let dst = gcmd.get("TO", None)?.unwrap_or_default();
        let data = std::fs::read(&src).map_err(|e| cerr(e.to_string()))?;
        std::fs::write(&dst, data).map_err(|e| cerr(e.to_string()))?;
        h.respond_info(&format!("edge_p: {dst} written from {src}"), true);
        return Ok(());
    }
    if let Some(src) = gcmd.get("APPEND", Some("\0"))?.filter(|s| s != "\0") {
        use std::io::Write;
        let dst = gcmd.get("TO", None)?.unwrap_or_default();
        let data = std::fs::read(&src).map_err(|e| cerr(e.to_string()))?;
        let mut f = std::fs::OpenOptions::new().append(true).open(&dst).map_err(|e| cerr(e.to_string()))?;
        f.write_all(&data).map_err(|e| cerr(e.to_string()))?;
        h.respond_info(&format!("edge_p: {src} added to {dst}"), true);
        return Ok(());
    }
    if let Some(path) = gcmd.get("LOCK", Some("\0"))?.filter(|s| s != "\0") {
        std::fs::OpenOptions::new().write(true).create_new(true).open(&path).map_err(|e| cerr(e.to_string()))?;
        h.respond_info(&format!("edge_p: {path} locked"), true);
        return Ok(());
    }
    if let Some(path) = gcmd.get("UNLOCK", Some("\0"))?.filter(|s| s != "\0") {
        std::fs::remove_file(&path).map_err(|e| cerr(e.to_string()))?;
        h.respond_info(&format!("edge_p: {path} unlocked"), true);
        return Ok(());
    }
    if let Some(answer) = gcmd.get("ANSWER", Some("\0"))?.filter(|s| s != "\0") {
        let request = pyos::join(&agent, "plugin-request");
        let r = request.clone();
        wait(h, &move |_| !std::path::Path::new(&r).exists(), "no request")?;
        let text = std::fs::read_to_string(&request).map_err(|e| cerr(e.to_string()))?;
        let lines: Vec<String> = kiln_config::modules::kiln_plugins::splitlines(&text);
        let tar = pyos::join(&agent, &format!("plugin-{}.tar", lines.get(1).map(String::as_str).unwrap_or("")));
        let size = std::fs::metadata(&tar).map(|m| m.len().to_string()).unwrap_or_else(|_| "None".into());
        h.respond_info(&format!("edge_p: request {}, tar {size}", lines.join(" ")), true);
        let body = if answer == "-" { String::new() } else { format!("{answer}\n") };
        std::fs::write(pyos::join(&agent, "plugin-status"), body).map_err(|e| cerr(e.to_string()))?;
    }
    wait(h, &|h| super::ad5x_plugins::busy(h), "the job still runs")
}
