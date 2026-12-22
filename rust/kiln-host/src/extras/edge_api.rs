//! The oracle's test module [edge_api] (tools/edge-oracle/api/edge_api.py),
//! as kiln-host runs it: socketpair clients wrapped in the Api's
//! ClientConnection, EDGE_API LOAD/REQ/TICK/CLOSE, each client's bytes in
//! OUTPUT/api-C.out with a marker per EDGE_API line. The same rules as
//! the Python module: the connections' fds are not on the reactor (reads
//! at REQ, writes drained at each marker); the requests of one REQ run in
//! order, at once up to the first one that waits (BLOCKING), from there
//! as reactor callbacks; REQ and TICK pause until each of those is done
//! or waits on the G-code mutex or a query; the query timer only runs at
//! TICK; the batch-mode exit waits for the requests in flight (except
//! queries no TICK answers); the request logs dumped at
//! klippy:analyze_shutdown. Not for printers.

use std::cell::Cell;
use std::io::{Read, Write};
use std::os::unix::net::UnixStream;
use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{Object, Printer};
use kiln_motion::gcode::{Check, GCodeCommand};

use super::pkg_w::{self, ReqCell, ReqState, Sock};
use crate::gcode::{cerr, CResult};
use crate::load;
use crate::printer::Host;
use crate::webhooks::ConnId;

/// edge_api.py BLOCKING
const BLOCKING: &[&str] = &[
    "objects/query",
    "objects/subscribe",
    "gcode/script",
    "gcode/restart",
    "gcode/firmware_restart",
    "pause_resume/pause",
    "pause_resume/resume",
    "pause_resume/cancel",
    "query_endstops/status",
    "bed_mesh/dump_mesh",
];

pub struct Client {
    pub name: String,
    pub uid: ConnId,
    /// the client's end (None: closed by CLOSE)
    pub csock: Option<UnixStream>,
    pub out: std::fs::File,
}

/// edge_api.py EdgeApi
pub struct EdgeApi {
    pub names: Vec<String>,
    pub req_dir: String,
    pub out_dir: String,
    pub requests: Vec<Vec<u8>>,
    pub clients: Vec<Client>,
    /// the request greenlets in flight
    pub active: Vec<ReqCell>,
}

// edge_api.EdgeApi.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let names: Vec<String> = config
        .getlist("clients")
        .d(kiln_config::py::PyVal::Tuple(vec!["a".into(), "b".into()]))
        .val()?
        .items()
        .unwrap_or(&[])
        .iter()
        .map(|v| v.py_str())
        .collect();
    let req_dir = config.get("requests").d("/opt/edge/api").val()?.py_str();
    let out_dir = config.get("output").d("/tmp").val()?.py_str();
    // the set's SD card files, next to gcode/sd's
    let sd_files = config.get("sd_files").none().val()?;
    let sd_dir = config.get("sd_dir").d("/home/klipper/printer_data/gcodes").val()?.py_str();
    if let Some(dir) = sd_files.as_str().map(str::to_string) {
        let mut files: Vec<_> = std::fs::read_dir(&dir).map_err(|e| kiln_config::Error::internal("OSError", e.to_string()))?.flatten().collect();
        kiln_py::sort_by_key(&mut files, |f| f.file_name());
        for f in files {
            std::fs::copy(f.path(), std::path::Path::new(&sd_dir).join(f.file_name()))
                .map_err(|e| kiln_config::Error::internal("OSError", e.to_string()))?;
        }
    }
    p.lookup_object("gcode")?;
    p.register_command_not_ready("EDGE_API")?;
    load::ported(p, &["EDGE_API"])?;
    super::modules(p).borrow_mut().x.pkg_w.edge =
        Some(EdgeApi { names, req_dir, out_dir, requests: Vec::new(), clients: Vec::new(), active: Vec::new() });
    load::on(p, "klippy:ready", |h, _| {
        ready(h);
        Ok(())
    });
    load::on(p, "klippy:disconnect", |h, _| {
        disconnect(h);
        Ok(())
    });
    load::on(p, "klippy:analyze_shutdown", |h, _| {
        pkg_w::with_api(h, |a, h| a.analyze_shutdown(h));
        Ok(())
    });
    Ok(Rc::new(()))
}

fn edge(h: &mut Host) -> &mut EdgeApi {
    h.pkg_w.edge.as_mut().expect("[edge_api]")
}

// EdgeApi._ready
fn ready(h: &mut Host) {
    for name in edge(h).names.clone() {
        let (ksock, csock) = UnixStream::pair().expect("socketpair");
        ksock.set_nonblocking(true).unwrap();
        csock.set_nonblocking(true).unwrap();
        let uid = pkg_w::new_uid(h);
        h.pkg_w.socks.push(Sock { uid, stream: ksock, fd: None });
        pkg_w::with_api(h, |a, h| a.server.accept(h, uid));
        let path = format!("{}/api-{name}.out", edge(h).out_dir);
        let out = std::fs::File::create(&path).unwrap_or_else(|e| panic!("kiln-host: {path}: {e}"));
        edge(h).clients.push(Client { name, uid, csock: Some(csock), out });
    }
}

// EdgeApi._disconnect
fn disconnect(h: &mut Host) {
    drain(h);
    for c in &mut edge(h).clients {
        let _ = c.out.write_all(b"--- END\n");
        let _ = c.out.flush();
    }
}

/// The batch-mode exit's gcode:debuginput_exit handler: True when no
/// request is in flight (a query no TICK answers doesn't count)
pub fn debuginput_exit_ok(h: &mut Host) -> bool {
    let Some(e) = h.pkg_w.edge.as_mut() else { return true };
    e.active.retain(|s| s.get() != ReqState::Done);
    e.active.iter().all(|s| s.get() == ReqState::Query)
}

// EdgeApi._drain: everything received so far into the files
fn drain(h: &mut Host) {
    let n = edge(h).clients.len();
    for i in 0..n {
        loop {
            let c = &mut edge(h).clients[i];
            let Some(cs) = c.csock.as_mut() else { break };
            let mut buf = vec![0u8; 65536];
            match cs.read(&mut buf) {
                Ok(k) if k > 0 => {
                    c.out.write_all(&buf[..k]).unwrap();
                    continue;
                }
                Ok(_) => {}
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {}
                Err(e) => panic!("kiln-host: edge_api read: {e}"),
            }
            let uid = c.uid;
            let blocking = pkg_w::with_api(h, |a, _| a.server.get(uid).map(|c| c.is_blocking).unwrap_or(false));
            if blocking {
                let left = pkg_w::with_api(h, |a, h| {
                    a.server.do_send(h, uid);
                    a.server.get(uid).map(|c| !c.send_buffer().is_empty()).unwrap_or(false)
                });
                if left {
                    continue;
                }
            }
            break;
        }
        let _ = edge(h).clients[i].out.flush();
    }
}

fn marker(h: &mut Host, text: &str) {
    for c in &mut edge(h).clients {
        c.out.write_all(format!("--- {text}\n").as_bytes()).unwrap();
    }
}

// EdgeApi._run_callbacks: in order, at once up to the first request that
// waits, from there as reactor callbacks
fn run_callbacks(h: &mut Host, reqs: Vec<crate::webhooks::request::WebRequest>) {
    let mut is_async = false;
    for wr in reqs {
        is_async = is_async || BLOCKING.contains(&wr.get_method());
        if !is_async {
            pkg_w::run_request(h, wr, None);
            continue;
        }
        let st: ReqCell = Rc::new(Cell::new(ReqState::Running));
        edge(h).active.push(st.clone());
        pkg_w::schedule_request(h, wr, Some(st));
    }
}

/// Started greenlets that haven't run yet count as running (edge_api.py:
/// entry[0] None is not waiting)
fn settle(h: &mut Host) -> CResult {
    let deadline = h.monotonic() + 10.;
    loop {
        let e = edge(h);
        e.active.retain(|s| s.get() != ReqState::Done);
        if e.active.iter().all(|s| matches!(s.get(), ReqState::Mutex | ReqState::Query)) {
            return Ok(());
        }
        if h.monotonic() > deadline {
            return Err(cerr("EDGE_API: requests still running"));
        }
        let t = h.monotonic() + 0.001;
        h.pause(t);
    }
}

/// select([ksock]): data waiting on the klippy end
fn readable(h: &mut Host, uid: ConnId) -> bool {
    use std::os::fd::AsRawFd;
    let Some(s) = h.pkg_w.socks.iter().find(|s| s.uid == uid) else { return false };
    let mut pfd = libc::pollfd { fd: s.stream.as_raw_fd(), events: libc::POLLIN, revents: 0 };
    // SAFETY: one valid pollfd, timeout 0
    let n = unsafe { libc::poll(&mut pfd, 1, 0) };
    n > 0
}

/// EDGE_API (edge_api.py cmd_EDGE_API)
pub fn cmd_edge_api(h: &mut Host, gcmd: &mut GCodeCommand) -> CResult {
    drain(h);
    let raw = gcmd.get_raw_command_parameters();
    marker(h, &format!("EDGE_API {}", kiln_motion::py::strip(&raw)));
    if let Some(name) = gcmd.get_command_parameters().get("LIVE").cloned() {
        live(h, gcmd, &name)?;
        drain(h);
        return Ok(());
    }
    if let Some(load) = gcmd.get_command_parameters().get("LOAD").cloned() {
        let path = format!("{}/{load}.jsonl", edge(h).req_dir);
        let data = std::fs::read(&path).map_err(|e| crate::gcode::internal(format!("FileNotFoundError: {path}: {e}")))?;
        edge(h).requests = data.split(|&c| c == b'\n').map(|l| l.to_vec()).collect();
    }
    if let Some(req) = gcmd.get_command_parameters().get("REQ").cloned() {
        let name = gcmd.get("CLIENT", None)?.unwrap();
        let Some(ci) = edge(h).clients.iter().position(|c| c.name == name && c.csock.is_some()) else {
            return Err(cerr(format!("EDGE_API: no client '{name}'")));
        };
        let mut data = Vec::new();
        for n in req.split(',') {
            let i: usize = kiln_motion::py::strip(n).parse().map_err(|_| crate::gcode::internal(format!("ValueError: invalid literal for int() with base 10: '{n}'")))?;
            let line = edge(h).requests[i - 1].clone();
            if let Some(hx) = line.strip_prefix(b"#hex ") {
                let hx = String::from_utf8_lossy(hx);
                let hx = hx.trim();
                data.extend((0..hx.len()).step_by(2).map(|j| u8::from_str_radix(&hx[j..j + 2], 16).unwrap()));
            } else {
                data.extend_from_slice(&line);
                data.push(0x03);
            }
        }
        let c = &mut edge(h).clients[ci];
        let uid = c.uid;
        let cs = c.csock.as_mut().unwrap();
        let mut off = 0;
        while off < data.len() {
            match cs.write(&data[off..]) {
                Ok(k) => off += k,
                Err(e) => panic!("kiln-host: edge_api sendall: {e}"),
            }
        }
        let eventtime = h.monotonic();
        let mut reqs = Vec::new();
        while pkg_w::with_api(h, |a, _| !a.server.is_closed(uid)) && readable(h, uid) {
            reqs.extend(pkg_w::with_api(h, |a, h| a.server.process_received(h, uid, eventtime)));
        }
        run_callbacks(h, reqs);
        settle(h)?;
    }
    if gcmd.get_int("TICK", Some(Some(0)), Check::NONE)?.unwrap() != 0 {
        settle(h)?;
        let eventtime = match gcmd.get_float("EVENTTIME", Some(None), Check::NONE)? {
            Some(t) => t,
            None => h.monotonic(),
        };
        if h.pkg_w.edge_timer {
            pkg_w::query_round(h, eventtime);
        }
        settle(h)?;
    }
    if let Some(close) = gcmd.get_command_parameters().get("CLOSE").cloned() {
        let Some(ci) = edge(h).clients.iter().position(|c| c.name == close) else {
            return Err(cerr(format!("EDGE_API: no client '{close}'")));
        };
        let uid = edge(h).clients[ci].uid;
        edge(h).clients[ci].csock = None;
        let eventtime = h.monotonic();
        while pkg_w::with_api(h, |a, _| !a.server.is_closed(uid)) {
            let reqs = pkg_w::with_api(h, |a, h| a.server.process_received(h, uid, eventtime));
            run_callbacks(h, reqs);
        }
    }
    drain(h);
    Ok(())
}

/// EDGE_API LIVE=N REQ=...: the API server on a real socket (webhooks_
/// server.rs on the reactor's poll), a client thread sending each request
/// and waiting for its answer, the transcript in OUTPUT/api-live-N.out
fn live(h: &mut Host, gcmd: &GCodeCommand, name: &str) -> CResult {
    let path = format!("/tmp/edge-live-{name}.sock");
    super::webhooks_server::listen(h, &path).map_err(|e| cerr(format!("EDGE_API: {e}")))?;
    let req = gcmd.get("REQ", None)?.unwrap();
    let mut reqs = Vec::new();
    for n in req.split(',') {
        let i: usize = kiln_motion::py::strip(n).parse().map_err(|_| cerr("EDGE_API: REQ"))?;
        reqs.push(edge(h).requests[i - 1].clone());
    }
    let out_path = format!("{}/api-live-{name}.out", edge(h).out_dir);
    let done = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
    let d2 = done.clone();
    let p2 = path.clone();
    let t = std::thread::spawn(move || {
        let r = (|| -> std::io::Result<()> {
            let mut out = std::fs::File::create(&out_path)?;
            let mut s = UnixStream::connect(&p2)?;
            for (i, r) in reqs.iter().enumerate() {
                out.write_all(format!("--- live request {}\n", i + 1).as_bytes())?;
                let mut msg = r.clone();
                msg.push(0x03);
                s.write_all(&msg)?;
                let txt = String::from_utf8_lossy(r);
                if !txt.contains("\"id\"") || txt.contains("\"id\":null") {
                    continue;
                }
                let mut data = Vec::new();
                let mut buf = vec![0u8; 65536];
                while data.last() != Some(&0x03) {
                    let k = s.read(&mut buf)?;
                    if k == 0 {
                        break;
                    }
                    data.extend_from_slice(&buf[..k]);
                }
                out.write_all(&data)?;
            }
            out.write_all(b"--- live close\n")?;
            Ok(())
        })();
        if let Err(e) = r {
            eprintln!("kiln-host: EDGE_API LIVE client: {e}");
        }
        d2.store(true, std::sync::atomic::Ordering::SeqCst);
    });
    // QueryStatusHelper's own reactor timer meanwhile
    h.pkg_w.edge_live = true;
    let deadline = h.monotonic() + 10.;
    let mut err = None;
    loop {
        let mine: Vec<ConnId> = edge(h).clients.iter().map(|c| c.uid).collect();
        let live_clients = pkg_w::with_api(h, |a, _| a.server.clients.iter().filter(|c| !mine.contains(&c.uid)).count());
        if done.load(std::sync::atomic::Ordering::SeqCst) && live_clients == 0 {
            break;
        }
        if h.monotonic() > deadline {
            err = Some(cerr("EDGE_API: live client still running"));
            break;
        }
        let t = h.monotonic() + 0.001;
        h.pause(t);
    }
    h.pkg_w.edge_live = false;
    let _ = t.join();
    super::webhooks_server::stop_listening(h);
    match err {
        Some(e) => Err(e),
        None => Ok(()),
    }
}
