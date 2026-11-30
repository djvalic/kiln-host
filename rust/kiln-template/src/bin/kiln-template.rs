//! kiln-template: Klipper's templates without Python.
//!
//! --render-corpus CORPUS.json OUT.txt STATE.json...
//!     every template of tools/edge-oracle/jinja's corpus loaded and
//!     rendered for every state and parameter set, written as
//!     tools/edge-oracle/jinja/render.py writes klippy's (same contexts:
//!     macro, homing, ifs, plain; random seeded 0 per render)
//! --render NAME FILE [STATE.json]
//!     one template (the file's text) as a plain template; prints the
//!     output or klippy's error text
//! --stats   (with --render-corpus) timings and counts on stderr

use kiln_template::klipper::{context_set, create_template_context, macro_context, PrinterState, Recorder, TemplateWrapper};
use kiln_template::pyjson::{self, Json};
use kiln_template::value::{Dict, Value};
use std::io::Write;
use std::rc::Rc;

fn read(path: &str) -> String {
    std::fs::read_to_string(path).unwrap_or_else(|e| {
        eprintln!("kiln-template: {path}: {e}");
        std::process::exit(2)
    })
}

fn parse_json(path: &str) -> Json {
    pyjson::parse(&read(path)).unwrap_or_else(|e| {
        eprintln!("kiln-template: {path}: {e}");
        std::process::exit(2)
    })
}

fn repr_str(s: &str) -> String {
    kiln_py::repr_str(s)
}

/// a state file: {"objects": {name: status | null}}
fn load_state(path: &str) -> (String, Vec<(String, Option<Value>)>) {
    let j = parse_json(path);
    let name = std::path::Path::new(path).file_stem().unwrap().to_string_lossy().to_string();
    let objs = j
        .get("objects")
        .map(|o| {
            o.as_obj()
                .iter()
                .map(|(k, v)| (k.clone(), if matches!(v, Json::Null) { None } else { Some(pyjson::to_value(v)) }))
                .collect()
        })
        .unwrap_or_default();
    (name, objs)
}

/// render.py's set_objects: klippy's own gcode, webhooks and gcode_macro
/// objects first unless the state has them, then the state's objects
/// (`objs = dict(state); objs.update(macros)`)
fn compose(objs: &[(String, Option<Value>)], macros: &[(String, Value)]) -> PrinterState {
    let mut index: std::collections::HashMap<String, usize> = std::collections::HashMap::new();
    let mut merged: Vec<(String, Option<Value>)> = Vec::with_capacity(objs.len() + macros.len());
    for (k, v) in objs.iter().cloned().chain(macros.iter().map(|(k, v)| (k.clone(), Some(v.clone())))) {
        match index.get(&k) {
            Some(&i) => merged[i].1 = v,
            None => {
                index.insert(k.clone(), merged.len());
                merged.push((k, v));
            }
        }
    }
    let mut st = PrinterState::default();
    for b in ["gcode", "webhooks", "gcode_macro"] {
        if !merged.iter().any(|(n, _)| n == b) {
            st.objects.push((b.to_string(), None));
        }
    }
    for (k, v) in merged {
        let v = if k == "gcode_macro" { None } else { v };
        st.objects.push((k, v));
    }
    st
}

fn render_corpus(args: &[String], stats: bool) {
    let t0 = std::time::Instant::now();
    let corpus = parse_json(&args[0]);
    let out_path = &args[1];
    let states: Vec<(String, Vec<(String, Option<Value>)>)> = args[2..].iter().map(|p| load_state(p)).collect();
    let t_read = t0.elapsed();
    let mut files: Vec<(String, Vec<(String, Value)>)> = Vec::new();
    for f in corpus.get("files").map(|f| f.as_arr()).unwrap_or(&[]) {
        let path = f.get("path").and_then(|p| p.as_str()).unwrap_or("").to_string();
        let macros: Vec<(String, Value)> = f
            .get("macros")
            .map(|m| m.as_obj().iter().map(|(k, v)| (k.clone(), pyjson::to_value(v))).collect())
            .unwrap_or_default();
        files.push((path, macros));
    }
    let mut out = std::io::BufWriter::new(std::fs::File::create(out_path).unwrap_or_else(|e| {
        eprintln!("kiln-template: {out_path}: {e}");
        std::process::exit(2)
    }));
    let mut nrender = 0usize;
    let mut t_load = std::time::Duration::ZERO;
    let mut t_render = std::time::Duration::ZERO;
    let templates = corpus.get("templates").map(|t| t.as_arr()).unwrap_or(&[]);
    let mut cached_file = String::from("\0");
    let mut composed: Vec<Rc<PrinterState>> = Vec::new();
    for (ti, t) in templates.iter().enumerate() {
        let name = t.get("name").and_then(|n| n.as_str()).unwrap_or("");
        let file = t.get("file").and_then(|n| n.as_str()).unwrap_or("");
        let kind = t.get("kind").and_then(|n| n.as_str()).unwrap_or("plain");
        let script = t.get("script").and_then(|n| n.as_str()).unwrap_or("");
        writeln!(out, "## T{ti} {name} @ {file}").unwrap();
        let (section, _) = name.rsplit_once(':').unwrap_or((name, ""));
        // GCodeMacro.__init__: the section name, the template, the variables
        if kind == "macro" {
            let parts = kiln_py::split(section);
            if parts.len() > 2 {
                writeln!(out, "load: {}", repr_str(&format!("Name of section '{section}' contains illegal whitespace"))).unwrap();
                continue;
            }
            if parts.len() < 2 {
                writeln!(out, "load: {}", repr_str("list index out of range")).unwrap();
                continue;
            }
        }
        let tl = std::time::Instant::now();
        let tw = TemplateWrapper::new(name, script);
        t_load += tl.elapsed();
        let tw = match tw {
            Ok(tw) => tw,
            Err(e) => {
                writeln!(out, "load: {}", repr_str(e.text())).unwrap();
                continue;
            }
        };
        if let Some(e) = t.get("variables_error").and_then(|e| e.as_str()) {
            writeln!(out, "load: {}", repr_str(e)).unwrap();
            continue;
        }
        writeln!(out, "load: ok").unwrap();
        if kind == "load" {
            continue;
        }
        let variables: Vec<(String, Value)> = t
            .get("variables")
            .map(|m| m.as_obj().iter().map(|(k, v)| (k.clone(), pyjson::to_value(v))).collect())
            .unwrap_or_default();
        // the states with this file's macros (made once per file)
        if cached_file != file {
            let macros = files.iter().find(|(p, _)| p == file).map(|(_, m)| m.clone()).unwrap_or_default();
            composed = states.iter().map(|(_, objs)| Rc::new(compose(objs, &macros))).collect();
            cached_file = file.to_string();
        }
        let psets = t.get("param_sets").map(|p| p.as_arr()).unwrap_or(&[]);
        for ((sname, _), st) in states.iter().zip(composed.iter()) {
            for (pi, ps) in psets.iter().enumerate() {
                writeln!(out, "# S {sname} P{pi}").unwrap();
                nrender += 1;
                let params = ps.get("params").map(pyjson::to_value).unwrap_or(Value::None);
                let rawparams = ps.get("rawparams").map(pyjson::to_value).unwrap_or(Value::None);
                let ctx = match kind {
                    "macro" => {
                        // the variables fresh per render (render.py deep-copies them)
                        let vars: Vec<(String, Value)> =
                            variables.iter().map(|(k, v)| (k.clone(), kiln_template::value::deepcopy(v))).collect();
                        macro_context(&vars, st.clone(), params, rawparams)
                    }
                    "homing" | "ifs" => {
                        let mut c = create_template_context(st.clone());
                        context_set(&mut c, "params", params);
                        if kind == "homing" {
                            context_set(&mut c, "rawparams", rawparams);
                        }
                        c
                    }
                    _ => create_template_context(st.clone()),
                };
                let mut rec = Recorder::default();
                let tr = std::time::Instant::now();
                let r = tw.render(&ctx, &mut rec, 0);
                t_render += tr.elapsed();
                for c in &rec.calls {
                    writeln!(out, "call: {c}").unwrap();
                }
                match r {
                    Ok(s) => writeln!(out, "script: {}", repr_str(&s)).unwrap(),
                    Err(e) => writeln!(out, "error: {}", repr_str(&e)).unwrap(),
                }
            }
        }
    }
    out.flush().unwrap();
    println!("render: {} templates, {} states, {} renders", templates.len(), states.len(), nrender);
    if stats {
        eprintln!(
            "kiln-template: read {:.3} s, load {:.3} s, render {:.3} s, total {:.3} s",
            t_read.as_secs_f64(),
            t_load.as_secs_f64(),
            t_render.as_secs_f64(),
            t0.elapsed().as_secs_f64()
        );
        if let Ok(s) = std::fs::read_to_string("/proc/self/status") {
            for l in s.lines().filter(|l| l.starts_with("VmHWM") || l.starts_with("VmRSS")) {
                eprintln!("kiln-template: {l}");
            }
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let stats = args.iter().any(|a| a == "--stats");
    let args: Vec<String> = args.into_iter().filter(|a| a != "--stats").collect();
    match args.first().map(|s| s.as_str()) {
        Some("--render-corpus") if args.len() >= 3 => render_corpus(&args[1..], stats),
        Some("--render") if args.len() >= 3 => {
            let script = read(&args[2]);
            let st = match args.get(3) {
                Some(p) => compose(&load_state(p).1, &[]),
                None => compose(&[], &[]),
            };
            match TemplateWrapper::new(&args[1], &script) {
                Err(e) => {
                    println!("{}", e.text());
                    std::process::exit(1)
                }
                Ok(tw) => {
                    let ctx = create_template_context(Rc::new(st));
                    let mut rec = Recorder::default();
                    let r = tw.render(&ctx, &mut rec, 0);
                    for c in &rec.calls {
                        println!("call: {c}");
                    }
                    match r {
                        Ok(s) => print!("{s}"),
                        Err(e) => {
                            print!("{e}");
                            std::process::exit(1)
                        }
                    }
                }
            }
        }
        _ => {
            eprintln!("usage: kiln-template --render-corpus CORPUS.json OUT.txt STATE.json... [--stats]");
            eprintln!("       kiln-template --render NAME FILE [STATE.json]");
            let _ = Dict::new();
            std::process::exit(2)
        }
    }
}
