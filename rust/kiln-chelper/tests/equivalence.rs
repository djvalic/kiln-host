// Equivalence with klippy's own chelper: replays every op of
// tests/data/vectors.json (written by tests/gen_vectors.py through klippy's
// cffi c_helper.so) through kiln-chelper and requires the same outputs,
// bit for bit (doubles compared as their bits), and the same message bytes
// per MCU.
use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;

use kiln_chelper::*;
use serde_json::{Value, json};

fn f(v: &Value) -> f64 {
    f64::from_bits(u64::from_str_radix(v.as_str().expect("double bits"), 16).unwrap())
}
fn fb(x: f64) -> Value {
    Value::String(format!("{:016x}", x.to_bits()))
}
fn s(v: &Value) -> &str {
    v.as_str().unwrap()
}
fn ch(v: &Value) -> char {
    s(v).chars().next().unwrap()
}
fn u(v: &Value) -> u64 {
    v.as_u64().unwrap()
}
fn xyz(v: &Value) -> [f64; 3] {
    let a = v.as_array().unwrap();
    [f(&a[0]), f(&a[1]), f(&a[2])]
}
fn fl(v: &Value) -> Vec<f64> {
    v.as_array().unwrap().iter().map(f).collect()
}

struct Outcome {
    ops: usize,
    checked: usize,
    mismatches: Vec<String>,
    msg_summary: Vec<String>,
}

fn run_scenario(sc: &Value) -> Outcome {
    let name = s(&sc["name"]);
    let mgr = SteppersyncMgr::new();
    let mut ss = HashMap::new();
    for m in sc["mcus"].as_array().unwrap() {
        ss.insert(s(m).to_string(), mgr.alloc_steppersync());
    }
    let mut tqs: HashMap<String, Rc<TrapQ>> = HashMap::new();
    let mut sks: HashMap<String, Rc<StepperKinematics>> = HashMap::new();
    let mut ses = HashMap::new();
    let mut se_names = HashMap::new();
    let mut msgs: HashMap<String, Rc<RefCell<(Vec<u8>, usize)>>> = HashMap::new();
    let mut out = Outcome { ops: 0, checked: 0, mismatches: vec![], msg_summary: vec![] };

    for (i, op) in sc["ops"].as_array().unwrap().iter().enumerate() {
        out.ops += 1;
        let got: Option<Value> = match s(&op["op"]) {
            "trapq_alloc" => {
                tqs.insert(s(&op["id"]).into(), TrapQ::new());
                None
            }
            "se_alloc" => {
                let id = s(&op["id"]);
                let se = ss[s(&op["mcu"])].alloc_syncemitter(id, true).unwrap();
                let c = se.stepcompress().unwrap();
                c.fill(u(&op["oid"]) as u32, u(&op["max_error"]) as u32,
                       u(&op["step_tag"]) as i32, u(&op["dir_tag"]) as i32);
                c.set_invert_sdir(u(&op["invert"]) != 0);
                se_names.insert(se.as_ptr() as usize, id.to_string());
                ses.insert(id.to_string(), (se, c));
                None
            }
            "sk_alloc" => {
                let a = op["args"].as_array().unwrap();
                let sk = match s(&op["kind"]) {
                    "cartesian" => StepperKinematics::cartesian(ch(&a[0])),
                    "corexy" => StepperKinematics::corexy(ch(&a[0])),
                    "generic_cartesian" => StepperKinematics::generic_cartesian(
                        [f(&a[0]), f(&a[1]), f(&a[2])]),
                    "extruder" => StepperKinematics::extruder(),
                    "input_shaper" => StepperKinematics::input_shaper(),
                    k => panic!("kind {k}"),
                };
                sks.insert(s(&op["id"]).into(), sk);
                None
            }
            "se_set_sk" => {
                ses[s(&op["se"])].0.set_stepper_kinematics(Some(sks[s(&op["sk"])].clone()));
                None
            }
            "set_trapq" => {
                let tq = op["tq"].as_str().map(|t| tqs[t].clone());
                sks[s(&op["sk"])].set_trapq(tq, f(&op["step_dist"]));
                None
            }
            "shaper_set_sk" => {
                let r = sks[s(&op["sk"])].input_shaper_set_sk(sks[s(&op["orig"])].clone());
                Some(json!(r.err().map_or(0, |e| e.0)))
            }
            "shaper_params" => {
                let r = sks[s(&op["sk"])].input_shaper_set_params(
                    ch(&op["axis"]), &fl(&op["A"]), &fl(&op["T"]));
                Some(json!(r.err().map_or(0, |e| e.0)))
            }
            "shaper_update" => {
                sks[s(&op["sk"])].input_shaper_update_sk();
                None
            }
            "pa" => {
                sks[s(&op["sk"])].set_pressure_advance(
                    f(&op["print_time"]), f(&op["pa"]), f(&op["smooth"]));
                None
            }
            "movequeue" => {
                let m = s(&op["mcu"]).to_string();
                let buf = Rc::new(RefCell::new((Vec::new(), 0usize)));
                let b = buf.clone();
                ss[&m].setup_movequeue(move |batch: &[QueuedMessage]| {
                    let mut b = b.borrow_mut();
                    for qm in batch {
                        b.0.extend_from_slice(qm.bytes());
                        b.1 += 1;
                    }
                }, u(&op["move_num"]) as usize);
                msgs.insert(m, buf);
                None
            }
            "set_time" => {
                ss[s(&op["mcu"])].set_time(f(&op["offset"]), f(&op["freq"]));
                None
            }
            "invert" => {
                ses[s(&op["se"])].1.set_invert_sdir(u(&op["v"]) != 0);
                None
            }
            "reset" => {
                let (se, c) = &ses[s(&op["se"])];
                let r = c.reset(u(&op["clock"]));
                let data: Vec<u32> = op["data"].as_array().unwrap().iter()
                    .map(|v| u(v) as u32).collect();
                se.queue_msg(u(&op["clock"]), &data);
                Some(json!(r.err().map_or(0, |e| e.0)))
            }
            "set_last_position" => {
                let r = ses[s(&op["se"])].1.set_last_position(
                    u(&op["clock"]), op["pos"].as_i64().unwrap());
                Some(json!(r.err().map_or(0, |e| e.0)))
            }
            "sk_set_position" => {
                let p = xyz(&op["xyz"]);
                sks[s(&op["sk"])].set_position(p[0], p[1], p[2]);
                None
            }
            "tq_set_position" => {
                tqs[s(&op["tq"])].set_position(f(&op["print_time"]), xyz(&op["xyz"]));
                None
            }
            "append" => {
                let a = fl(&op["args"]);
                tqs[s(&op["tq"])].append(a[0], a[1], a[2], a[3], [a[4], a[5], a[6]],
                                         [a[7], a[8], a[9]], a[10], a[11], a[12]);
                None
            }
            "gen_steps" => {
                let r = mgr.gen_steps(f(&op["flush"]), f(&op["gen"]), f(&op["clear"]));
                Some(match r {
                    Ok(()) => Value::Null,
                    Err(se) => json!(se_names.get(&(se.as_ptr() as usize))
                                     .cloned().unwrap_or("?".into())),
                })
            }
            "finalize" => {
                tqs[s(&op["tq"])].finalize_moves(f(&op["print_time"]), f(&op["clear"]));
                None
            }
            "q_prepost" => {
                let sk = &sks[s(&op["sk"])];
                Some(json!([fb(sk.gen_steps_pre_active()), fb(sk.gen_steps_post_active())]))
            }
            "q_commanded" => Some(fb(sks[s(&op["sk"])].commanded_pos())),
            "q_active" => Some(fb(sks[s(&op["sk"])].check_active(f(&op["t"])))),
            "q_axis" => {
                let sk = &sks[s(&op["sk"])];
                Some(json!(['x', 'y', 'z'].map(|a| sk.is_active_axis(a) as i32)))
            }
            "q_calc" => {
                let p = xyz(&op["xyz"]);
                Some(fb(sks[s(&op["sk"])].calc_position_from_coord(p[0], p[1], p[2])))
            }
            "q_past" => Some(json!(ses[s(&op["se"])].1.find_past_position(u(&op["clock"])))),
            "q_history" => {
                let h = ses[s(&op["se"])].1.extract_old(
                    u(&op["max"]) as usize, u(&op["start"]), u(&op["end"]));
                Some(Value::Array(h.iter().map(|d| json!([
                    d.first_clock, d.last_clock, d.start_position, d.step_count,
                    d.interval, d.add])).collect()))
            }
            "q_trapq" => {
                let m = tqs[s(&op["tq"])].extract_old(
                    u(&op["max"]) as usize, f(&op["start"]), f(&op["end"]));
                Some(Value::Array(m.iter().map(|m| json!([
                    fb(m.print_time), fb(m.move_t), fb(m.start_v), fb(m.accel),
                    fb(m.start_x), fb(m.start_y), fb(m.start_z), fb(m.x_r),
                    fb(m.y_r), fb(m.z_r)])).collect()))
            }
            o => panic!("{name}: unknown op {o}"),
        };
        if let Some(want) = op.get("out") {
            out.checked += 1;
            let got = got.unwrap_or(Value::Null);
            if &got != want {
                let (g, w) = (got.to_string(), want.to_string());
                out.mismatches.push(format!(
                    "{name} op {i} {}: got {} want {}", s(&op["op"]),
                    &g[..g.len().min(300)], &w[..w.len().min(300)]));
            }
        }
    }
    for (m, want) in sc["messages"].as_object().unwrap() {
        let b = msgs[m].borrow();
        let got = b.0.iter().map(|x| format!("{x:02x}")).collect::<String>();
        let want_hex = s(&want["hex"]);
        out.checked += 1;
        if got != want_hex {
            let pos = got.bytes().zip(want_hex.bytes()).position(|(a, b)| a != b)
                .unwrap_or(got.len().min(want_hex.len())) / 2;
            out.mismatches.push(format!(
                "{name} mcu {m}: message bytes differ at byte {pos} (got {} bytes, want {})",
                b.0.len(), u(&want["bytes"])));
        }
        out.msg_summary.push(format!("{m} {} msgs/{} bytes (klippy {}/{})", b.1, b.0.len(),
                                     u(&want["messages"]), u(&want["bytes"])));
    }
    drop(ses);
    out
}

#[test]
fn equivalent_to_klippy_chelper() {
    // KILN_CHELPER_VECTORS: another copy (running the test binary on the
    // printer, where the source tree isn't)
    let path = std::env::var("KILN_CHELPER_VECTORS")
        .unwrap_or_else(|_| concat!(env!("CARGO_MANIFEST_DIR"), "/tests/data/vectors.json").to_string());
    let data: Value = serde_json::from_str(&std::fs::read_to_string(&path).unwrap()).unwrap();
    assert_eq!(s(&data["klipper_commit"]), KLIPPER_COMMIT, "vectors from another Klipper");
    assert_eq!(s(&data["patches_sha256"]), PATCHES_SHA256, "vectors from other patches");
    println!("vectors: {}", s(&data["made_with"]));
    let mut bad = Vec::new();
    for sc in data["scenarios"].as_array().unwrap() {
        let o = run_scenario(sc);
        println!("{:<16} {:5} ops, {:4} outputs checked, {} mismatches; {}",
                 s(&sc["name"]), o.ops, o.checked, o.mismatches.len(),
                 o.msg_summary.join(", "));
        bad.extend(o.mismatches);
    }
    for m in bad.iter().take(20) {
        println!("MISMATCH {m}");
    }
    assert!(bad.is_empty(), "{} mismatches", bad.len());
}
