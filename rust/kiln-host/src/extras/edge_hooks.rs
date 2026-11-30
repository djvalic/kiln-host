//! The oracle's test module tools/edge-oracle/kiln/edge_hooks.py (stage 7
//! K0): one user of each stage 7 hook, so the oracle shows them working
//! (and a hook made wrong shows DIFFERENT): the invoke_shutdown wrapper,
//! the statistics timer takeover, the webhooks endpoint edge_hooks/echo,
//! runtime command wrappers, and the events (events.rs). Its runtime
//! parts are package K0's (pkg_k0.rs).

use std::rc::Rc;

use kiln_config::configfile::ConfigWrapper;
use kiln_config::printer::{EventArg, Object, Printer};

use crate::events;
use crate::load;
use crate::printer::Host;

/// EdgeHooks' state (Host.pkg_k0.hooks)
#[derive(Default)]
pub struct EdgeHooks {
    pub wrap: Vec<String>,
    /// homing_move_begin, homing_move_end, home_rails_begin, home_rails_end
    pub counts: [i64; 4],
    pub samples: Vec<(f64, i64, f64)>,
    pub loaded: Vec<i64>,
    pub wrapped: Vec<String>,
    pub stats_waketime: Option<f64>,
}

pub const COUNT_NAMES: [&str; 4] = ["homing_move_begin", "homing_move_end", "home_rails_begin", "home_rails_end"];
const HOMING: [&str; 4] = [events::HOMING_MOVE_BEGIN, events::HOMING_MOVE_END, events::HOME_RAILS_BEGIN, events::HOME_RAILS_END];

// edge_hooks.EdgeHooks.__init__
pub fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let wrap: Vec<String> = config
        .getlist("wrap")
        .d(kiln_config::py::PyVal::Tuple(Vec::new()))
        .val()?
        .items()
        .unwrap_or(&[])
        .iter()
        .map(|v| v.py_str())
        .collect();
    p.lookup_object("gcode")?;
    // printer.invoke_shutdown = self._shutdown_first: pkg_k0::shutdown_first
    super::modules(p).borrow_mut().x.pkg_k0.hooks = Some(EdgeHooks { wrap, ..Default::default() });
    load::on(p, "klippy:connect", |h, _| {
        connect(h);
        Ok(())
    });
    load::on(p, "klippy:ready", |h, _| ready(h));
    for (i, ev) in HOMING.iter().enumerate() {
        load::on_with(p, ev, move |h, _| {
            hooks(h).counts[i] += 1;
            Ok(())
        });
    }
    load::on(p, events::WEIGHT_SAMPLE, |h, args| {
        sample(h, args);
        Ok(())
    });
    load::on(p, events::IFS_LOADED, |h, args| {
        if let Some(chan) = events::ifs_loaded(args) {
            hooks(h).loaded.push(chan);
            h.respond_info(&format!("edge_hooks: loaded {chan}"), true);
        }
        Ok(())
    });
    p.lookup_object("webhooks")?;
    p.register_endpoint("edge_hooks/echo")?;
    p.register_command("EDGE_HOOKS")?;
    load::ported(p, &["EDGE_HOOKS"])?;
    Ok(Rc::new(()))
}

pub fn hooks(h: &mut Host) -> &mut EdgeHooks {
    h.pkg_k0.hooks.as_mut().expect("[edge_hooks]")
}

// EdgeHooks._connect: the Stats timer taken over
fn connect(h: &mut Host) {
    let old = h.pkg_l.stats.timer.as_ref().map(|t| t.waketime());
    super::statistics::take_over_timer(h, "_stats", Rc::new(|_h: &mut Host, eventtime| eventtime + 1.));
    hooks(h).stats_waketime = old;
}

// EdgeHooks._ready: the wrappers
fn ready(h: &mut Host) -> kiln_config::Result<()> {
    for cmd in hooks(h).wrap.clone() {
        let sh = h.printer.shared.clone();
        if !h.printer.gcode.wrap(&sh, &cmd, "edge_hooks")? {
            kiln_serial::log::info(&format!("edge_hooks: no {cmd} to wrap"));
            continue;
        }
        hooks(h).wrapped.push(cmd);
    }
    Ok(())
}

// EdgeHooks._sample
fn sample(h: &mut Host, args: &[EventArg]) {
    let Some((eventtime, raw, force)) = events::weight_sample(args) else { return };
    hooks(h).samples.push((eventtime, raw, force));
    let r = kiln_motion::py::repr;
    h.respond_info(&format!("edge_hooks: sample {} {raw} {}", r(eventtime), r(force)), true);
}
