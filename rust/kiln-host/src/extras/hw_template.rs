//! extras/output_pin.py's PrinterTemplateEvaluator (batch hw): the
//! display_template a SET_PIN, SET_FAN_SPEED or SET_LED_TEMPLATE
//! TEMPLATE= activates, rendered every RENDER_TIME on a reactor timer
//! (`_render`), its text handed to the pin's, fan's or LED's
//! `_template_update`, then the LEDs' `_check_transmit` (the flush
//! callbacks). The checks of set_template stay in output_pin.rs.
//!
//! A template calling render() (the context's helper for other display
//! templates) is refused when it is activated. The render cache's key
//! is the template name and the sorted parameters' reprs (Python's uid
//! tuple compares 1 and 1.0 equal: such a pair shares a text there).

use kiln_motion::gcode::GCodeCommand;
use kiln_motion::py;

use kiln_config::modules::display::PrinterDisplayTemplate;

use super::{fan, output_pin};
use crate::gcode::{cerr, CResult};
use crate::printer::Host;
use crate::pyval::{self, PyVal};

/// output_pin.RENDER_TIME
const RENDER_TIME: f64 = 0.500;

/// A template callback (`_template_update` of its object)
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum TCallback {
    /// PrinterOutputPin (pkg_o pins index)
    Pin(usize),
    /// PrinterFanGeneric (pkg_o fans index of its Fan)
    Fan(usize),
    /// LEDHelper.tcallbacks[index - 1] (pkg_o leds index, index)
    Led(usize, usize),
}

/// One of active_templates' values
pub struct Active {
    pub cb: TCallback,
    /// the uid (None: lparams not hashable, no caching)
    pub uid: Option<String>,
    pub name: String,
    pub lparams: Vec<(String, PyVal)>,
    /// flush_callback: LEDHelper._check_transmit (pkg_o leds index)
    pub flush: Option<usize>,
}

/// PrinterTemplateEvaluator's state
#[derive(Default)]
pub struct TemplateEval {
    /// active_templates, in dict order
    pub active: Vec<Active>,
    pub render_timer: Option<kiln_reactor::Timer<Host>>,
}

#[optimize(size)]
fn hashable(v: &PyVal) -> bool {
    match v {
        PyVal::List(_) | PyVal::Dict(_) | PyVal::Set(_) => false,
        PyVal::Tuple(t) => t.iter().all(hashable),
        _ => true,
    }
}

impl Host {
    /// PrinterTemplateEvaluator.set_template's activation (after
    /// output_pin.rs's checks): template None to remove the callback's
    #[optimize(size)]
    pub fn template_activate(&mut self, cb: TCallback, template: Option<(String, Vec<(String, PyVal)>)>, flush: Option<usize>) -> CResult {
        let te = &mut self.pkg_hw.tpl;
        match template {
            Some((name, lparams)) => {
                // render(): the context's helper is not ported
                let dt = self.printer.lookup::<PrinterDisplayTemplate>("display_template").map_err(|e| cerr(e.msg))?;
                if let Some(t) = dt.display_templates.get(&name)
                    && t.template.script.contains("render(")
                {
                    return Err(cerr(format!("kiln-host: display_template '{name}' calling render() is not ported yet")));
                }
                let te = &mut self.pkg_hw.tpl;
                // Build a unique id to make it possible to cache duplicate rendering
                let uid = if lparams.iter().all(|(_, v)| hashable(v)) {
                    let mut items: Vec<String> = lparams.iter().map(|(k, v)| format!("{k}\u{0}{}", pyval::repr(v))).collect();
                    kiln_py::sort(&mut items);
                    Some(format!("{name}\u{1}{}", items.join("\u{1}")))
                } else {
                    None
                };
                let a = Active { cb, uid, name, lparams, flush };
                match te.active.iter_mut().find(|x| x.cb == cb) {
                    Some(x) => *x = a,
                    None => te.active.push(a),
                }
            }
            None => te.active.retain(|x| x.cb != cb),
        }
        // _activate_timer
        if self.pkg_hw.tpl.render_timer.is_some() || self.pkg_hw.tpl.active.is_empty() {
            return Ok(());
        }
        let t = self.reactor.register_timer("_render", std::rc::Rc::new(|h: &mut Host, et| h.template_render(et)), kiln_reactor::NOW);
        self.pkg_hw.tpl.render_timer = Some(t);
        Ok(())
    }

    // PrinterTemplateEvaluator._render(eventtime)
    #[optimize(size)]
    fn template_render(&mut self, eventtime: f64) -> f64 {
        if self.pkg_hw.tpl.active.is_empty() {
            // Nothing to do - unregister timer
            if let Some(t) = self.pkg_hw.tpl.render_timer.take() {
                self.reactor.unregister_timer(&t);
            }
            return kiln_reactor::NEVER;
        }
        let Ok(dt) = self.printer.lookup::<PrinterDisplayTemplate>("display_template") else { return eventtime + RENDER_TIME };
        // Render all templates
        let mut flush_callbacks: Vec<usize> = Vec::new();
        let mut render_cache: Vec<(String, String)> = Vec::new();
        let n = self.pkg_hw.tpl.active.len();
        for i in 0..n {
            let (cb, uid, name, lparams, flush) = {
                let a = &self.pkg_hw.tpl.active[i];
                (a.cb, a.uid.clone(), a.name.clone(), a.lparams.clone(), a.flush)
            };
            let cached = uid.as_ref().and_then(|u| render_cache.iter().find(|(k, _)| k == u)).map(|(_, t)| t.clone());
            let text = match cached {
                Some(t) => t,
                None => {
                    let text = match self.display_template_render(&dt, &name, &lparams) {
                        Ok(t) => t,
                        Err((ty, e)) => {
                            kiln_serial::log::exception("display template render error", ty, &e);
                            String::new()
                        }
                    };
                    if let Some(u) = uid {
                        render_cache.push((u, text.clone()));
                    }
                    text
                }
            };
            if let Some(f) = flush
                && !flush_callbacks.contains(&f)
            {
                flush_callbacks.push(f);
            }
            self.template_callback(cb, &text);
        }
        // Invoke optional flush callbacks
        for led in flush_callbacks {
            self.pkg_o.rt.borrow_mut().check_transmit(led, None);
        }
        eventtime + RENDER_TIME
    }

    // display.DisplayTemplate.render(context, **kwargs)
    #[optimize(size)]
    fn display_template_render(&mut self, dt: &PrinterDisplayTemplate, name: &str, lparams: &[(String, PyVal)]) -> Result<String, (&'static str, String)> {
        // set_template checked the name; a parameter that isn't a literal
        // was refused at config load (kiln-config display.rs)
        let t = dt.display_templates.get(name).ok_or(("KeyError", format!("'{name}'")))?;
        let mut params: Vec<(String, PyVal)> = Vec::new();
        for (k, text) in t.params.iter().zip(t.param_texts.iter()) {
            let v = pyval::literal_eval(text).map_err(|_| ("ValueError", format!("malformed node or string: {text}")))?;
            params.push((k.clone(), v));
        }
        for (k, v) in lparams {
            match params.iter_mut().find(|(n, _)| n == k) {
                Some(p) => p.1 = v.clone(),
                None => params.push((k.clone(), v.clone())),
            }
        }
        if params.len() != t.params.len() {
            return Err(("CommandError", format!("Invalid parameter to display_template {name}")));
        }
        let mut vars = Vec::new();
        for (k, v) in params {
            // a set or bytes parameter: kiln-template has no such value
            vars.push((k, super::pkg_j::from_pyval(&v).map_err(|_| ("CommandError", format!("kiln-host: display_template '{name}' with a set or bytes parameter is not ported yet")))?));
        }
        super::pkg_j::render(self, &t.template.name, &t.template.script, super::pkg_j::Ctx::Vars(vars)).map_err(|e| ("CommandError", e.0))
    }

    /// The callback's `_template_update(text)`
    #[optimize(size)]
    fn template_callback(&mut self, cb: TCallback, text: &str) {
        match cb {
            TCallback::Pin(i) => {
                // PrinterOutputPin._template_update
                let value = kiln_py::parse_float(text).unwrap_or_else(|_| {
                    float_error("output_pin template render error", text);
                    0.
                });
                let q = self.pkg_o.rt.borrow().pins[i].q;
                // unreachable: no callback of a pin's queue fails
                let _ = output_pin::send_async_request(self, q, value, None);
            }
            TCallback::Fan(f) => {
                // PrinterFanGeneric._template_update
                let value = kiln_py::parse_float(text).unwrap_or_else(|_| {
                    float_error("fan_generic template render error", text);
                    0.
                });
                let _ = fan::set_speed(self, f, value, None);
            }
            TCallback::Led(led, index) => {
                // LEDHelper._template_update(index, text)
                let fields: Vec<&str> = text.splitn(5, ',').collect();
                let parsed: Result<Vec<f64>, &str> = fields.iter().map(|f| kiln_py::parse_float(f).map(|v| py::max2(0., py::min2(1., v))).map_err(|_| *f)).collect();
                let mut parts = match parsed {
                    Ok(p) => p,
                    Err(f) => {
                        float_error("led template render error", f);
                        Vec::new()
                    }
                };
                if parts.len() > 4 {
                    kiln_serial::log::error("kiln-host: an LED template text with more than four values is not ported yet");
                    parts.truncate(4);
                }
                parts.resize(4, 0.);
                self.pkg_o.rt.borrow_mut().leds[led].helper.set_color(Some(index), [parts[0], parts[1], parts[2], parts[3]]);
            }
        }
    }
}

/// logging.exception(head) for float(text)'s ValueError
#[optimize(size)]
fn float_error(head: &str, text: &str) {
    kiln_serial::log::exception(head, "ValueError", &format!("could not convert string to float: {}", kiln_py::repr_str(text)));
}

/// gcmd's PARAM_ values as klippy's lparams (output_pin.rs checked them)
#[optimize(size)]
pub fn lparams(gcmd: &GCodeCommand) -> Vec<(String, PyVal)> {
    let mut out: Vec<(String, PyVal)> = Vec::new();
    for (p, v) in gcmd.get_command_parameters().iter() {
        if !p.starts_with("PARAM_") {
            continue;
        }
        let k = p.to_lowercase();
        let Ok(v) = pyval::literal_eval(v) else { continue };
        match out.iter_mut().find(|(n, _)| *n == k) {
            Some(e) => e.1 = v,
            None => out.push((k, v)),
        }
    }
    out
}
