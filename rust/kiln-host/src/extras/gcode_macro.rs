//! extras/gcode_macro.py's commands (the macros run in extras/pkg_j.rs,
//! with kiln-template): over the config shape, each macro's alias gets the macro
//! handler and its description; with rename_existing, GCodeMacro's
//! klippy:connect handler (the shape's) moves the old handler to the new
//! name, and the handler registered right after it here names the
//! handlers and help texts as klippy's register_command calls leave them.

use kiln_config::configfile::ConfigWrapper;
use kiln_config::gcode_commands::Cmd;
use kiln_config::modules::gcode_macro::GCodeMacro;
use kiln_config::printer::{Module, Object, Printer};
use std::rc::Rc;

pub const MODULE: Module = Module { load_config: Some(load_config), load_config_prefix: Some(load_config_prefix) };

// gcode_macro.load_config (PrinterGCodeMacro)
fn load_config(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    (p.registry.shape("gcode_macro").load_config.unwrap())(p, config)
}

// gcode_macro.load_config_prefix (GCodeMacro)
fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> kiln_config::Result<Object> {
    let o = (p.registry.shape("gcode_macro").load_config_prefix.unwrap())(p, config)?;
    let m = o.downcast_ref::<GCodeMacro>().expect("gcode_macro shape object");
    let (alias, desc) = (m.alias.clone(), m.cmd_desc.clone());
    // the runtime: the template compiled, the variables as Python
    // objects (the option texts, read without a trace: the shape read
    // them), SET_GCODE_VARIABLE's mux value for this macro
    let section = config.get_name().to_string();
    let name = kiln_motion::py::split(&section)[1].to_string();
    let tw = kiln_template::TemplateWrapper::new(&m.template.name, &m.template.script)
        .map_err(|e| kiln_config::Error::internal("TemplateSyntaxError", e.text().to_string()))?;
    let mut texts = Vec::new();
    for (k, _) in m.variables.iter() {
        let t = config.fileconfig.get(&section, &format!("variable_{k}"))?;
        texts.push((k.to_string(), t));
    }
    let variables = super::pkg_j::variables_value(&texts).map_err(|e| kiln_config::Error::not_ported(&format!("the variables of [{section}] ({e})")))?;
    {
        let b = super::modules(p);
        let mut b = b.borrow_mut();
        let j = &mut b.x.pkg_j;
        let i = j.macros.len();
        j.by_alias.insert(alias.clone(), i);
        j.by_object.insert(format!("gcode_macro {name}"), i);
        j.macros.push(super::pkg_j::MacroRt { alias: alias.clone(), name: name.clone(), template: Rc::new(tw), variables, in_script: false });
    }
    p.gcode.set_mux_handler("SET_GCODE_VARIABLE", &kiln_config::PyVal::Str(name), Cmd::Ported("SET_GCODE_VARIABLE"))?;
    match m.rename_existing.clone() {
        None => {
            p.gcode.set_handler(&alias, Cmd::Macro(alias.clone()))?;
            p.gcode.set_help(&alias, &desc);
        }
        Some(rename) => {
            // GCodeMacro.handle_connect's register_command calls
            p.register_event_handler(
                "klippy:connect",
                Rc::new(move |p: &mut Printer, _| {
                    p.gcode.finish_rename(&alias, &rename, &desc)?;
                    Ok(None)
                }),
            );
        }
    }
    Ok(o)
}
