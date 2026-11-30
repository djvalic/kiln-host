//! Config shape of extras/gcode_macro.py: PrinterGCodeMacro (and its
//! load_template, which many modules use), GCodeMacro. Templates are
//! compiled by kiln-template at load (klippy's "Error loading template
//! ..."), and kept as text.

use crate::configfile::ConfigWrapper;
use crate::error::{Error, Result};
use crate::gcode_commands::is_traditional_gcode;
use crate::printer::{Handler, Object, Printer, Registry};
use crate::pyconf::OrderedMap;
use crate::pyliteral::literal_eval_json;
use serde_json::Value as Json;
use std::rc::Rc;

pub fn register(r: &mut Registry) {
    r.register(
        "gcode_macro",
        crate::printer::Module { load_config: Some(load_config), load_config_prefix: Some(load_config_prefix) },
    );
}

/// gcode_macro.PrinterGCodeMacro
pub struct PrinterGCodeMacro;

/// gcode_macro.TemplateWrapper: name ("section:option") and script
#[derive(Clone, Debug)]
pub struct Template {
    pub name: String,
    pub script: String,
}

// gcode_macro.load_config
fn load_config(_p: &mut Printer, _config: &ConfigWrapper) -> Result<Object> {
    Ok(Rc::new(PrinterGCodeMacro))
}

/// PrinterGCodeMacro.load_template(config, option, default): the caller
/// has loaded "gcode_macro" (printer.load_object(config, 'gcode_macro')).
pub fn load_template(p: &mut Printer, config: &ConfigWrapper, option: &str, default: Option<&str>) -> Result<Template> {
    let name = format!("{}:{}", config.get_name(), option);
    let script = match default {
        None => config.get(option).s()?,
        Some(d) => config.get(option).d(d).s()?,
    };
    // TemplateWrapper.__init__: env.from_string(script) through
    // kiln-template; a TemplateSyntaxError is raised as gcode.error, any
    // other exception as config_error
    p.lookup_object("gcode")?;
    p.lookup_object("gcode_macro")?;
    if let Err(e) = kiln_template::TemplateWrapper::new(&name, &script) {
        return Err(match e {
            kiln_template::LoadError::Syntax(m) => Error::command(m),
            kiln_template::LoadError::Config(m) => Error::config(m),
            kiln_template::LoadError::Internal(ty, m) => Error::internal(&ty, m),
        });
    }
    Ok(Template { name, script })
}

/// The usual pair: load_object(config, 'gcode_macro') then load_template.
pub fn load_object_and_template(p: &mut Printer, config: &ConfigWrapper, option: &str, default: Option<&str>) -> Result<Template> {
    p.load_object(config, "gcode_macro")?;
    load_template(p, config, option, default)
}

/// gcode_macro.GCodeMacro
pub struct GCodeMacro {
    pub alias: String,
    pub template: Template,
    pub rename_existing: Option<String>,
    pub cmd_desc: String,
    /// variables as JSON values (ast.literal_eval of each variable_*)
    pub variables: OrderedMap<Json>,
}

// GCodeMacro.__init__
fn load_config_prefix(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    let parts: Vec<&str> = config.get_name().split(crate::py::isspace).filter(|s| !s.is_empty()).collect();
    if parts.len() > 2 {
        return Err(Error::config(format!("Name of section '{}' contains illegal whitespace", config.get_name())));
    }
    let name = parts[1].to_string();
    let alias = name.to_uppercase();
    p.load_object(config, "gcode_macro")?;
    let template = load_template(p, config, "gcode", None)?;
    p.lookup_object("gcode")?;
    let rename_existing = config.get("rename_existing").none().os()?;
    let cmd_desc = config.get("description").d("G-Code macro").s()?;
    if let Some(r) = &rename_existing {
        if is_traditional_gcode(&alias) != is_traditional_gcode(r) {
            return Err(Error::config(format!("G-Code macro rename of different types ('{alias}' vs '{r}')")));
        }
        // GCodeMacro.handle_connect
        let (a, rn) = (alias.clone(), r.clone());
        let h: Handler = Rc::new(move |p: &mut Printer, _| {
            if !p.gcode.ready.contains(&a) {
                p.unregister_command(&a)?;
                return Err(Error::config(format!("Existing command '{a}' not found in gcode_macro rename")));
            }
            p.unregister_command(&a)?;
            p.register_command(&rn)?;
            p.register_command(&a)?;
            Ok(None)
        });
        p.register_event_handler("klippy:connect", h);
    } else {
        p.register_command(&alias)?;
        p.gcode.set_help(&alias, &cmd_desc);
    }
    p.register_mux_command("SET_GCODE_VARIABLE", "MACRO", name.as_str())?;
    let mut variables = OrderedMap::new();
    let prefix = "variable_";
    for option in config.get_prefix_options(prefix)? {
        let text = config.get(&option).s()?;
        match literal_eval_json(&text) {
            Ok(v) => variables.insert(&option[prefix.len()..], v),
            Err(e) => {
                return Err(Error::config(format!(
                    "Option '{option}' in section '{}' is not a valid literal: {}",
                    config.get_name(),
                    e.msg()
                )));
            }
        }
    }
    Ok(Rc::new(GCodeMacro { alias, template, rename_existing, cmd_desc, variables }))
}
