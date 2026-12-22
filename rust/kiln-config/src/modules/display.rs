//! Config shape of extras/display/display.py's templates part:
//! lookup_display_templates (PrinterDisplayTemplate: display.cfg and the
//! config's display_template / display_data / display_glyph sections),
//! used by output_pin, led and display_status. The LCD itself
//! (PrinterLCD, [display]) is not ported.

use super::gcode_macro::{Template, load_template};
use super::heaters::klippy_dir;
use crate::configfile::ConfigWrapper;
use crate::error::{Error, Result};
use crate::printer::{Object, Printer};
use crate::pyconf::OrderedMap;
use crate::pyliteral::{LitError, literal_eval_json};
use std::rc::Rc;

/// display.DisplayTemplate
#[derive(Debug)]
pub struct DisplayTemplate {
    pub name: String,
    pub params: Vec<String>,
    /// each param's literal text (ast.literal_eval at render: batch hw's
    /// template evaluator)
    pub param_texts: Vec<String>,
    pub template: Template,
}

/// display.PrinterDisplayTemplate (the "display_template" object)
#[derive(Debug, Default)]
pub struct PrinterDisplayTemplate {
    pub display_templates: OrderedMap<Rc<DisplayTemplate>>,
    /// group -> (row, col, template)
    pub display_data_groups: OrderedMap<Vec<(i64, i64, Template)>>,
    /// glyph names with icon16x16 and/or icon5x8
    pub display_glyphs: Vec<String>,
}

fn words(name: &str) -> Vec<&str> {
    name.split(crate::py::isspace).filter(|s| !s.is_empty()).collect()
}

/// display.lookup_display_templates(config)
pub fn lookup_display_templates(p: &mut Printer, config: &ConfigWrapper) -> Result<Object> {
    if let Some(dt) = p.lookup_object_opt("display_template") {
        return Ok(dt);
    }
    let dt: Object = Rc::new(printer_display_template(p, config)?);
    p.add_object("display_template", dt.clone())?;
    Ok(dt)
}

// display.DisplayTemplate.__init__
fn display_template(p: &mut Printer, config: &ConfigWrapper) -> Result<DisplayTemplate> {
    let name_parts = words(config.get_name());
    if name_parts.len() != 2 {
        return Err(Error::config(format!("Section name '{}' is not valid", config.get_name())));
    }
    let name = name_parts[1].to_string();
    let mut params = Vec::new();
    let mut param_texts = Vec::new();
    for option in config.get_prefix_options("param_")? {
        let text = config.get(&option).s()?;
        match literal_eval_json(&text) {
            // a set or bytes is a valid literal here (no json.dumps)
            Ok(_) | Err(LitError::Type(_)) => {}
            Err(LitError::Value(_)) => {
                return Err(Error::config(format!(
                    "Option '{option}' in section '{}' is not a valid literal",
                    config.get_name()
                )));
            }
            Err(LitError::Syntax(m)) => return Err(Error::internal("SyntaxError", m)),
        }
        params.push(option);
        param_texts.push(text);
    }
    p.load_object(config, "gcode_macro")?;
    let template = load_template(p, config, "text", None)?;
    Ok(DisplayTemplate { name, params, param_texts, template })
}

// display.DisplayGroup.__init__
fn display_group(p: &mut Printer, config: &ConfigWrapper, data_configs: &[ConfigWrapper]) -> Result<Vec<(i64, i64, Template)>> {
    let mut items: Vec<(i64, i64, String)> = Vec::new();
    for c in data_configs {
        let pos = c.get("position").s()?;
        let parsed: Option<Vec<i64>> = pos.split(',').map(|v| crate::py::parse_int(crate::py::strip(v)).ok().map(crate::py::int_to_i64)).collect();
        match parsed {
            Some(v) if v.len() == 2 => items.push((v[0], v[1], c.get_name().to_string())),
            _ => {
                return Err(Error::config(format!("Unable to parse 'position' in section '{}'", c.get_name())));
            }
        }
    }
    p.load_object(config, "gcode_macro")?;
    kiln_py::sort(&mut items);
    let mut out = Vec::new();
    for (row, col, name) in items {
        // configs_by_name: the last config of that name
        let c = data_configs.iter().rev().find(|c| c.get_name() == name).unwrap();
        let text = c.get("text").s()?;
        if !text.is_empty() {
            let template = load_template(p, c, "text", None)?;
            out.push((row, col, template));
        }
    }
    Ok(out)
}

// display.PrinterDisplayTemplate._parse_glyph
fn parse_glyph(glyph_name: &str, data: &str, width: usize, height: usize) -> Result<()> {
    let mut n = 0;
    for line in data.split('\n') {
        let line = crate::py::strip(line).replace('.', "0").replace('*', "1");
        if line.is_empty() {
            continue;
        }
        if line.chars().count() != width || !line.replace(['0', '1'], "").is_empty() {
            return Err(Error::config(format!("Invalid glyph line in {glyph_name}")));
        }
        n += 1;
    }
    if n != height {
        return Err(Error::config(format!("Glyph {glyph_name} incorrect lines")));
    }
    Ok(())
}

// main sections first, then display.cfg's not overridden
fn main_then_default(config: &ConfigWrapper, dconfig: &ConfigWrapper, prefix: &str) -> Vec<ConfigWrapper> {
    let main = config.get_prefix_sections(prefix);
    let names: Vec<String> = main.iter().map(|c| c.get_name().to_string()).collect();
    let def: Vec<ConfigWrapper> =
        dconfig.get_prefix_sections(prefix).into_iter().filter(|c| !names.iter().any(|n| n == c.get_name())).collect();
    main.into_iter().chain(def).collect()
}

// display.PrinterDisplayTemplate.__init__ / load_config
fn printer_display_template(p: &mut Printer, config: &ConfigWrapper) -> Result<PrinterDisplayTemplate> {
    p.lookup_object("configfile")?;
    let filename = format!("{}/extras/display/display.cfg", klippy_dir(p));
    let dconfig = p
        .configfile()
        .borrow()
        .read_config(&filename)
        .map_err(|_| Error::config(format!("Cannot load config '{filename}'")))?;
    let mut out = PrinterDisplayTemplate::default();
    // display_template sections
    for c in main_then_default(config, &dconfig, "display_template ") {
        let dt = display_template(p, &c)?;
        out.display_templates.insert(&dt.name.clone(), Rc::new(dt));
    }
    // display_data sections
    let mut groups: OrderedMap<Vec<ConfigWrapper>> = OrderedMap::new();
    for c in main_then_default(config, &dconfig, "display_data ") {
        let parts = words(c.get_name());
        if parts.len() != 3 {
            return Err(Error::config(format!("Section name '{}' is not valid", c.get_name())));
        }
        let g = parts[1].to_string();
        if !groups.contains(&g) {
            groups.insert(&g, Vec::new());
        }
        groups.get_mut(&g).unwrap().push(c.clone());
    }
    let names: Vec<String> = groups.keys().cloned().collect();
    for g in names {
        let dg = display_group(p, config, groups.get(&g).unwrap())?;
        out.display_data_groups.insert(&g, dg);
    }
    // display glyphs
    let prefix = "display_glyph ";
    for dg in main_then_default(config, &dconfig, prefix) {
        let glyph_name = dg.get_name()[prefix.len()..].to_string();
        if let Some(data) = dg.get("data").none().os()? {
            parse_glyph(&glyph_name, &data, 16, 16)?;
            out.display_glyphs.push(glyph_name.clone());
        }
        if let Some(data) = dg.get("hd44780_data").none().os()? {
            dg.getint("hd44780_slot").minval(0).maxval(7).i()?;
            parse_glyph(&glyph_name, &data, 5, 8)?;
            if !out.display_glyphs.contains(&glyph_name) {
                out.display_glyphs.push(glyph_name.clone());
            }
        }
    }
    Ok(out)
}
