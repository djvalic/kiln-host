//! Renders checked against Jinja2 3.1.6 under Klipper's environment (the
//! expected texts are klippy's, from tools/edge-oracle/jinja's oracle);
//! the full comparison is tools/edge-oracle/jinja/check.sh.

use kiln_template::klipper::{create_template_context, PrinterState, Recorder, TemplateWrapper};
use std::rc::Rc;

fn render(script: &str) -> String {
    let tw = match TemplateWrapper::new("T", script) {
        Ok(t) => t,
        Err(e) => return e.text().to_string(),
    };
    let ctx = create_template_context(Rc::new(PrinterState::default()));
    let mut rec = Recorder::default();
    match tw.render(&ctx, &mut rec, 0) {
        Ok(s) => s,
        Err(e) => e,
    }
}

#[test]
fn scoping() {
    assert_eq!(render("{% set x = 1 %}{% for i in range(3) %}{% set x = x + i %}[{x}]{% endfor %}{x}"), "[1][2][3]1");
    assert_eq!(render("{% set w = 9 %}{% for i in range(3) %}[{w}]{% set w = i %}[{w}]{% endfor %}"), "[9][0][9][1][9][2]");
    // a name the root stores later is undefined inside an earlier loop
    assert_eq!(render("{% for i in [1] %}{late}{% endfor %}{% set late = 5 %}{late}"), "5");
    assert_eq!(render("{% set ns = namespace(a=1) %}{% for i in range(4) %}{% set ns.a = ns.a + i %}{% endfor %}{ns.a}"), "7");
    assert_eq!(render("{% set z = 3 %}{% macro m(x) %}[{x}{z}]{% endmacro %}{% set z = 4 %}{m(1)}"), "[14]");
}

#[test]
fn numbers() {
    assert_eq!(render("{7/2} {6/2} {7//2} { -7//2} {-7//2} { -7%3} {2**10} { -2**2}"), "3.5 3.0 3 -43 2 1024 4");
    assert_eq!(render("{0.1+0.2} {1e16} {1e-5} { -0.0} {1/3}"), "0.30000000000000004 1e+16 1e-05 -0.0 0.3333333333333333");
    assert_eq!(render("{2.675|round(2)} {2.5|round} {'1.9'|int} {'abc'|int} {' 12 '|int} {'x'|float}"), "2.67 2.0 1 0 12 0.0");
    assert_eq!(render("{'%.2f|%05.1f|%d|%g' % (2.675, -2.345, 3.9, 1e-5)}"), "2.67|-02.3|3|1e-05");
    assert_eq!(render("{'{:^10.0%}|{:,}'.format(0.456, 1234567)}"), "   46%    |1,234,567");
}

#[test]
fn whitespace_and_undefined() {
    assert_eq!(render("a {-7//2} b\nc {7 -} d"), "a3 b\nc 7d");
    assert_eq!(render("[{missing}] [{missing|default(7)}] [{missing is defined}]"), "[] [7] [False]");
    assert_eq!(
        render("{missing.attr}"),
        "Error evaluating 'T': jinja2.exceptions.UndefinedError: 'missing' is undefined\n"
    );
    assert_eq!(
        render("{'inf'|float|int}"),
        "Error evaluating 'T': NameError: name 'inf' is not defined\n"
    );
}

#[test]
fn load_errors() {
    assert_eq!(render("G1 X{{ 1 }}"), "Error loading template 'T'\nline 1: G1 X{{ 1 }} # expected token ':', got '}'");
    assert_eq!(
        render("G28\n{% if x %}\nG1"),
        "Error loading template 'T'\nline 2: {% if x %} # Unexpected end of template. Jinja was looking for the following tags: 'elif' or 'else' or 'endif'. The innermost block that needs to be closed is 'if'."
    );
    assert_eq!(render("{x|floatt}"), "Error loading template 'T'\nline 1: {x|floatt} # No filter named 'floatt'.");
    assert_eq!(render("{% if 1 %}{x|floatt}{% endif %}"), "Error evaluating 'T': jinja2.exceptions.TemplateRuntimeError: No filter named 'floatt' found.\n");
}

#[test]
fn actions() {
    let tw = TemplateWrapper::new("T", "{action_respond_info('one\\n  two ')}{action_emergency_stop()}G1").unwrap();
    let ctx = create_template_context(Rc::new(PrinterState::default()));
    let mut rec = Recorder::default();
    assert_eq!(tw.render(&ctx, &mut rec, 0).unwrap(), "G1");
    assert_eq!(rec.calls, vec!["respond_raw '// one\\n// two'", "shutdown 'Shutdown due to action_emergency_stop'"]);
}
