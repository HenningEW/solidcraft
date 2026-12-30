use std::time::{Duration, Instant};

use cad_values::{Loop2, Region2, Vec2, Vec3};
use serde_json::{Map, Value, json};
use solidcraft_machining::{
    ContourParams, Coolant, Cut, Feeds, Heights, LatheSpindle, Move, Operation, PocketParams, Program, Side, Tool, ToolKind, Toolpath, Units,
    contour, pocket, readback,
};

use super::*;

/// The posts that ship as files in `assets/machining/posts/`; nothing is compiled in.
const SHIPPED: [&str; 5] = ["linuxcnc", "grbl", "mach3", "haas", "haas-classic"];
/// The lathe posts that ship beside them: they write turning programs only.
const SHIPPED_LATHE: [&str; 2] = ["haas-lathe", "sinumerik-iso-turn"];

fn bundled_source(name: &str) -> String {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../assets/machining/posts").join(format!("{name}.js"));
    std::fs::read_to_string(&path).unwrap()
}

fn bundled(name: &str) -> JsPost {
    JsPost::load(&bundled_source(name)).unwrap()
}

fn v(x: f64, y: f64) -> Vec2 {
    Vec2::new(x, y)
}

fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Region2 {
    Region2 { outer: Loop2::polygon(&[v(x0, y0), v(x1, y0), v(x1, y1), v(x0, y1)]), holes: vec![] }
}

fn tool(number: u32, d: f64) -> Tool {
    Tool::new(number, ToolKind::FlatEndmill, d, 20.0)
}

fn cut(bottom: f64, stepdown: f64) -> Cut {
    Cut {
        heights: Heights { clearance: 10.0, retract: 2.0, top: 0.0, bottom },
        feeds: Feeds { cut: 600.0, plunge: 200.0 },
        stepdown,
        link: Default::default(),
    }
}

fn op(name: &str, tool: Tool, coolant: bool, path: Toolpath) -> Operation {
    Operation {
        name: name.into(),
        tool,
        spindle_rpm: 12000.0,
        coolant: if coolant { Coolant::Water } else { Coolant::Off },
        path,
        cycles: Vec::new(),
        lathe: None,
        orientation: None,
        measure: None,
    }
}

/// A contour round a plate with a round island (true arcs) and a pocket, two tools.
fn machining_program() -> Program {
    let island = Loop2::circle(v(30.0, 20.0), 5.0);
    let plate = Region2 { outer: rect(0.0, 0.0, 60.0, 40.0).outer, holes: vec![island] };
    let c = ContourParams {
        side: Side::Outside,
        climb: true,
        stock_to_leave: 0.0,
        tolerance: 0.01,
        ramp_angle: 0.0,
        stock_to_leave_axial: 0.0,
        options: Default::default(),
    };
    let contour_path = contour(&[plate], &tool(1, 6.0), &c, &cut(-4.0, 2.0)).unwrap();
    let p = PocketParams { stepover: 2.5, climb: true, stock_to_leave: 0.0, tolerance: 0.01, ramp_angle: 0.0, stock_to_leave_axial: 0.0 };
    let pocket_path = pocket(&[rect(10.0, 10.0, 40.0, 30.0)], &tool(2, 4.0), &p, &cut(-3.0, 1.5)).unwrap();
    Program {
        comment: String::new(),
        name: "Plate (rev 2)".into(),
        work_offset: Some(2),
        stock: None,
        operations: vec![op("Contour", tool(1, 6.0), true, contour_path), op("Pocket", tool(2, 4.0), false, pocket_path)],
    }
}

/// Rapids, a line and two arcs, a path the arc tests can check I and J against.
fn arc_program() -> Program {
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let path = Toolpath {
        moves: vec![
            Move::Rapid { to: at(0.0, 0.0, 10.0) },
            Move::Rapid { to: at(10.0, 0.0, 2.0) },
            Move::Feed { to: at(10.0, 0.0, -1.0), feed: 200.0 },
            // Quarter circle round (0, 0): from (10, 0) to (0, 10).
            Move::Arc { to: at(0.0, 10.0, -1.0), center: v(0.0, 0.0), ccw: true, feed: 600.0 },
            // Clockwise round (0, 20): from (0, 10) to (10, 20), three quarters of a turn.
            Move::Arc { to: at(10.0, 20.0, -1.0), center: v(0.0, 20.0), ccw: false, feed: 600.0 },
            Move::Rapid { to: at(10.0, 20.0, 10.0) },
        ],
    };
    Program { comment: String::new(), name: "arcs".into(), work_offset: None, stock: None, operations: vec![op("Arcs", tool(1, 6.0), false, path)] }
}

/// A script with `post` metadata and the two needed events, then `extra`.
fn script(extra: &str) -> String {
    format!(
        r#"const post = {{ name: "T", extension: "nc", units: "mm", decimals: 3, properties: {{ a: 1, s: "x", on: true }},
        comment: {{ open: "(", close: ")" }} }};
        function onRapid(m) {{ block("G0", "X" + fmt(m.x), "Y" + fmt(m.y), "Z" + fmt(m.z)); }}
        function onLinear(m) {{ block("G1", "X" + fmt(m.x), "Y" + fmt(m.y), "Z" + fmt(m.z), "F" + fmt(m.feed)); }}
        function onArc(m) {{ block(m.ccw ? "G3" : "G2", "X" + fmt(m.x), "Y" + fmt(m.y), "I" + fmt(m.i), "J" + fmt(m.j)); }}
        {extra}"#
    )
}

fn small() -> Limits {
    Limits { max_cost: 200_000_000, loop_iterations: 200_000, ..Limits::default() }
}

fn load(extra: &str) -> JsPost {
    JsPost::load_with(&script(extra), small()).unwrap()
}

fn text_of(post: &JsPost, program: &Program) -> String {
    post.encode(program).unwrap().text
}

fn error_of(post: &JsPost, program: &Program) -> String {
    post.encode(program).unwrap_err().to_string()
}

#[test]
fn shipped_posts_load_and_describe_themselves() {
    for name in SHIPPED {
        let post = bundled(name);
        let info = post.info();
        assert!(!info.name.is_empty() && !info.description.is_empty());
        assert_eq!(info.units, Units::Mm);
        assert_eq!(info.comment, Some(CommentDelimiters { open: "(".into(), close: ")".into() }));
        assert!(!info.lathe, "{name}");
    }
    for name in SHIPPED_LATHE {
        let info = bundled(name).info().clone();
        assert!(!info.name.is_empty() && !info.description.is_empty() && info.lathe, "{name}");
    }
    let info = bundled("linuxcnc").info().clone();
    assert_eq!((info.name.as_str(), info.extension.as_str(), info.decimals), ("LinuxCNC", "ngc", 3));
    assert_eq!(info.properties.get("toolLengthComp"), Some(&json!(true)));
}

#[test]
fn metadata_is_validated() {
    let ok = JsPost::load(&script("")).unwrap();
    assert_eq!(ok.info().line_numbers, None);
    let numbered = script("").replace("decimals: 3,", "decimals: 3, lineNumbers: { start: 10, step: 5 },");
    assert_eq!(JsPost::load(&numbered).unwrap().info().line_numbers, Some(solidcraft_machining::LineNumbers { start: 10, step: 5 }));
    for (from, to) in [
        ("units: \"mm\"", "units: \"furlong\""),
        ("units: \"mm\"", "units: 1"),
        ("extension: \"nc\"", "extension: \"toolongextension\""),
        ("extension: \"nc\"", "extension: \"a.b\""),
        ("decimals: 3", "decimals: 12"),
        ("name: \"T\"", "name: \"\""),
        ("on: true", "on: () => 1"),
        ("decimals: 3,", "decimals: 3, lineNumbers: { start: 1, step: 0 },"),
        ("comment: { open: \"(\"", "comment: { open: \"\""),
    ] {
        assert!(JsPost::load(&script("").replace(from, to)).is_err(), "{from} -> {to}");
    }
    assert!(JsPost::load(&script("").replace("function onLinear", "function other")).is_err());
}

#[test]
fn hostile_sources_are_errors() {
    assert!(JsPost::load("const post = {").is_err(), "syntax error");
    assert!(JsPost::load("1 + 1").unwrap_err().to_string().contains("post"), "no post object");
    let e = JsPost::load("throw new Error('boom at load');").unwrap_err().to_string();
    assert!(e.contains("boom at load"), "{e}");
    assert!(JsPost::load("const post = 5;").is_err());
    assert!(JsPost::load("const post = null;").is_err());
    assert!(JsPost::load(&" ".repeat((1 << 20) + 1)).is_err(), "source size");
    assert!(JsPost::load("").is_err());
    // Not allowed to reach the host.
    for probe in ["require('fs')", "process.exit(1)", "fetch('http://x')", "console.log(1)", "XMLHttpRequest"] {
        assert!(JsPost::load_with(&script(probe), small()).is_err(), "{probe}");
    }
}

#[test]
fn a_throwing_event_reports_its_message() {
    let post = load("function onProgramStart() { error('no tool changer here'); }");
    let e = error_of(&post, &arc_program());
    assert!(e.contains("no tool changer here"), "{e}");
    let post = load("function onSpindle() { throw new TypeError('bad ' + undefinedName); }");
    assert!(post.encode(&arc_program()).is_err());
}

#[test]
fn an_endless_loop_stops_quickly() {
    // With the default limits too, not only the small ones of the other tests.
    for (limits, what) in [(Limits::default(), "default"), (small(), "small")] {
        for body in ["while (true) {}", "for (;;) {}", "do {} while (true);"] {
            let started = Instant::now();
            let post = JsPost::load_with(&script(&format!("function onProgramStart() {{ {body} }}")), limits).unwrap();
            assert!(post.encode(&arc_program()).is_err(), "{what} {body}");
            assert!(started.elapsed() < Duration::from_secs(20), "{what} {body} took {:?}", started.elapsed());
        }
    }
    // In the top level, which `load` runs.
    let started = Instant::now();
    assert!(JsPost::load_with(&script("while (true) {}"), small()).is_err());
    assert!(started.elapsed() < Duration::from_secs(10));
}

#[test]
fn work_without_loops_is_metered_too() {
    // Exponential recursion needs no loop; only the instruction budget stops it.
    let started = Instant::now();
    let post = load("function fib(n) { return n < 2 ? n : fib(n - 1) + fib(n - 2); } function onProgramStart() { fib(60); }");
    let e = error_of(&post, &arc_program());
    assert!(e.contains("computing time"), "{e}");
    assert!(started.elapsed() < Duration::from_secs(20));
    // Many calls that each loop a little: no call is over the loop limit, the whole is.
    let post = load("function onProgramStart() { for (let i = 0; i < 190000; i++) { for (let j = 0; j < 190000; j++) {} } }");
    assert!(post.encode(&arc_program()).is_err());
}

#[test]
fn a_recursion_bomb_is_an_error() {
    let post = load("function f(n) { return f(n + 1) + 1; } function onProgramStart() { f(0); }");
    assert!(post.encode(&arc_program()).is_err());
    // Through a callback of a built-in array method too.
    let post = load("function g(n) { return [1].map(() => g(n + 1)); } function onProgramStart() { g(0); }");
    assert!(post.encode(&arc_program()).is_err());
}

#[test]
fn huge_output_is_an_error() {
    let limits = Limits { max_lines: 1000, max_output: 10_000, ..small() };
    let lines = JsPost::load_with(&script("function onProgramStart() { for (let i = 0; i < 100000; i++) write('G0 X1'); }"), limits).unwrap();
    assert!(error_of(&lines, &arc_program()).contains("lines"));
    let bytes = JsPost::load_with(&script("function onProgramStart() { for (let i = 0; i < 100; i++) write('x'.repeat(1000)); }"), limits).unwrap();
    assert!(error_of(&bytes, &arc_program()).contains("bytes"));
    // One enormous string.
    let big = load("function onProgramStart() { write('x'.repeat(2 ** 31)); }");
    assert!(big.encode(&arc_program()).is_err());
    let big = load("function onProgramStart() { write(''.padEnd(2 ** 31, 'ab')); }");
    assert!(big.encode(&arc_program()).is_err());
    // The default cap is 64 MiB and two million lines.
    let l = Limits::default();
    assert_eq!((l.max_output, l.max_lines, l.max_source), (64 << 20, 2_000_000, 1 << 20));
}

#[test]
fn a_missing_handler_is_an_error_not_a_gap() {
    let post = JsPost::load_with(&script("").replace("function onArc", "function notAnArc"), small()).unwrap();
    let e = error_of(&post, &arc_program());
    assert!(e.contains("onArc"), "{e}");
}

#[test]
fn numbers_are_formatted_as_asked() {
    let post = load(
        r#"function onProgramStart() {
            write(fmt(1.23456));
            write(fmt(1.5, { decimals: 0 }) + " " + fmt(2.5, { decimals: 0 }));
            write(fmt(10, { trailingZeros: true }) + " " + fmt(10.5, { trailingZeros: true, decimals: 2 }));
            write(fmt(3, { forceSign: true }) + " " + fmt(-3, { forceSign: true }) + " " + fmt(0, { forceSign: true }));
            write(fmt(5, { forceDecimal: true }) + " " + fmt(5.25, { forceDecimal: true }));
            write(fmt(-0.0001) + " " + fmt(-0, { trailingZeros: true }));
            write(fmt(12.345678, { decimals: 4 }) + " " + fmt(100, { decimals: 4 }));
            write(fmt(0.1 + 0.2));
          }"#,
    );
    let text = text_of(&post, &arc_program());
    let lines: Vec<&str> = text.lines().take(8).collect();
    assert_eq!(lines[0], "1.235");
    assert_eq!(lines[1], "2 3");
    assert_eq!(lines[2], "10.000 10.50");
    assert_eq!(lines[3], "+3 -3 +0");
    assert_eq!(lines[4], "5. 5.25");
    assert_eq!(lines[5], "0 0.000");
    assert_eq!(lines[6], "12.3457 100");
    assert_eq!(lines[7], "0.3");
}

#[test]
fn numbers_that_are_not_numbers_are_errors() {
    for bad in ["NaN", "Infinity", "-Infinity", "'12'", "undefined", "null", "1e300", "{}"] {
        let post = load(&format!("function onProgramStart() {{ write(fmt({bad})); }}"));
        assert!(error_of(&post, &arc_program()).contains("fmt"), "{bad}");
    }
    let post = load("function onProgramStart() { write(fmt(1, { decimals: 12 })); }");
    assert!(post.encode(&arc_program()).is_err());
    let post = load("function onProgramStart() { write(fmt(1, { decimals: -1 })); }");
    assert!(post.encode(&arc_program()).is_err());
    // A program with a coordinate that is not a number never reaches the script.
    let mut p = arc_program();
    p.operations[0].path.moves[1] = Move::Rapid { to: Vec3::new(f64::NAN, 0.0, 0.0) };
    assert!(bundled("linuxcnc").encode(&p).is_err());
    let mut p = arc_program();
    p.operations[0].path.moves[2] = Move::Feed { to: Vec3::new(1.0, 0.0, 0.0), feed: f64::INFINITY };
    assert!(bundled("grbl").encode(&p).is_err());
    let mut p = arc_program();
    p.operations[0].path.moves[3] = Move::Arc { to: Vec3::new(0.0, 10.0, -1.0), center: v(f64::NAN, 0.0), ccw: true, feed: 600.0 };
    assert!(bundled("grbl").encode(&p).is_err());
    let mut p = arc_program();
    p.operations[0].spindle_rpm = f64::NAN;
    assert!(bundled("grbl").encode(&p).is_err());
}

#[test]
fn block_skips_empty_words_and_empty_blocks() {
    let post = load(
        r#"function onProgramStart() {
            block("G0", "", null, undefined, false, "X1", 0, "Y2");
            block("", null, undefined, false);
            block();
            block("M30");
            write("raw  line\nsecond");
            write("tab\there ä");
          }"#,
    );
    let text = text_of(&post, &arc_program());
    let lines: Vec<&str> = text.lines().take(5).collect();
    assert_eq!(lines, ["G0 X1 0 Y2", "M30", "raw  line", "second", "tab here ?"]);
}

#[test]
fn line_numbers_count_blocks_but_not_comments() {
    let source = script("function onProgramStart() { comment('hello'); block('G90'); write('raw'); block(''); block('G21'); }")
        .replace("decimals: 3,", "decimals: 3, lineNumbers: { start: 10, step: 5 },");
    let post = JsPost::load_with(&source, small()).unwrap();
    let text = text_of(&post, &arc_program());
    let lines: Vec<&str> = text.lines().take(4).collect();
    assert_eq!(lines, ["(hello)", "N10 G90", "raw", "N15 G21"]);
    assert!(text.contains("N20 G0 "));
}

#[test]
fn numbered_programs_read_back() {
    let source = bundled_source("linuxcnc").replace("lineNumbers: null", "lineNumbers: { start: 10, step: 10 }");
    let post = JsPost::load(&source).unwrap();
    let program = machining_program();
    let text = text_of(&post, &program);
    assert!(text.contains("N10 G17 G21") && text.contains("\nN20 G55\n"), "{text}");
    assert!(!text.contains("N10 (") && text.starts_with("(Plate"));
    let rb = readback(&text, &program, &post.readback_post()).unwrap();
    assert!(rb.within(), "{rb:?}");
}

#[test]
fn modal_values_are_written_only_when_they_change() {
    let post = load(
        r#"const g = modal("G"); const x = modal("X", { decimals: 2 }); const f = modal("F", { decimals: 0 });
        function onProgramStart() {
          write([g.format(1), x.format(1.5), f.format(100)].join("|"));
          write([g.format(1), x.format(1.5), f.format(100)].join("|"));
          write([g.format(1), x.format(1.501), f.format(100.4)].join("|"));
          write([g.format(1), x.format(1.504), f.format(101)].join("|"));
          write(x.force(1.504) + "|" + x.format(1.504));
          x.reset();
          write(x.format(1.504));
          write(g.format("1") + "|" + g.format("2") + "|" + g.format("2"));
        }"#,
    );
    let text = text_of(&post, &arc_program());
    let lines: Vec<&str> = text.lines().take(7).collect();
    assert_eq!(lines[0], "G1|X1.5|F100");
    assert_eq!(lines[1], "||");
    // Only what is written counts: 1.501 and 1.5 are the same at two decimals.
    assert_eq!(lines[2], "||");
    assert_eq!(lines[3], "||F101");
    assert_eq!(lines[4], "X1.5|");
    assert_eq!(lines[5], "X1.5");
    assert_eq!(lines[6], "|G2|");
}

#[test]
fn modal_values_are_forgotten_at_each_operation() {
    let post = load("const g = modal('G'); function onOperationStart(op) { write(op.name + ' ' + g.format(1) + g.format(1)); }");
    let text = text_of(&post, &machining_program());
    let starts: Vec<&str> = text.lines().filter(|l| l.starts_with("Contour") || l.starts_with("Pocket")).collect();
    assert_eq!(starts, ["Contour G1", "Pocket G1"]);
}

#[test]
fn comments_are_made_safe() {
    let post = load(
        r#"function onProgramStart() {
            comment("plain (nested) text");
            comment("line\nbreak\r\n(and) café");
            comment("a".repeat(300));
            comment(42);
          }"#,
    );
    let text = text_of(&post, &arc_program());
    let lines: Vec<&str> = text.lines().take(4).collect();
    assert_eq!(lines[0], "(plain nested text)");
    assert_eq!(lines[1], "(line?break?and caf?)");
    assert_eq!(lines[2], format!("({})", "a".repeat(120)));
    assert_eq!(lines[3], "(42)");
    // A semicolon style, and a post with no comments at all.
    let semi =
        script("function onProgramStart() { comment('a ; b\\n(c)'); }").replace("{ open: \"(\", close: \")\" }", "{ open: \"; \", close: \"\" }");
    let text = text_of(&JsPost::load_with(&semi, small()).unwrap(), &arc_program());
    assert_eq!(text.lines().next(), Some("; a  b?(c)"));
    let none =
        script("function onProgramStart() { comment('gone'); block('M0'); }").replace("comment: { open: \"(\", close: \")\" }", "comment: null");
    let text = text_of(&JsPost::load_with(&none, small()).unwrap(), &arc_program());
    assert_eq!(text.lines().next(), Some("M0"));
}

#[test]
fn arcs_carry_the_right_centre_and_sweep() {
    let post = load(
        r#"function onArc(m) {
            write(["ARC", m.ccw ? "ccw" : "cw", fmt(m.x), fmt(m.y), fmt(m.cx), fmt(m.cy), fmt(m.i), fmt(m.j), fmt(m.sweep, { decimals: 5 }), m.plane,
              fmt(m.from.x) + "," + fmt(m.from.y)].join(" "));
          }"#,
    );
    let text = text_of(&post, &arc_program());
    let arcs: Vec<&str> = text.lines().filter(|l| l.starts_with("ARC")).collect();
    assert_eq!(arcs.len(), 2);
    // From (10, 0) round (0, 0) to (0, 10): centre relative to the start is (-10, 0), a quarter turn.
    assert_eq!(arcs[0], "ARC ccw 0 10 0 0 -10 0 1.5708 XY 10,0");
    // From (0, 10) round (0, 20) clockwise to (10, 20): centre (0, 20), I = 0, J = 10, three quarters of a turn.
    assert_eq!(arcs[1], "ARC cw 10 20 0 20 0 10 -4.71239 XY 0,10");
    // The bundled posts write the same I and J.
    let program = arc_program();
    let ngc = text_of(&bundled("linuxcnc"), &program);
    assert!(ngc.contains("G3 X0 Y10 I-10 J0 F600"), "{ngc}");
    assert!(ngc.contains("G2 X10 Y20 I0 J10"), "{ngc}");
    // The helix: Z written on the arc.
    let mut helix = arc_program();
    helix.operations[0].path.moves[4] = Move::Arc { to: Vec3::new(10.0, 20.0, -2.0), center: v(0.0, 20.0), ccw: false, feed: 600.0 };
    let ngc = text_of(&bundled("linuxcnc"), &helix);
    assert!(ngc.contains("G2 X10 Y20 Z-2 I0 J10"), "{ngc}");
}

#[test]
fn an_arc_that_rounds_to_a_full_circle_becomes_a_line() {
    let mut p = arc_program();
    p.operations[0].path.moves[3] = Move::Arc { to: Vec3::new(10.0, 0.0002, -1.0), center: v(0.0, 0.0), ccw: true, feed: 600.0 };
    p.operations[0].path.moves.remove(4);
    let ngc = text_of(&bundled("linuxcnc"), &p);
    assert!(!ngc.contains("G3 ") && !ngc.contains("G2 "), "{ngc}");
}

#[test]
fn the_host_gives_the_events_what_the_docs_say() {
    let post = load(
        r#"function onProgramStart(p) { write("P " + [p.name, p.workOffset, p.operationCount, p.units].join("|")); }
        function onOperationStart(o) { write("O " + [o.index, o.name, o.previousTool, o.spindleRpm, o.coolant].join("|")); }
        function onToolChange(t, o) { write("T " + [t.number, t.kind, t.kindLabel, t.diameter, t.fluteLength, t.flutes, o.name].join("|")); }
        function onSpindle(r, o) { write("S " + r + " " + o.name); }
        function onCoolant(on, o) { write("C " + on + " " + o.name); }
        function onOperationEnd(o) { write("E " + o.name); }
        function onProgramEnd(p) { write("END " + p.name); }"#,
    );
    let text = text_of(&post, &machining_program());
    let events: Vec<&str> =
        text.lines().filter(|l| l.split(' ').next().is_some_and(|w| ["P", "O", "T", "S", "C", "E", "END"].contains(&w))).collect();
    assert_eq!(
        events,
        [
            "P Plate (rev 2)|2|2|mm",
            "O 0|Contour||12000|true",
            "T 1|flat_endmill|flat end mill|6|20|2|Contour",
            "S 12000 Contour",
            "C true Contour",
            "E Contour",
            // Coolant goes off before the tool change, and the spindle is set again after it.
            "O 1|Pocket|1|12000|false",
            "C false Pocket",
            "T 2|flat_endmill|flat end mill|4|20|2|Pocket",
            "S 12000 Pocket",
            "E Pocket",
            "END Plate (rev 2)",
        ]
    );
}

#[test]
fn units_are_converted_before_the_events() {
    let source =
        script("function onProgramStart() { block('G20'); }").replace("units: \"mm\"", "units: \"inch\"").replace("decimals: 3", "decimals: 4");
    let post = JsPost::load_with(&source, small()).unwrap();
    assert_eq!(post.info().units, Units::Inch);
    let text = text_of(&post, &arc_program());
    // 10 mm is 0.3937 inch; 200 mm/min is 7.874 in/min.
    assert!(text.contains("G0 X0.3937 Y0 Z0.0787"), "{text}");
    assert!(text.contains("F7.874"), "{text}");
    let rb = readback(&text, &arc_program(), &post.readback_post()).unwrap();
    assert!(rb.within(), "{rb:?}");
}

#[test]
fn output_is_deterministic_and_has_no_clock_or_chance() {
    let post = load(
        r#"function onProgramStart() {
            write("R " + [Math.random(), Math.random()].join(" "));
            write("D " + Date.now() + " " + new Date().getTime() + " " + new Date(86400000).getTime());
          }"#,
    );
    let a = text_of(&post, &arc_program());
    let b = text_of(&post, &arc_program());
    assert_eq!(a, b);
    assert!(a.lines().nth(1).is_some_and(|l| l == "D 0 0 86400000"), "{a}");
    let r: Vec<f64> = a.lines().next().unwrap().split(' ').skip(1).map(|s| s.parse().unwrap()).collect();
    assert!(r.iter().all(|x| (0.0..1.0).contains(x)) && r[0] != r[1]);
    // A loaded post is reusable and its runs do not leak state into each other.
    let ngc = bundled("linuxcnc");
    let p = machining_program();
    let first = ngc.encode(&p).unwrap();
    assert_eq!(first, ngc.encode(&p).unwrap());
    assert_eq!(first, bundled("linuxcnc").encode(&p).unwrap());
}

#[test]
fn properties_override_defaults_and_unknown_ones_are_refused() {
    let post = load("function onProgramStart() { write([property('a'), property('s'), property('on')].join(' ')); }");
    assert_eq!(text_of(&post, &arc_program()).lines().next(), Some("1 x true"));
    let mut props = Map::new();
    props.insert("a".into(), json!(7));
    props.insert("on".into(), Value::Bool(false));
    let text = post.encode_with(&arc_program(), &props).unwrap().text;
    assert_eq!(text.lines().next(), Some("7 x false"));
    props.insert("nope".into(), json!(1));
    assert!(post.encode_with(&arc_program(), &props).unwrap_err().to_string().contains("nope"));
    let mut wrong = Map::new();
    wrong.insert("a".into(), json!("seven"));
    assert!(post.encode_with(&arc_program(), &wrong).is_err());
    let late = load("function onProgramStart() { property('missing'); }");
    assert!(late.encode(&arc_program()).is_err());
    // The bundled posts take their options this way.
    let ngc = bundled("linuxcnc");
    let mut no_comp = Map::new();
    no_comp.insert("toolLengthComp".into(), json!(false));
    no_comp.insert("endMove".into(), json!("g53z"));
    let text = ngc.encode_with(&machining_program(), &no_comp).unwrap().text;
    assert!(!text.contains("G43") && text.contains("G53 G0 Z0"), "{text}");
    let mut bad = Map::new();
    bad.insert("endMove".into(), json!("sideways"));
    assert!(ngc.encode_with(&machining_program(), &bad).is_err());
}

#[test]
fn linuxcnc_writes_the_program_the_way_the_controller_reads_it() {
    let text = text_of(&bundled("linuxcnc"), &machining_program());
    let lines: Vec<&str> = text.lines().collect();
    assert_eq!(lines[0], "(Plate (rev 2))".replace("(rev 2)", "rev 2"));
    assert_eq!(lines[1], "G17 G21 G40 G49 G80 G90 G94");
    assert_eq!(lines[2], "G55");
    assert_eq!(lines[3], "(Contour: T1 D6 flat end mill)");
    assert_eq!(&lines[4..8], ["M5", "T1 M6", "G43 H1", "S12000 M3"]);
    assert_eq!(lines[8], "M8");
    assert!(text.contains("(Pocket: T2 D4 flat end mill)"));
    let pocket_at = lines.iter().position(|l| l.starts_with("(Pocket")).unwrap();
    // Coolant off, spindle stop, tool change, new length, spindle on.
    assert_eq!(&lines[pocket_at + 1..pocket_at + 6], ["M9", "M5", "T2 M6", "G43 H2", "S12000 M3"]);
    assert_eq!(&lines[lines.len() - 2..], ["M5", "M30"]);
    // No diagonal rapids.
    assert!(lines.iter().all(|l| !(l.starts_with("G0 ") && l.contains('X') && l.contains('Z'))), "diagonal rapid in {text}");
    // Nothing but printable ASCII, one block per line.
    assert!(text.is_ascii() && !text.contains("\r"));
}

#[test]
fn grbl_pauses_for_a_manual_tool_change() {
    let text = text_of(&bundled("grbl"), &machining_program());
    assert!(text.contains("(Tool change: T2 flat end mill D4)\nM0\nS12000 M3"), "{text}");
    assert!(text.contains("(Tool change: T1 flat end mill D6)\nM0"), "{text}");
    assert!(!text.contains("M6") && !text.contains("G43") && !text.contains(';'), "{text}");
    assert!(!text.contains("M8") && !text.contains("M9"));
    assert!(text.trim_end().ends_with("M5\nM30"));
    let mut props = Map::new();
    props.insert("coolant".into(), json!(true));
    props.insert("pauseForToolChange".into(), json!(false));
    let text = bundled("grbl").encode_with(&machining_program(), &props).unwrap().text;
    assert!(text.contains("M8") && text.contains("M9") && !text.contains("M0"), "{text}");
}

#[test]
fn bundled_posts_read_back_within_tolerance() {
    for program in [machining_program(), arc_program()] {
        for name in SHIPPED {
            let post = bundled(name);
            let code = post.encode(&program).unwrap();
            assert_eq!(code.extension, post.info().extension);
            let rb = readback(&code.text, &program, &post.readback_post()).unwrap();
            assert!(rb.within(), "{name}: {rb:?}");
            assert!((rb.cut_length - rb.planned_cut_length).abs() < 0.1, "{name}: {rb:?}");
            assert!(rb.max_deviation < 0.01, "{name}: {rb:?}");
        }
    }
}

#[test]
fn a_post_is_a_machine_output() {
    use solidcraft_machining::MachineOutput;
    let post = bundled("grbl");
    assert_eq!((MachineOutput::name(&post), MachineOutput::extension(&post)), ("GRBL", "nc"));
    let boxed: Box<dyn MachineOutput> = Box::new(post);
    assert!(boxed.encode(&arc_program()).unwrap().text.contains("G3"));
}

#[test]
fn a_program_the_post_cannot_hold_is_refused() {
    let post = bundled("linuxcnc");
    let empty = Program { comment: String::new(), name: "x".into(), operations: vec![], work_offset: None, stock: None };
    assert!(post.encode(&empty).is_err());
    let mut p = arc_program();
    p.work_offset = Some(7);
    assert!(post.encode(&p).is_err());
    let mut p = arc_program();
    p.operations[0].spindle_rpm = 0.0;
    assert!(post.encode(&p).is_err());
}

fn drilling_program(cycle: solidcraft_machining::CycleKind, tool: Tool) -> Program {
    drilling_program_as(cycle, tool, false)
}

fn drilling_program_as(cycle: solidcraft_machining::CycleKind, tool: Tool, expanded: bool) -> Program {
    use solidcraft_machining::{DepthMode, DrillHole, DrillParams, drill};
    let hole = |x: f64| DrillHole { x, y: 10.0, top: 0.0, bottom: -8.0, through: false };
    let params = DrillParams {
        cycle,
        depth: DepthMode::Bottom,
        peck: 3.0,
        chip_retract: 0.5,
        dwell: 0.5,
        rpm: 400.0,
        order: true,
        return_to_r: false,
        expanded,
    };
    let (path, cycles) = drill(&[hole(10.0), hole(20.0), hole(30.0)], &tool, &params, &cut(-8.0, 1.0)).unwrap();
    let mut o = op("Drill", tool, false, path);
    o.cycles = cycles;
    Program { comment: String::new(), name: "Holes".into(), work_offset: None, stock: None, operations: vec![o] }
}

#[test]
fn drilling_cycles_are_written_as_canned_cycles_or_plain_moves() {
    use solidcraft_machining::CycleKind;
    let mut drill_tool = Tool::new(3, ToolKind::Drill, 5.0, 40.0);
    drill_tool.tip_angle = Some(118.0);
    for kind in [CycleKind::Drill, CycleKind::Dwell, CycleKind::Peck, CycleKind::ChipBreak, CycleKind::Bore] {
        let program = drilling_program(kind, drill_tool.clone());
        let post = bundled("linuxcnc");
        let text = text_of(&post, &program);
        let g = format!("G{}", kind.g_code());
        assert_eq!(text.lines().filter(|l| l.contains(&g)).count(), 1, "one cycle block: {text}");
        assert!(text.contains("G98") && text.contains("G80"), "{text}");
        let rb = readback(&text, &program, &post.readback_post()).unwrap();
        assert!(rb.within(), "{kind:?}: {rb:?}\n{text}");
        // GRBL has no canned cycles: every hole is plain moves.
        let grbl = bundled("grbl");
        let plain = text_of(&grbl, &program);
        assert!(!plain.contains(&g) && !plain.contains("G80"), "{plain}");
        let rb = readback(&plain, &program, &grbl.readback_post()).unwrap();
        assert!(rb.within(), "{kind:?}: {rb:?}\n{plain}");
    }
}

#[test]
fn tapping_is_rigid_on_linuxcnc_and_reverses_the_spindle_on_grbl() {
    use solidcraft_machining::CycleKind;
    let mut tap = Tool::new(4, ToolKind::Tap, 6.0, 20.0);
    tap.pitch = Some(1.0);
    let program = drilling_program(CycleKind::Tap, tap);
    let post = bundled("linuxcnc");
    let text = text_of(&post, &program);
    assert!(text.contains("G84") && text.contains("F400"), "{text}");
    assert!(readback(&text, &program, &post.readback_post()).unwrap().within(), "{text}");
    let grbl = bundled("grbl");
    let plain = text_of(&grbl, &program);
    assert_eq!(plain.matches("M4").count(), 3, "{plain}");
    assert!(readback(&plain, &program, &grbl.readback_post()).unwrap().within(), "{plain}");
}

#[test]
fn mach3_writes_incremental_arc_centres_cycles_and_its_dwell_unit() {
    use solidcraft_machining::CycleKind;
    let post = bundled("mach3");
    assert_eq!((post.info().name.as_str(), post.info().extension.as_str()), ("Mach3/Mach4", "tap"));
    let arcs = text_of(&post, &arc_program());
    assert!(arcs.contains("G91.1") && arcs.contains("G3"), "{arcs}");
    let mut tap = Tool::new(4, ToolKind::Tap, 6.0, 20.0);
    tap.pitch = Some(1.0);
    let program = drilling_program(CycleKind::Tap, tap);
    let text = text_of(&post, &program);
    assert!(text.contains("G84") && text.contains("G80"), "{text}");
    assert!(readback(&text, &program, &post.readback_post()).unwrap().within(), "{text}");
    let mut drill_tool = Tool::new(3, ToolKind::Drill, 5.0, 40.0);
    drill_tool.tip_angle = Some(118.0);
    let program = drilling_program(CycleKind::Dwell, drill_tool);
    assert!(text_of(&post, &program).contains("P0.5"));
    let mut props = Map::new();
    props.insert("dwellInMilliseconds".into(), json!(true));
    let ms = post.encode_with(&program, &props).unwrap().text;
    assert!(ms.contains("P500") && !ms.contains("P0.5"), "{ms}");
    props.insert("cannedCycles".into(), json!(false));
    let plain = post.encode_with(&program, &props).unwrap().text;
    assert!(!plain.contains("G82") && plain.contains("G4 P500"), "{plain}");
    assert!(readback(&plain, &program, &post.readback_post()).unwrap().within(), "{plain}");
}

#[test]
fn cycles_written_as_single_blocks_have_no_canned_cycle_in_any_post() {
    use solidcraft_machining::CycleKind;
    let mut drill_tool = Tool::new(3, ToolKind::Drill, 5.0, 40.0);
    drill_tool.tip_angle = Some(118.0);
    let mut tap = Tool::new(4, ToolKind::Tap, 6.0, 20.0);
    tap.pitch = Some(1.0);
    for name in ["linuxcnc", "grbl", "mach3"] {
        let post = bundled(name);
        for kind in [CycleKind::Drill, CycleKind::Dwell, CycleKind::Peck, CycleKind::ChipBreak, CycleKind::Bore, CycleKind::Tap] {
            let tool = if kind == CycleKind::Tap { tap.clone() } else { drill_tool.clone() };
            let program = drilling_program_as(kind, tool, true);
            let text = text_of(&post, &program);
            let canned = text.split_whitespace().any(|w| ["G81", "G82", "G83", "G84", "G85", "G73", "G98", "G99"].contains(&w));
            assert!(!canned, "{name} {kind:?}: {text}");
            let rb = readback(&text, &program, &post.readback_post()).unwrap();
            assert!(rb.within(), "{name} {kind:?}: {rb:?}\n{text}");
            if kind == CycleKind::Tap {
                // The spindle turns round at the bottom of each hole and back at the top.
                let words = |w: &str| text.split_whitespace().filter(|x| *x == w).count();
                assert_eq!((words("M4"), words("M3")), (3, 3 + 1), "{name}: {text}");
            }
            if kind == CycleKind::Dwell {
                assert!(text.contains("G4") || text.contains("G04"), "{name}: {text}");
            }
        }
    }
}

/// `arc_program` with the coolant of its one operation set.
fn cooled(coolant: Coolant) -> Program {
    let mut p = arc_program();
    p.operations[0].coolant = coolant;
    p
}

/// The lines of `text` that are one of the coolant codes `codes` (a whole line, not a comment).
fn coolant_lines<'a>(text: &'a str, codes: &[&str]) -> Vec<&'a str> {
    text.lines().filter(|l| codes.contains(l)).collect()
}

#[test]
fn haas_writes_header_tool_change_cycles_and_end_the_way_the_control_reads_them() {
    let post = bundled("haas");
    assert_eq!((post.info().name.as_str(), post.info().extension.as_str()), ("Haas NGC", "nc"));
    let text = text_of(&post, &machining_program());
    let lines: Vec<&str> = text.lines().collect();
    // Program start: the percent line, the O number, the name, the safety line, the work offset.
    assert_eq!(&lines[..3], ["%", "O00001", "(Plate rev 2)"]);
    assert_eq!(lines[3], "G17 G21 G40 G49 G80 G90 G94");
    assert_eq!(lines[4], "G55");
    assert_eq!(lines[5], "(Contour: T1 D6 flat end mill)");
    assert_eq!(&lines[6..11], ["M5", "M9", "T1 M6", "G43 H1", "S12000 M3"]);
    assert_eq!(lines[11], "M8");
    // Coolant off first, then the spindle stops for the next tool.
    let pocket_at = lines.iter().position(|l| l.starts_with("(Pocket")).unwrap();
    assert_eq!(&lines[pocket_at + 1..pocket_at + 7], ["M9", "M5", "M9", "T2 M6", "G43 H2", "S12000 M3"]);
    assert_eq!(&lines[lines.len() - 5..], ["M5", "M9", "G53 G0 Z0", "M30", "%"]);
    assert!(text.is_ascii());
    // Arcs: incremental I and J.
    let arcs = text_of(&post, &arc_program());
    assert!(arcs.contains("G3 X0 Y10 I-10 J0 F600") && arcs.contains("G2 X10 Y20 I0 J10"), "{arcs}");
    // Drilling: Haas syntax, G98, G83 with Q, then G80; a dwell word carries a decimal point.
    use solidcraft_machining::CycleKind;
    let mut drill_tool = Tool::new(3, ToolKind::Drill, 5.0, 40.0);
    drill_tool.tip_angle = Some(118.0);
    let peck = text_of(&post, &drilling_program(CycleKind::Peck, drill_tool.clone()));
    assert_eq!(peck.lines().filter(|l| l.contains("G83")).count(), 1, "{peck}");
    assert!(peck.contains("G83 X") && peck.contains(" Q") && peck.contains("G80"), "{peck}");
    let dwell = text_of(&post, &drilling_program(CycleKind::Dwell, drill_tool));
    assert!(dwell.contains("G82") && dwell.contains("P0.5"), "{dwell}");
    let mut tap = Tool::new(4, ToolKind::Tap, 6.0, 20.0);
    tap.pitch = Some(1.0);
    let tapped = text_of(&post, &drilling_program(CycleKind::Tap, tap));
    assert!(tapped.contains("G84") && tapped.contains("F400"), "{tapped}");
    // The smoothing level and the end move are properties; a bad value is refused.
    let mut props = Map::new();
    props.insert("smoothness".into(), json!(3));
    props.insert("programNumber".into(), json!(1234));
    props.insert("endMove".into(), json!("g53zy"));
    let smooth = post.encode_with(&arc_program(), &props).unwrap().text;
    assert!(smooth.starts_with("%\nO01234\n(arcs)\nG17 G21 G40 G49 G80 G90 G94\nG54\nG187 P3\n"), "{smooth}");
    assert!(smooth.ends_with("G53 G0 Z0\nG53 G0 Y0\nM30\n%\n"), "{smooth}");
    for (key, bad) in [("smoothness", json!(4)), ("programNumber", json!(0)), ("endMove", json!("sideways"))] {
        let mut props = Map::new();
        props.insert(key.into(), bad);
        assert!(post.encode_with(&arc_program(), &props).is_err(), "{key}");
    }
}

#[test]
fn every_coolant_gets_its_own_code_or_a_comment_never_a_wrong_code() {
    let haas = bundled("haas");
    // (coolant, codes it writes on and off, comment said instead)
    for (coolant, codes, said) in [
        (Coolant::Water, vec!["M8", "M9"], false),
        (Coolant::WaterThrough, vec!["M88", "M89"], false),
        (Coolant::HighPressure, vec!["M8 P2", "M9"], false),
        (Coolant::AirThrough, vec!["M73", "M74"], false),
        // The auto air gun (M83) is not tool air, and there is no code for these:
        (Coolant::Air, vec![], true),
        (Coolant::HighPressureThrough, vec![], true),
    ] {
        let text = text_of(&haas, &cooled(coolant));
        let found = coolant_lines(&text, &["M8", "M8 P2", "M88", "M89", "M73", "M74", "M83", "M84", "M7"]);
        let expected: Vec<&str> = if codes.is_empty() { vec![] } else { codes.iter().copied().filter(|c| *c != "M9").collect() };
        let mut codes_found = found.clone();
        // The off code of the water kinds is M9 (written with the program end's own M9 too).
        if coolant == Coolant::Water || coolant == Coolant::HighPressure {
            assert!(text.matches("\nM9\n").count() >= 2, "{coolant:?}: {text}");
        }
        codes_found.sort();
        let mut want = expected.clone();
        want.sort();
        assert_eq!(codes_found, want, "{coolant:?}: {text}");
        assert_eq!(text.contains("has no code on a Haas"), said, "{coolant:?}: {text}");
        assert!(!text.contains("M83") && !text.contains("M84") && !text.contains("M34") && !text.contains("M14"), "{coolant:?}: {text}");
    }
    // A change of kind between operations of one tool switches the old one off, then the new one on.
    let mut two = arc_program();
    let mut second = two.operations[0].clone();
    second.name = "Second".into();
    two.operations[0].coolant = Coolant::Water;
    second.coolant = Coolant::WaterThrough;
    two.operations.push(second);
    let text = text_of(&haas, &two);
    assert_eq!(coolant_lines(&text, &["M8", "M9", "M88", "M89"]), ["M9", "M8", "M9", "M88", "M89", "M9"], "{text}");
    // The generic posts: M8 water, M7 air from outside, M9 off; the rest is a comment.
    for name in ["linuxcnc", "mach3"] {
        let post = bundled(name);
        let water = text_of(&post, &cooled(Coolant::Water));
        assert!(coolant_lines(&water, &["M8"]).len() == 1 && water.contains("\nM9\n"), "{name}: {water}");
        let air = text_of(&post, &cooled(Coolant::Air));
        assert!(coolant_lines(&air, &["M7"]).len() == 1 && !air.contains("M8"), "{name}: {air}");
        let through = text_of(&post, &cooled(Coolant::WaterThrough));
        assert!(through.contains("coolant water_through has no code") && !through.contains("M8") && !through.contains("M7"), "{name}: {through}");
    }
    let mut on = Map::new();
    on.insert("coolant".into(), json!(true));
    let grbl = bundled("grbl");
    let text = grbl.encode_with(&cooled(Coolant::Water), &on).unwrap().text;
    assert!(coolant_lines(&text, &["M8"]).len() == 1, "{text}");
    let text = grbl.encode_with(&cooled(Coolant::AirThrough), &on).unwrap().text;
    assert!(text.contains("coolant air_through has no code on GRBL") && !text.contains("M8") && !text.contains("M7"), "{text}");
}

/// A post reads what the machine can do as `program.machine`; without a machine the field is absent
/// and every shipped post writes the same code as before.
#[test]
fn a_post_reads_the_capabilities_of_the_machine() {
    use solidcraft_machining::{LatheCaps, Machine};
    let src = r#"
        const post = { name: "caps", extension: "nc", units: "mm", comment: { open: "(", close: ")" } };
        function onProgramStart(program) {
          const m = program.machine;
          if (!m) { comment("none"); return; }
          comment("turrets=" + m.lathe.turrets + " stations=" + m.lathe.stationsPerTurret + " c=" + m.lathe.cAxis + " driven=" + m.lathe.drivenTools + " tail=" + m.lathe.tailstock);
          comment("css=" + m.lathe.constantSurfaceSpeed + " limit=" + m.lathe.cssRpmLimit + " sub=" + m.lathe.subSpindleMaxRpm + " turning=" + m.technologies.turning + " name=" + m.name + " travelX=" + m.travel.x);
        }
        function onOperationStart(op) {}
        function onToolChange(tool, op) {}
        function onSpindle(rpm) {}
        function onRapid(m) {}
        function onLinear(m) {}
        function onArc(m) {}
        function onProgramEnd(program) {}
    "#;
    let post = JsPost::load(src).unwrap();
    let program = arc_program();
    let none = post.encode(&program).unwrap().text;
    assert!(none.contains("none"), "{none}");
    let mut machine = Machine::new("sprint", "Sprint");
    machine.technologies.turning = true;
    machine.travel_x = Some(254.0);
    machine.lathe = LatheCaps {
        driven_tools: true,
        c_axis: true,
        constant_surface_speed: true,
        turrets: 3,
        stations_per_turret: 12,
        css_rpm_limit: Some(4000.0),
        ..LatheCaps::default()
    };
    let with = post.encode_for(&program, Some(&machine), &Map::new()).unwrap().text;
    assert!(with.contains("(turrets=3 stations=12 c=true driven=true tail=false)"), "{with}");
    assert!(with.contains("(css=true limit=4000 sub=undefined turning=true name=Sprint travelX=254)"), "{with}");
    // Without the capabilities in the record every one reads as off (the numbers are 0 or unset).
    let plain = post.encode_for(&program, Some(&Machine::new("m", "Mill")), &Map::new()).unwrap().text;
    assert!(plain.contains("turrets=0 stations=0 c=false driven=false") && plain.contains("turning=false"), "{plain}");
    // The shipped posts ignore the field: their code is the same with a machine.
    for name in SHIPPED {
        let post = bundled(name);
        let program = machining_program();
        assert_eq!(post.encode(&program).unwrap().text, post.encode_for(&program, Some(&machine), &Map::new()).unwrap().text, "{name}");
    }
}

/// A post reads a turning tool's insert and holder and any tool's place on a lathe, in its own units.
#[test]
fn a_post_reads_a_turning_tool_and_its_place() {
    use solidcraft_machining::turning::{Holder, Insert, InsertShape, TurningData};
    let src = r#"
        const post = { name: "tools", extension: "nc", units: "mm", comment: { open: "(", close: ")" } };
        function onProgramStart(program) {}
        function onOperationStart(op) {
          const t = op.tool;
          comment(t.kind + " edge=" + t.turning.edgeLength + " shape=" + t.turning.insertShape + " kappa=" + t.turning.approachAngle + " tip=" + t.turning.tipOrientation);
          comment("depth=" + t.turning.maxCutDepth.toFixed(3) + " T=" + t.turret + "/" + t.station + " dz=" + t.offsetZ + " dx=" + t.offsetX);
        }
        function onToolChange(tool, op) {}
        function onSpindle(rpm) {}
        function onRapid(m) {}
        function onLinear(m) {}
        function onArc(m) {}
        function onProgramEnd(program) {}
    "#;
    let post = JsPost::load(src).unwrap();
    let mut program = arc_program();
    let mut tool = Tool::new(4, ToolKind::TurningTool, 20.0, 12.0);
    tool.turning = Some(TurningData {
        insert: Insert { shape: Some(InsertShape::C), edge_length: Some(12.0), ..Insert::default() },
        holder: Holder { approach_angle: Some(90.0), tip_orientation: Some(3), ..Holder::default() },
        ..TurningData::default()
    });
    tool.turret = Some(1);
    tool.station = Some(4);
    tool.offset_z = Some(2.5);
    program.operations[0].tool = tool.clone();
    let text = text_of(&post, &program);
    assert!(text.contains("(turning_tool edge=12 shape=c kappa=90 tip=3)") && text.contains("(depth=8.000 T=1/4 dz=2.5 dx=undefined)"), "{text}");
    // In inches the lengths follow the post's unit; angles stay degrees.
    let inch = JsPost::load(&src.replace(r#"units: "mm""#, r#"units: "inch""#)).unwrap();
    let text = text_of(&inch, &program);
    assert!(text.contains("edge=0.4724") && text.contains("kappa=90 tip=3") && text.contains("dz=0.0984"), "{text}");
    // A drill keeps its place without any turning data.
    let mut drill = Tool::new(5, ToolKind::Drill, 6.0, 30.0);
    drill.turret = Some(2);
    program.operations[0].tool = drill;
    let src = r#"
        const post = { name: "drill", extension: "nc", units: "mm", comment: { open: "(", close: ")" } };
        function onOperationStart(op) { comment(op.tool.kind + " turning=" + (op.tool.turning !== undefined) + " T=" + op.tool.turret + "/" + op.tool.station); }
        function onRapid(m) {}
        function onLinear(m) {}
        function onArc(m) {}
    "#;
    let text = text_of(&JsPost::load(src).unwrap(), &program);
    assert!(text.contains("drill turning=false T=2/undefined"), "{text}");
}

// ---- lathe posts -----------------------------------------------------------------------------------

fn tip(r: f64, z: f64) -> Vec3 {
    Vec3::new(r, 0.0, z)
}

fn turn_tool(number: u32, station: u32) -> Tool {
    let mut t = Tool::new(number, ToolKind::TurningTool, 10.0, 10.0);
    t.station = Some(station);
    t
}

/// A bar turned to Ø40 with a 2 mm fillet at Z-30 (constant surface speed 200 m/min up to 3000 rev/min), then
/// a thread of lead 1.5 on Ø22 at a fixed 800 rev/min with another tool.
fn turning_program() -> Program {
    let rough = Toolpath {
        moves: vec![
            Move::Rapid { to: tip(22.0, 2.0) },
            Move::Rapid { to: tip(20.0, 2.0) },
            Move::Feed { to: tip(20.0, -30.0), feed: 0.25 },
            Move::ArcXz { to: tip(22.0, -32.0), center: v(22.0, -30.0), ccw: true, feed: 0.2 },
            Move::ArcXz { to: tip(20.0, -34.0), center: v(20.0, -32.0), ccw: false, feed: 0.2 },
            Move::Rapid { to: tip(23.0, -34.0) },
            Move::Rapid { to: tip(23.0, 2.0) },
        ],
    };
    let thread = Toolpath {
        moves: vec![
            Move::Spindle { rpm: 800.0 },
            Move::Rapid { to: tip(12.0, 3.0) },
            Move::Rapid { to: tip(11.0, 3.0) },
            Move::Thread { to: tip(11.0, -20.0), lead: 1.5 },
            Move::Rapid { to: tip(13.0, -20.0) },
            Move::Rapid { to: tip(13.0, 3.0) },
        ],
    };
    Program {
        name: "Welle".into(),
        comment: String::new(),
        work_offset: Some(1),
        stock: None,
        operations: vec![
            Operation {
                name: "Schruppen".into(),
                tool: turn_tool(1, 1),
                spindle_rpm: 1592.0,
                coolant: Coolant::Water,
                path: rough,
                cycles: Vec::new(),
                lathe: Some(LatheSpindle::css(200.0, Some(3000.0))),
                orientation: None,
                measure: None,
            },
            Operation {
                name: "Gewinde".into(),
                tool: turn_tool(3, 3),
                spindle_rpm: 800.0,
                coolant: Coolant::Water,
                path: thread,
                cycles: Vec::new(),
                lathe: Some(LatheSpindle::fixed()),
                orientation: None,
                measure: None,
            },
        ],
    }
}

fn has_line(text: &str, line: &str) -> bool {
    text.lines().any(|l| l == line)
}

fn has(text: &str, line: &str) {
    assert!(text.lines().any(|l| l == line), "no `{line}` in\n{text}");
}

#[test]
fn the_haas_lathe_post_writes_a_shaft_as_the_manual_does() {
    let post = bundled("haas-lathe");
    let program = turning_program();
    let code = post.encode(&program).unwrap();
    let text = &code.text;
    for line in [
        "%",
        "O00001",
        "G00 G18 G21 G40 G80 G99",
        "G54",
        "M5",
        "G53 X0",
        "G53 Z0",
        "T0101",
        "G50 S3000",
        "G96 S200 M3",
        "M8",
        "G0 X44 Z2",
        "X40",
        "G1 Z-30 F0.25",
        // From (20, -30) to (22, -32) about (22, -30): the angle from +X towards +Z grows: G2, I the radius distance.
        "G2 X44 Z-32 I2 K0 F0.2",
        // The way back out, from (22, -32) to (20, -34) about (20, -32): G3.
        "G3 X40 Z-34 I-2 K0",
        "T0303",
        "G97 S800 M3",
        "G32 X22 Z-20 F1.5",
        "M30",
    ] {
        has(text, line);
    }
    assert!(text.lines().last() == Some("%"));
    let rb = readback(text, &program, &post.readback_post()).unwrap();
    assert!(rb.within(), "{rb:?}");
    // Radius programming: X is the radius, the read-back needs the property to know.
    let mut props = Map::new();
    props.insert("diameterProgramming".into(), json!(false));
    let radius = post.encode_with(&program, &props).unwrap();
    has(&radius.text, "G0 X22 Z2");
    has(&radius.text, "G32 X11 Z-20 F1.5");
    let rb = readback(&radius.text, &program, &post.readback_post_with(&props)).unwrap();
    assert!(rb.within(), "{rb:?}");
    // Read as diameters, the radius program is far off: the check has teeth.
    let wrong = readback(&radius.text, &program, &post.readback_post()).unwrap();
    assert!(!wrong.within());
    // Line numbers.
    props = Map::new();
    props.insert("lineNumberStep".into(), json!(10));
    let numbered = post.encode_with(&program, &props).unwrap();
    assert!(numbered.text.lines().any(|l| l == "N20 G00 G18 G21 G40 G80 G99" || l.starts_with("N10 ")), "{}", numbered.text);
    assert!(readback(&numbered.text, &program, &post.readback_post()).unwrap().within());
}

#[test]
fn the_haas_lathe_post_in_inch_writes_surface_feet_and_a_long_lead() {
    let source = bundled_source("haas-lathe").replace("units: \"mm\"", "units: \"inch\"");
    let post = JsPost::load(&source).unwrap();
    let program = turning_program();
    let text = post.encode(&program).unwrap().text;
    has(&text, "G00 G18 G20 G40 G80 G99");
    // 200 m/min = 656 ft/min; the lead 1.5 mm = 0.059055 in; the diameter 22 mm = 0.8661 in.
    has(&text, "G96 S656 M3");
    has(&text, "G32 X0.8661 Z-0.7874 F0.059055");
    assert!(readback(&text, &program, &post.readback_post()).unwrap().within());
}

#[test]
fn the_sinumerik_iso_post_writes_its_defaults_and_each_property_changes_one_code() {
    let post = bundled("sinumerik-iso-turn");
    let program = turning_program();
    let text = post.encode(&program).unwrap().text;
    for line in [
        "G291",
        "G18 G21 G40 G80 G95",
        "T0101",
        "G50 S3000",
        "G96 S200 M3",
        "G2 X44 Z-32 I2 K0 F0.25".replace("F0.25", "F0.2").as_str(),
        "G97 S800 M3",
        "G32 X22 Z-20 F1.5",
        "G290",
        "M30",
    ] {
        has(&text, line);
    }
    assert!(text.lines().any(|l| l.contains("NOT checked against the Siemens")), "{text}");
    assert!(readback(&text, &program, &post.readback_post()).unwrap().within());
    let mut props = Map::new();
    props.insert("speedLimitCode".into(), json!("G92"));
    props.insert("feedPerRevCode".into(), json!("G99"));
    props.insert("threadCode".into(), json!("G33"));
    props.insert("toolFormat".into(), json!("t1d1"));
    props.insert("changePoint".into(), json!("g53"));
    props.insert("isoMode".into(), json!(false));
    let other = post.encode_with(&program, &props).unwrap().text;
    for line in ["G92 S3000", "G18 G21 G40 G80 G99", "G33 X22 Z-20 F1.5", "T3 D3", "G53 X0"] {
        has(&other, line);
    }
    assert!(!other.contains("G291"));
    assert!(readback(&other, &program, &post.readback_post_with(&props)).unwrap().within());
    props.insert("speedLimitCode".into(), json!("G51"));
    assert!(post.encode_with(&program, &props).is_err());
}

#[test]
fn lathe_posts_and_milling_posts_do_not_write_each_others_programs() {
    for name in SHIPPED {
        assert!(bundled(name).encode(&turning_program()).is_err(), "{name}");
    }
    for name in SHIPPED_LATHE {
        assert!(bundled(name).encode(&machining_program()).is_err(), "{name}");
    }
}

#[test]
fn a_machine_that_cannot_turn_or_hold_a_surface_speed_is_refused() {
    use solidcraft_machining::{LatheCaps, Machine};
    let post = bundled("haas-lathe");
    let program = turning_program();
    let mut machine = Machine::new("m", "Mill");
    assert!(matches!(post.encode_for(&program, Some(&machine), &Map::new()), Err(CamError::Unsupported(_))));
    machine.technologies.turning = true;
    assert!(matches!(post.encode_for(&program, Some(&machine), &Map::new()), Err(CamError::Unsupported(_))));
    machine.lathe = LatheCaps { constant_surface_speed: true, ..LatheCaps::default() };
    assert!(post.encode_for(&program, Some(&machine), &Map::new()).is_ok());
    // Constant surface speed without a limit is refused by the post, not written.
    let mut open = program.clone();
    if let Some(op) = open.operations.first_mut() {
        op.lathe = Some(LatheSpindle::css(200.0, None));
    }
    assert!(post.encode(&open).is_err());
}

/// A driven drill on a lathe with a C axis and a Y axis, and the stock Ø40 free from z -45 to 0.
fn driven_setup() -> (Tool, solidcraft_machining::Machine) {
    let mut t = Tool::new(7, ToolKind::Drill, 6.0, 40.0);
    t.driven = true;
    t.spindle_rpm = Some(3000.0);
    t.feed = Some(300.0);
    t.station = Some(7);
    let mut m = solidcraft_machining::Machine::new("l", "Lathe");
    m.technologies.turning = true;
    m.lathe.driven_tools = true;
    m.lathe.c_axis = true;
    m.lathe.y_axis = true;
    (t, m)
}

fn driven_program(plan: &solidcraft_machining::turn_driven::DrivenPlan, tool: &Tool) -> Program {
    Program {
        name: "Driven".into(),
        comment: String::new(),
        work_offset: Some(1),
        stock: None,
        operations: vec![Operation {
            name: "Bohren".into(),
            tool: tool.clone(),
            spindle_rpm: plan.rpm,
            coolant: Coolant::Off,
            path: plan.path.clone(),
            cycles: Vec::new(),
            lathe: Some(LatheSpindle::driven(plan.work)),
            orientation: None,
            measure: None,
        }],
    }
}

fn driven_base<'a>(t: &'a Tool, m: &'a solidcraft_machining::Machine) -> solidcraft_machining::turn_driven::DrivenBase<'a> {
    solidcraft_machining::turn_driven::DrivenBase {
        stock: solidcraft_machining::turn_profile::Rect { r0: 0.0, r1: 20.0, z0: -50.0, z1: 0.0 },
        free_z: Some((-45.0, 0.0)),
        chuck_at_max_z: false,
        tool: t,
        machine: Some(m),
    }
}

#[test]
fn the_lathe_posts_write_driven_face_and_cylinder_work_with_c_and_y_and_it_reads_back() {
    use solidcraft_machining::turn_driven::*;
    let (t, m) = driven_setup();
    let holes = bolt_circle(3, 24.0, 90.0, [0.0, 0.0]).unwrap();
    let face = plan_face_drill(&driven_base(&t, &m), &FaceDrillParams { common: DrivenCommon::default(), holes, depth: 8.0, peck: None, dwell: 0.0 })
        .unwrap();
    let side = plan_lateral_drill(
        &driven_base(&t, &m),
        &LateralDrillParams {
            common: DrivenCommon::default(),
            holes: vec![[-20.0, 0.0], [-20.0, 120.0]],
            depth: 5.0,
            peck: None,
            dwell: 0.0,
            y_offset: 4.0,
        },
    )
    .unwrap();
    for name in SHIPPED_LATHE {
        let post = bundled(name);
        let program = driven_program(&face, &t);
        let text = post.encode(&program).unwrap().text;
        // The order of the live tool, the conversion and its end; the main spindle is stopped first; X is a radius on the face.
        let at = |s: &str| text.lines().position(|l| l == s).unwrap_or_else(|| panic!("no `{s}` in\n{text}"));
        assert!(at("M5") < at("G17") && at("G17") < at(if name == "haas-lathe" { "P3000 M133" } else { "S3000 M133" }), "{name}\n{text}");
        assert!(at("G112") < at("G113") && at("G113") < at("M135"), "{text}");
        assert!(text.lines().any(|l| l.starts_with("G0 X0 Y12") || l.starts_with("G1 X0 Y12") || l.contains("X0 Y12 ")), "{text}");
        let rb = readback(&text, &program, &post.readback_post()).unwrap();
        assert!(rb.within(), "{name}: {rb:?}");
        let bad = text.replace("Y12", "Y11");
        assert_ne!(bad, text);
        assert!(readback(&bad, &program, &post.readback_post()).map_or(true, |r| !r.within()));

        // The cylinder with a Y offset: the plane G19, X the diameter, C in degrees and the Y offset.
        let program = driven_program(&side, &t);
        let text = post.encode(&program).unwrap().text;
        has(&text, "G19");
        // Modal words are not repeated: Y4 stands once at the start, C120 as its own block, Z-20 stays.
        assert!(text.lines().any(|l| l.contains("Y4") && l.contains("C0") && l.contains("Z-20")) && has_line(&text, "C120"), "{name}\n{text}");
        assert!(!text.contains("G112"));
        let rb = readback(&text, &program, &post.readback_post()).unwrap();
        assert!(rb.within(), "{name}: {rb:?}");
        let bad = text.replace("C120", "C121");
        assert!(readback(&bad, &program, &post.readback_post()).map_or(true, |r| !r.within()));
    }
    // The Haas post writes M154/M155 only when told to (they are not in its manual).
    let post = bundled("haas-lathe");
    let program = driven_program(&face, &t);
    let plain = post.encode(&program).unwrap().text;
    assert!(!plain.contains("M154") && !plain.contains("M155"));
    let mut props = Map::new();
    props.insert("cAxisEngage".into(), json!("M154"));
    props.insert("cAxisRelease".into(), json!("M155"));
    let with = post.encode_with(&program, &props).unwrap().text;
    let at = |s: &str| with.lines().position(|l| l == s).unwrap();
    assert!(at("M154") < at("P3000 M133") && at("M135") < at("M155"), "{with}");
    // Inch: lengths scale, the C angle does not.
    let inch = JsPost::load(&bundled_source("haas-lathe").replace("units: \"mm\"", "units: \"inch\"")).unwrap();
    let text = inch.encode(&driven_program(&side, &t)).unwrap().text;
    assert!(has_line(&text, "C120"), "{text}");
    assert!(readback(&text, &driven_program(&side, &t), &inch.readback_post()).unwrap().within());
}

#[test]
fn a_post_without_the_driven_events_refuses_a_driven_operation_and_a_milling_post_the_lathe_work() {
    use solidcraft_machining::turn_driven::*;
    let (t, m) = driven_setup();
    let face = plan_face_drill(
        &driven_base(&t, &m),
        &FaceDrillParams { common: DrivenCommon::default(), holes: vec![[10.0, 0.0]], depth: 5.0, peck: None, dwell: 0.0 },
    )
    .unwrap();
    let program = driven_program(&face, &t);
    let source = bundled_source("haas-lathe").replace("function onDrivenStart(", "function notDrivenStart(");
    let e = JsPost::load(&source).unwrap().encode(&program).unwrap_err().to_string();
    assert!(e.contains("onDrivenStart"), "{e}");
    for name in SHIPPED {
        assert!(bundled(name).encode(&program).is_err(), "{name}");
    }
}

/// The Sinumerik 840D mill post ships beside the others; its comments are `;` or `( )` by dialect,
/// so it has its own list.
const SHIPPED_840D: [&str; 1] = ["sinumerik-840d"];

fn props_of(pairs: &[(&str, Value)]) -> Map<String, Value> {
    pairs.iter().map(|(k, v)| ((*k).to_string(), v.clone())).collect()
}

fn lines_of(text: &str) -> Vec<&str> {
    text.lines().collect()
}

/// A path with cutter radius compensation: left of the line y = 0 from x = 0 to 20, then the end.
fn compensated_program() -> Program {
    use solidcraft_machining::CompMode;
    let at = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    let path = Toolpath {
        moves: vec![
            Move::Rapid { to: at(-5.0, -5.0, 10.0) },
            Move::Rapid { to: at(-5.0, -5.0, 2.0) },
            Move::Feed { to: at(-5.0, -5.0, -1.0), feed: 200.0 },
            Move::Compensate { mode: CompMode::Left, d: 5 },
            Move::Feed { to: at(0.0, 0.0, -1.0), feed: 600.0 },
            Move::Feed { to: at(20.0, 0.0, -1.0), feed: 600.0 },
            Move::Feed { to: at(20.0, 10.0, -1.0), feed: 600.0 },
            Move::Compensate { mode: CompMode::Off, d: 0 },
            Move::Feed { to: at(25.0, 15.0, -1.0), feed: 600.0 },
            Move::Rapid { to: at(25.0, 15.0, 10.0) },
        ],
    };
    Program { comment: String::new(), name: "comp".into(), work_offset: None, stock: None, operations: vec![op("Comp", tool(5, 6.0), false, path)] }
}

#[test]
fn the_840d_post_describes_itself_and_ignores_the_machine_like_the_others() {
    let post = bundled("sinumerik-840d");
    let info = post.info();
    assert_eq!((info.name.as_str(), info.extension.as_str(), info.decimals, info.units), ("Sinumerik 840D", "mpf", 3, Units::Mm));
    assert!(!info.lathe && info.description.contains("NOT checked"));
    for key in ["dialect", "rotaryMode", "rotaryRetract", "cycle800Template", "arcWords", "dMode", "changePoint"] {
        assert!(info.properties.contains_key(key), "{key}");
    }
    // Which rotary axes there are is the machine's to say (`onOrientation`): the post has no axis of its own to set.
    assert!(!info.properties.contains_key("rotaryAxis"));
    // A machine record without rotary axes changes nothing for a three-axis program.
    let program = machining_program();
    let machine = solidcraft_machining::Machine::new("m", "Mill");
    assert_eq!(post.encode(&program).unwrap().text, post.encode_for(&program, Some(&machine), &Map::new()).unwrap().text);
    // It writes no turning, and a lathe post no milling of it.
    for name in SHIPPED_840D {
        assert!(bundled(name).encode(&turning_program()).is_err(), "{name}");
    }
}

#[test]
fn the_840d_siemens_dialect_writes_header_tool_change_arcs_and_end() {
    let post = bundled("sinumerik-840d");
    let text = text_of(&post, &machining_program());
    assert!(text.is_ascii(), "{text}");
    let l = lines_of(&text);
    assert_eq!(l[0], "; Plate rev 2", "{text}");
    let g17 = l.iter().position(|x| *x == "G17 G90 G71 G94 G40").unwrap_or_else(|| panic!("{text}"));
    assert_eq!(&l[g17 + 1..g17 + 4], ["G55", "; raw part unknown: no WORKPIECE", "; Contour: T1 D6 flat end mill"], "{text}");
    // Stop, tool offset cancelled (D0), machine zero in Z, then T M6 and the edge D1, speed, coolant on.
    assert_eq!(&l[g17 + 4..g17 + 10], ["M5", "D0", "G53 G0 Z0", "T1 M6", "D1", "S12000 M3"], "{text}");
    assert_eq!(l[g17 + 10], "M8");
    let pocket = l.iter().position(|x| x.starts_with("; Pocket")).unwrap();
    assert_eq!(&l[pocket + 1..pocket + 8], ["M9", "M5", "D0", "G53 G0 Z0", "T2 M6", "D1", "S12000 M3"], "{text}");
    assert_eq!(&l[l.len() - 4..], ["M5", "D0", "G53 G0 Z0", "M30"], "{text}");
    assert!(!text.contains("D2"), "the edge is D1, not the tool number\n{text}");
    assert!(!text.contains("G291") && !text.contains("G43") && !text.contains('('), "{text}");
    // Arcs: incremental I and J from the start. Quarter circle (10,0) to (0,10) about (0,0): I-10 J0,
    // counter-clockwise; then (0,10) to (10,20) about (0,20): I0 J10, clockwise.
    let arcs = text_of(&post, &arc_program());
    assert!(arcs.contains("G3 X0 Y10 I-10 J0 F600") && arcs.contains("G2 X10 Y20 I0 J10"), "{arcs}");
    // Never a diagonal rapid: the rapid to (10, 0, 2) from height 10 goes across, then down; the last goes up alone.
    assert!(arcs.contains("G0 X0 Y0\nZ10\nX10\nZ2\n"), "{arcs}");
    assert!(arcs.contains("\nG0 Z10\nM5"), "{arcs}");
}

#[test]
fn the_840d_iso_dialect_writes_its_own_header_tool_call_and_comments() {
    let post = bundled("sinumerik-840d");
    let props = props_of(&[("dialect", json!("iso"))]);
    let text = post.encode_with(&machining_program(), &props).unwrap().text;
    let l = lines_of(&text);
    assert_eq!(l[0], "(Plate rev 2)", "{text}");
    let g291 = l.iter().position(|x| *x == "G291").unwrap_or_else(|| panic!("{text}"));
    assert_eq!(&l[g291 + 1..g291 + 3], ["G17 G21 G40 G49 G80 G90 G94", "G55"], "{text}");
    assert!(l.contains(&"T1 M6") && l.contains(&"G43 H1") && !l.contains(&"D1"), "{text}");
    // The length offset is cancelled (G49) before the retract; D0 is the Siemens dialect's way.
    assert_eq!(&l[l.len() - 4..], ["G49", "G53 G0 Z0", "G290", "M30"], "{text}");
    assert!(!text.contains("D0"), "{text}");
    assert!(!text.contains(';') && !text.contains("G71"), "{text}");
    let off = props_of(&[("dialect", json!("iso")), ("isoMode", json!(false)), ("toolLengthComp", json!(false))]);
    let plain = post.encode_with(&machining_program(), &off).unwrap().text;
    assert!(!plain.contains("G291") && !plain.contains("G290") && !plain.contains("G43"), "{plain}");
    // The offset cancel is a property: off writes neither D0 nor the extra G49.
    let keep = post.encode_with(&arc_program(), &props_of(&[("cancelToolOffset", json!(false))])).unwrap().text;
    assert!(!has_line(&keep, "D0") && has_line(&keep, "G53 G0 Z0"), "{keep}");
    let cancel = post.encode_with(&arc_program(), &Map::new()).unwrap().text;
    assert_eq!(cancel.lines().filter(|x| *x == "D0").count(), 2, "{cancel}");
    // SUPA is accepted as the machine code (the host's read-back cannot read it).
    let supa = post.encode_with(&arc_program(), &props_of(&[("machineCode", json!("SUPA"))])).unwrap().text;
    assert!(has_line(&supa, "SUPA G0 Z0"), "{supa}");
}

/// Work offsets 1 to 4 are G54 to G57; the 5th and 6th are G505 and G506 in the Siemens dialect
/// (G58 and G59 are shifts there), and the read-back accepts those codes.
#[test]
fn the_840d_writes_work_offsets_five_and_six_as_g505_and_g506() {
    let post = bundled("sinumerik-840d");
    let iso = props_of(&[("dialect", json!("iso"))]);
    for (n, siemens, iso_code) in [(1, "G54", "G54"), (4, "G57", "G57"), (5, "G505", "G58"), (6, "G506", "G59")] {
        let mut program = arc_program();
        program.work_offset = Some(n);
        let text = text_of(&post, &program);
        assert!(has_line(&text, siemens) && !text.contains("G58") && !text.contains("G59"), "{n}\n{text}");
        assert!(readback(&text, &program, &post.readback_post()).unwrap().within(), "{n}\n{text}");
        assert!(has_line(&post.encode_with(&program, &iso).unwrap().text, iso_code), "{n}");
    }
}

#[test]
fn the_840d_reads_back_within_tolerance_in_both_dialects_and_with_every_readable_variant() {
    use solidcraft_machining::CycleKind;
    let mut drill_tool = Tool::new(3, ToolKind::Drill, 5.0, 40.0);
    drill_tool.tip_angle = Some(118.0);
    let mut tap = Tool::new(4, ToolKind::Tap, 6.0, 20.0);
    tap.pitch = Some(1.0);
    let mut programs = vec![machining_program(), arc_program(), compensated_program()];
    for kind in [CycleKind::Drill, CycleKind::Dwell, CycleKind::Peck, CycleKind::ChipBreak, CycleKind::Bore, CycleKind::Tap] {
        let tool = if kind == CycleKind::Tap { tap.clone() } else { drill_tool.clone() };
        programs.push(drilling_program_as(kind, tool, true));
    }
    let variants = [
        props_of(&[]),
        props_of(&[("dialect", json!("iso"))]),
        props_of(&[("lineNumberStep", json!(10))]),
        props_of(&[("dialect", json!("iso")), ("lineNumberStep", json!(5)), ("changePoint", json!("zy"))]),
        props_of(&[("safeRapids", json!(false)), ("changePoint", json!("none"))]),
        props_of(&[("dwellWord", json!("X")), ("machineCode", json!("G153"))]),
    ];
    let post = bundled("sinumerik-840d");
    for program in &programs {
        for variant in &variants {
            // Tapping needs the opt-in; a compensated program reads back only with D = tool number.
            let mut props = variant.clone();
            props.insert("tapWithoutSync".into(), json!(true));
            if program.name == "comp" {
                props.insert("dMode".into(), json!("tool"));
            }
            let props = &props;
            let text = post.encode_with(program, props).unwrap().text;
            let rb = readback(&text, program, &post.readback_post_with(props)).unwrap_or_else(|e| panic!("{props:?}: {e}\n{text}"));
            assert!(rb.within(), "{props:?}: {rb:?}\n{text}");
            assert!((rb.cut_length - rb.planned_cut_length).abs() < 0.1, "{props:?}: {rb:?}");
            assert!(rb.max_deviation < 0.01, "{props:?}: {rb:?}");
        }
    }
}

#[test]
fn the_840d_writes_compensation_dwell_and_tapping_as_asked() {
    use solidcraft_machining::CycleKind;
    let post = bundled("sinumerik-840d");
    // The default edge is D1, also in G41/G42 (tool 5 here, not D5).
    let comp = text_of(&post, &compensated_program());
    assert!(has_line(&comp, "G41 D1") && has_line(&comp, "G40") && !comp.contains("D5"), "{comp}");
    // The read-back holds D to what the post writes (`dMode: one`: D1 for every tool), so tool 5 with D1 is no deviation; D5 against it is.
    let cp = compensated_program();
    assert!(readback(&comp, &cp, &post.readback_post()).unwrap().within(), "{comp}");
    let wrong = comp.replace("G41 D1", "G41 D5");
    assert!(!readback(&wrong, &cp, &post.readback_post()).unwrap().within(), "{wrong}");
    let tool_d = props_of(&[("dMode", json!("tool"))]);
    let by_tool = post.encode_with(&cp, &tool_d).unwrap().text;
    assert!(has_line(&by_tool, "G41 D5") && has_line(&by_tool, "D5"), "{by_tool}");
    assert!(readback(&by_tool, &cp, &post.readback_post_with(&tool_d)).unwrap().within(), "{by_tool}");
    let right = compensated_program().operations[0]
        .path
        .moves
        .iter()
        .map(|m| match m {
            Move::Compensate { mode: solidcraft_machining::CompMode::Left, d } => {
                Move::Compensate { mode: solidcraft_machining::CompMode::Right, d: *d }
            }
            other => *other,
        })
        .collect();
    let mut flipped = compensated_program();
    flipped.operations[0].path = Toolpath { moves: right };
    assert!(has_line(&text_of(&post, &flipped), "G42 D1"));
    // A dwell: F seconds in the Siemens dialect, X in the ISO dialect.
    let mut drill_tool = Tool::new(3, ToolKind::Drill, 5.0, 40.0);
    drill_tool.tip_angle = Some(118.0);
    let dwell = drilling_program_as(CycleKind::Dwell, drill_tool, true);
    assert!(has_line(&text_of(&post, &dwell), "G4 F0.5"));
    assert!(has_line(&post.encode_with(&dwell, &props_of(&[("dialect", json!("iso"))])).unwrap().text, "G4 X0.5"));
    // No canned cycle in any form: every hole is single moves; a tap reverses the spindle by M4/M3.
    let mut tap = Tool::new(4, ToolKind::Tap, 6.0, 20.0);
    tap.pitch = Some(1.0);
    // Tapping is refused unless the single moves are accepted on purpose (no synchronisation).
    let tap_program = drilling_program_as(CycleKind::Tap, tap, true);
    let refused = post.encode(&tap_program).unwrap_err().to_string();
    assert!(refused.contains("G331") && refused.contains("tapWithoutSync"), "{refused}");
    let tapped = post.encode_with(&tap_program, &props_of(&[("tapWithoutSync", json!(true))])).unwrap().text;
    assert!(
        !tapped.split_whitespace().any(|w| ["G81", "G82", "G83", "G84", "G85", "G73", "G98", "G99"].contains(&w) || w.starts_with("CYCLE8")),
        "{tapped}"
    );
    let words = |w: &str| tapped.split_whitespace().filter(|x| *x == w).count();
    assert_eq!((words("M4"), words("M3")), (3, 4), "{tapped}");
}

#[test]
fn the_840d_coolant_has_a_code_or_a_comment_never_a_wrong_code() {
    let post = bundled("sinumerik-840d");
    let text = |c: Coolant, props: &Map<String, Value>| post.encode_with(&cooled(c), props).unwrap().text;
    let water = text(Coolant::Water, &Map::new());
    assert!(has_line(&water, "M8") && has_line(&water, "M9"), "{water}");
    for c in [Coolant::WaterThrough, Coolant::Air, Coolant::AirThrough, Coolant::HighPressure, Coolant::HighPressureThrough] {
        let t = text(c, &Map::new());
        assert!(!has_line(&t, "M8") && t.contains("; coolant "), "{c:?}\n{t}");
    }
    let set = props_of(&[("coolantThroughOn", json!("M26")), ("coolantAirOn", json!("M7"))]);
    assert!(has_line(&text(Coolant::WaterThrough, &set), "M26") && has_line(&text(Coolant::Air, &set), "M7"));
    // Each kind has its own off code: through-spindle water ends with M27, air with M10, not with M9.
    let own = props_of(&[
        ("coolantThroughOn", json!("M26")),
        ("coolantThroughOff", json!("M27")),
        ("coolantAirOn", json!("M7")),
        ("coolantAirOff", json!("M10")),
    ]);
    let through = text(Coolant::WaterThrough, &own);
    assert!(has_line(&through, "M26") && has_line(&through, "M27") && !has_line(&through, "M9"), "{through}");
    let air = text(Coolant::Air, &own);
    assert!(has_line(&air, "M7") && has_line(&air, "M10") && !has_line(&air, "M9"), "{air}");
    assert!(post.encode_with(&cooled(Coolant::Water), &props_of(&[("coolantOn", json!("M8; rm"))])).is_err());
    assert!(post.encode_with(&cooled(Coolant::Water), &props_of(&[("coolantThroughOff", json!("M9 G1"))])).is_err());
}

#[test]
fn the_840d_numbers_its_lines_and_chooses_arc_words_and_tool_names() {
    let post = bundled("sinumerik-840d");
    let numbered = post.encode_with(&arc_program(), &props_of(&[("lineNumberStep", json!(10))])).unwrap().text;
    let blocks: Vec<&str> = numbered.lines().filter(|x| !x.starts_with(';')).collect();
    for (i, b) in blocks.iter().enumerate() {
        assert!(b.starts_with(&format!("N{} ", (i + 1) * 10)), "{i}: {b}\n{numbered}");
    }
    // CR: the radius of the quarter circle is 10, of the three-quarter one -10.
    let cr = post.encode_with(&arc_program(), &props_of(&[("arcWords", json!("cr"))])).unwrap().text;
    assert!(has_line(&cr, "G3 X0 Y10 CR=10 F600") && has_line(&cr, "G2 X10 Y20 CR=-10"), "{cr}");
    // A tool name: upper case, letters and digits, from the tool's description.
    let mut program = arc_program();
    program.operations[0].tool.description = "Schaft-Fraeser 6mm".into();
    let named = post.encode_with(&program, &props_of(&[("toolFormat", json!("name"))])).unwrap().text;
    assert!(has_line(&named, "T=\"SCHAFT_FRAESER_6MM\" M6"), "{named}");
    // What the dialect does not have, or a value that is not one, is refused.
    for (k, v) in [
        ("dialect", json!("fanuc")),
        ("arcWords", json!("polar")),
        ("lineNumberStep", json!(-1)),
        ("changePoint", json!("home")),
        ("rotaryAxis", json!("C")),
        ("rotaryMode", json!("magic")),
        ("dMode", json!("two")),
        ("cycle800Template", json!("CYCLE800({x})")),
        ("cycle800Template", json!("G1 X1")),
    ] {
        assert!(post.encode_with(&arc_program(), &props_of(&[(k, v.clone())])).is_err(), "{k}={v}");
    }
    assert!(post.encode_with(&arc_program(), &props_of(&[("dialect", json!("iso")), ("arcWords", json!("cr"))])).is_err());
    assert!(post.encode_with(&program, &props_of(&[("dialect", json!("iso")), ("toolFormat", json!("name"))])).is_err());
}

/// The post writes a tilt from the host's `onOrientation(o, op)`; the axis names come from `o`, none is
/// assumed. The host's call is imitated by one put into the script after the tool change.
const TILT_A: &str =
    "onOrientation({ changes: [{ axis: \"A\", degrees: 90 }], axes: [{ axis: \"A\", degrees: 90 }], toolAxis: { x: 0, y: -1, z: 0 } });";

#[test]
fn the_840d_writes_a_tilt_by_the_axis_names_it_is_given_in_its_three_modes() {
    let source = bundled_source("sinumerik-840d").replace("function onSpindle(rpm) {", &format!("function onSpindle(rpm) {{\n  {TILT_A}"));
    let post = JsPost::load(&source).unwrap();
    let program = arc_program();
    let at = |pairs: &[(&str, Value)]| post.encode_with(&program, &props_of(pairs)).unwrap().text;
    let a = at(&[]);
    // The tool clears first (D0, G53 Z0), then the axis turns, then the edge is selected again; at the
    // end Z goes first, then the axis back to 0.
    assert!(a.contains("T1 M6\nD1\nD0\nG53 G0 Z0\nG0 A90\nD1\nS12000 M3"), "{a}");
    assert!(a.trim_end().ends_with("D0\nG53 G0 Z0\nG0 A0\nM30"), "{a}");
    // Another machine, other names: B, or two axes at once; the post knows no default.
    let b = bundled_source("sinumerik-840d").replace("function onSpindle(rpm) {", "function onSpindle(rpm) {\n  onOrientation({ changes: [{ axis: \"B\", degrees: -30 }, { axis: \"C\", degrees: 45.5 }], axes: [{ axis: \"B\", degrees: -30 }, { axis: \"C\", degrees: 45.5 }] });");
    let two = JsPost::load(&b).unwrap().encode(&program).unwrap().text;
    assert!(has_line(&two, "G0 B-30 C45.5") && has_line(&two, "G0 B0 C0"), "{two}");
    assert!(!post.info().properties.contains_key("rotaryAxis"));
    // No retract on request.
    assert!(!at(&[("rotaryRetract", json!("none"))]).contains("D0\nG53 G0 Z0\nG0 A90"));
    // CYCLE800: the angles of the named axes (A in the first slot, B in the second); back to 0 at the end.
    let cycle = at(&[("rotaryMode", json!("cycle800"))]);
    assert!(has_line(&cycle, "CYCLE800(1,\"TABLE\",100000,57,0,0,0,90,0,0,0,0,0,-1,100,1)"), "{cycle}");
    assert!(cycle.contains("CYCLE800(1,\"TABLE\",100000,57,0,0,0,0,0,0,0,0,0,-1,100,1)"), "back to zero at the end\n{cycle}");
    // An axis the CYCLE800 line has no place for is refused, never written as a tilt of 0: C is not in the
    // default template, U in none. With {c} in the template C is written; an axis at 0 does not matter.
    let named = |axis: &str, degrees: f64, pairs: &[(&str, Value)]| {
        let call = format!(
            "onOrientation({{ changes: [{{ axis: \"{axis}\", degrees: {degrees} }}], axes: [{{ axis: \"{axis}\", degrees: {degrees} }}] }});"
        );
        let source = bundled_source("sinumerik-840d").replace("function onSpindle(rpm) {", &format!("function onSpindle(rpm) {{\n  {call}"));
        let mut props = props_of(&[("rotaryMode", json!("cycle800"))]);
        props.extend(props_of(pairs));
        JsPost::load(&source).unwrap().encode_with(&program, &props).map(|c| c.text)
    };
    for axis in ["C", "U"] {
        let e = named(axis, 45.0, &[]).unwrap_err().to_string();
        assert!(e.contains(&format!("no place for axis {axis}")), "{e}");
        assert!(named(axis, 0.0, &[]).is_ok(), "{axis}");
    }
    let with_c = named("C", 45.0, &[("cycle800Template", json!("CYCLE800({a},{b},{c})"))]).unwrap();
    assert!(has_line(&with_c, "CYCLE800(0,0,45)"), "{with_c}");
    // traori: on once, the tool direction from the host (0, -1, 0), then upright again and off at the end.
    let t = at(&[("rotaryMode", json!("traori"))]);
    assert!(has_line(&t, "TRAORI(1)") && has_line(&t, "A3=0 B3=-1 C3=0") && has_line(&t, "A3=0 B3=0 C3=1") && has_line(&t, "TRAFOOF"), "{t}");
    assert_eq!(t.lines().filter(|x| *x == "TRAORI(1)").count(), 1, "{t}");
    // Bad calls are errors, not guesses.
    let bad = JsPost::load(
        &bundled_source("sinumerik-840d")
            .replace("function onSpindle(rpm) {", "function onSpindle(rpm) {\n  onOrientation({ changes: [{ axis: \"A\" }] });"),
    )
    .unwrap();
    assert!(bad.encode(&program).is_err());
    // Without a tilt nothing of it is written.
    let plain = text_of(&bundled("sinumerik-840d"), &program);
    assert!(!plain.contains("A90") && !plain.contains("CYCLE800") && !plain.contains("TRAORI") && !plain.contains("A0"), "{plain}");
}

/// Wrong posts must not pass the read-back: each change of the source below is a plausible slip.
#[test]
fn a_840d_post_with_a_slip_fails_the_readback() {
    let program = machining_program();
    let good = bundled_source("sinumerik-840d");
    let slips = [
        ("arcs the wrong way", "motion.format(m.ccw ? 3 : 2)", "motion.format(m.ccw ? 2 : 3)"),
        ("arc centre sign", "\"I\" + fmt(m.i)", "\"I\" + fmt(-m.i)"),
        ("arc centre J shifted by 2 mm", "\"J\" + fmt(m.j)", "\"J\" + fmt(m.j + 2)"),
        (
            "arc centre measured from the end",
            "centre = [\"I\" + fmt(m.i), \"J\" + fmt(m.j)];",
            "centre = [\"I\" + fmt(m.cx - m.x), \"J\" + fmt(m.cy - m.y)];",
        ),
        ("Z lost in a linear move", "moveAxes(1, m, true, true, m.feed);", "moveAxes(1, m, true, false, m.feed);"),
        (
            "incremental coordinates injected",
            "blk(!iso && wo >= 5 ? \"G50\" + wo : \"G\" + (53 + wo));",
            "blk(!iso && wo >= 5 ? \"G50\" + wo : \"G\" + (53 + wo));\n  blk(\"G91\");",
        ),
    ];
    let post = JsPost::load(&good).unwrap();
    let rb = readback(&post.encode(&program).unwrap().text, &program, &post.readback_post()).unwrap();
    assert!(rb.within(), "{rb:?}");
    for (what, from, to) in slips {
        assert!(good.contains(from), "{what}: the anchor is gone");
        let bad = JsPost::load(&good.replace(from, to)).unwrap();
        let ok = bad.encode(&program).ok().and_then(|c| readback(&c.text, &program, &bad.readback_post()).ok()).is_some_and(|r| r.within());
        assert!(!ok, "{what} was not caught");
    }
    // A wrong feed is no geometry error: `within` does not see it, the written time does. In the arc
    // program the arcs are 15.708 + 47.124 = 62.832 mm at 600 and the 3 mm plunge at 200 mm/min:
    // 0.10472 + 0.015 = 0.11972 min planned. With the arcs at 900 it is 0.06981 + 0.015 = 0.08481 min.
    let arcs = arc_program();
    let minutes = |source: &str| {
        let p = JsPost::load(source).unwrap();
        let rb = readback(&p.encode(&arcs).unwrap().text, &arcs, &p.readback_post()).unwrap();
        (rb.cut_minutes, rb.planned_cut_minutes)
    };
    let (written, planned) = minutes(&good);
    assert!((planned - 0.11972).abs() < 1e-4 && (written - planned).abs() < 1e-3, "{written} {planned}");
    let (written, planned) = minutes(&good.replace("feed.format(m.feed), mark]));", "feed.format(m.feed * 1.5), mark]));"));
    assert!((written - 0.08481).abs() < 1e-3 && (written - planned).abs() > 0.03, "{written} {planned}");
    // A wrong work offset is no geometry either (the read-back does not know the zero): it is the
    // written text that is held against the setup's offset. A slip by one writes G56 for the setup's G55.
    let shifted = JsPost::load(&good.replace("\"G\" + (53 + wo)", "\"G\" + (54 + wo)")).unwrap();
    let text = shifted.encode(&program).unwrap().text;
    assert!(!text.lines().any(|x| x == "G55") && text.lines().any(|x| x == "G56"), "{text}");
    let right = post.encode(&program).unwrap().text;
    assert!(right.lines().any(|x| x == "G55") && !right.lines().any(|x| x == "G56"), "{right}");
    // The compensation: a G41 written as G42 is a different path in the controller, and is caught.
    // With D = tool number so that the read-back's D comparison cannot be the reason.
    let comp = compensated_program();
    let tool_d = props_of(&[("dMode", json!("tool"))]);
    let honest = post.encode_with(&comp, &tool_d).unwrap().text;
    assert!(readback(&honest, &comp, &post.readback_post_with(&tool_d)).unwrap().within(), "{honest}");
    let swapped = JsPost::load(&good.replace("c.mode === \"left\" ? \"G41\" : \"G42\"", "c.mode === \"left\" ? \"G42\" : \"G41\"")).unwrap();
    let text = swapped.encode_with(&comp, &tool_d).unwrap().text;
    assert!(!readback(&text, &comp, &swapped.readback_post_with(&tool_d)).unwrap().within(), "{text}");
}

/// A flat operation, a tilted one (an A table at -90 degrees) and a flat one again.
fn tilted_program() -> Program {
    use solidcraft_machining::{AxisDirection, Orientation, RotaryAxis, RotaryKind};
    let axis = RotaryAxis {
        name: "A".into(),
        direction: AxisDirection::X,
        kind: RotaryKind::Table,
        endless: false,
        min: -120.0,
        max: 120.0,
        offset: [0.0; 3],
    };
    let tilt = Orientation::build(&[axis], &[-90.0], None).unwrap();
    let side = |name: &str, z: f64, orientation: Option<Orientation>| {
        let path = Toolpath {
            moves: vec![
                Move::Rapid { to: Vec3::new(5.0, 6.0, 10.0) },
                Move::Feed { to: Vec3::new(5.0, 6.0, z), feed: 300.0 },
                Move::Feed { to: Vec3::new(25.0, 6.0, z), feed: 300.0 },
                Move::Rapid { to: Vec3::new(25.0, 6.0, 10.0) },
            ],
        };
        Operation { orientation, ..op(name, tool(1, 6.0), false, path) }
    };
    Program {
        comment: String::new(),
        name: "tilt".into(),
        work_offset: None,
        stock: None,
        operations: vec![side("flat", -1.0, None), side("side", -2.0, Some(tilt)), side("flat again", -3.0, None)],
    }
}

/// A machine with an A table, the way a post sees it.
fn a_table_machine() -> solidcraft_machining::Machine {
    use solidcraft_machining::{AxisDirection, RotaryAxis, RotaryCaps, RotaryKind};
    let mut machine = solidcraft_machining::Machine::new("mini", "Minimill");
    machine.rotary = RotaryCaps {
        positioned: true,
        fourth: true,
        simultaneous: false,
        tcp: false,
        polar: false,
        axes: vec![RotaryAxis {
            name: "A".into(),
            direction: AxisDirection::X,
            kind: RotaryKind::Table,
            endless: false,
            min: -120.0,
            max: 120.0,
            offset: [0.0; 3],
        }],
    };
    machine
}

/// `onOrientation` is called before the moves of a tilted operation and again when it goes back to 0, with the
/// derived frame; a post without it refuses the program, and so does a machine without rotary axes.
#[test]
fn a_tilted_operation_calls_on_orientation_and_a_post_without_it_refuses() {
    let program = tilted_program();
    let post = load(
        r#"
        function onOrientation(o, op) {
          block("(TILT", op.name, o.reset ? "reset" : "set", ")");
          o.changes.forEach(function (c) { block("A", c.axis, fmt(c.degrees), c.direction, c.kind); });
          if (!o.reset) { block("(AXIS", String(Math.round(o.toolAxis.x)), String(Math.round(o.toolAxis.y)), String(Math.round(o.toolAxis.z)), ")"); }
          if (!o.reset) { block("(OUT", o.output, ")"); }
        }"#,
    );
    let text = post.encode_for(&program, Some(&a_table_machine()), &Map::new()).unwrap().text;
    let lines: Vec<&str> = text.lines().collect();
    let at = |needle: &str| lines.iter().position(|l| l.contains(needle)).unwrap_or_else(|| panic!("no `{needle}` in\n{text}"));
    // A=-90 about +X: the tool axis is +Y (derived in kinematics.rs).
    assert!(lines[at("(AXIS")].contains("0 1 0"), "{text}");
    assert!(lines[at("(OUT")].contains("cartesian"), "the output kind reaches the post: {text}");
    assert!(at("(TILT side set") < at("(AXIS") && at("(AXIS") < at("(TILT flat again reset"), "{text}");
    assert_eq!(lines.iter().filter(|l| l.starts_with("(TILT")).count(), 2, "an untilted first operation calls nothing\n{text}");
    assert!(lines[at("(TILT flat again")..].iter().any(|l| l.starts_with("A A") && l.contains("table")), "{text}");

    let e = load("").encode(&program).unwrap_err().to_string();
    assert!(e.contains("onOrientation"), "{e}");
    let e = post.encode_for(&program, Some(&solidcraft_machining::Machine::new("flat", "Flat")), &Map::new()).unwrap_err().to_string();
    assert!(e.contains("rotary"), "{e}");
}

/// The shipped LinuxCNC and Haas posts write the angle as an axis word with a retract first, and the read-back
/// accepts it, rejects a changed angle, and rejects a missing one.
#[test]
fn the_shipped_posts_write_the_angle_and_the_readback_checks_it() {
    let program = tilted_program();
    for name in ["linuxcnc", "haas"] {
        let post = bundled(name);
        let text = post.encode_for(&program, Some(&a_table_machine()), &Map::new()).unwrap().text;
        let lines: Vec<&str> = text.lines().collect();
        let set = lines.iter().position(|l| l.contains("A-90")).unwrap_or_else(|| panic!("{name}: no A-90 in\n{text}"));
        assert!(lines[..set].iter().rev().take(3).any(|l| l.contains("G53")), "{name}: retract before turning\n{text}");
        assert!(lines[set..].iter().any(|l| l.contains('A') && l.contains("G0") && !l.contains("-90")), "{name}: back to 0\n{text}");
        let rb = readback(&text, &program, &post.readback_post()).unwrap();
        assert!(rb.within(), "{name}: {rb:?}");
        let wrong = text.lines().map(|l| if l.starts_with("G0") { l.replace("A-90", "A-80") } else { l.to_string() }).collect::<Vec<_>>().join("\n");
        assert!(!readback(&wrong, &program, &post.readback_post()).unwrap().within(), "{name}: a changed angle must not pass");
        let missing = text.lines().filter(|l| !(l.starts_with("G0") && l.contains("A-90"))).collect::<Vec<_>>().join("\n");
        assert!(!readback(&missing, &program, &post.readback_post()).unwrap().within(), "{name}: a missing angle must not pass");
        // An untilted program is written as before.
        let mut flat = tilted_program();
        flat.operations.retain(|o| o.orientation.is_none());
        assert!(!post.encode(&flat).unwrap().text.contains("A-90"), "{name}");
    }
}

// ---- rotary axes at the program end and TCP in the shipped LinuxCNC and Haas posts ----

/// A flat operation and then a tilted one (A = -90) that is the LAST: the host does not turn the axis back
/// after it, the post must.
fn tilted_end_program() -> Program {
    let mut p = tilted_program();
    p.operations.truncate(2);
    p
}

/// The A table of `a_table_machine` that also lists TCP.
fn tcp_machine() -> solidcraft_machining::Machine {
    let mut m = a_table_machine();
    m.rotary.tcp = true;
    m
}

/// What the text does to the axes, line by line: the words of `letter` as `(line, value)`, comments left out.
/// The check is on the axis' value over the text, never on a comment.
fn axis_trace(text: &str, letter: char) -> Vec<(usize, f64)> {
    let mut out = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let code = line.split(['(', ';']).next().unwrap_or("");
        for word in code.split_whitespace() {
            if let Some(rest) = word.strip_prefix(letter)
                && let Ok(v) = rest.parse::<f64>()
            {
                out.push((n, v));
            }
        }
    }
    out
}

/// The line numbers of the cutting moves: a code line with a feed word and an axis word.
fn cut_lines(text: &str) -> Vec<usize> {
    text.lines()
        .enumerate()
        .filter(|(_, l)| {
            let code = l.split(['(', ';']).next().unwrap_or("");
            let words: Vec<&str> = code.split_whitespace().collect();
            words.iter().any(|w| w.starts_with('F')) && words.iter().any(|w| w.starts_with(['X', 'Y', 'Z']))
        })
        .map(|(n, _)| n)
        .collect()
}

/// The line numbers of the code lines that start with `prefix` (as a word of their own, after the comment is cut).
fn code_lines(text: &str, prefix: &str) -> Vec<usize> {
    text.lines()
        .enumerate()
        .filter(|(_, l)| l.split(['(', ';']).next().unwrap_or("").split_whitespace().any(|w| w == prefix))
        .map(|(n, _)| n)
        .collect()
}

fn tcp_on() -> Map<String, Value> {
    props_of(&[("tcp", json!(true))])
}

/// After the last (tilted) operation LinuxCNC and Haas turn A back to 0, with Z cleared first; the axis' value is
/// 0 at the end of the text, and the turn comes after the last cut and after the Z retract.
#[test]
fn linuxcnc_and_haas_turn_the_tilted_axis_back_at_the_program_end() {
    let program = tilted_end_program();
    for name in ["linuxcnc", "haas"] {
        let post = bundled(name);
        let text = post.encode_for(&program, Some(&a_table_machine()), &Map::new()).unwrap().text;
        let a = axis_trace(&text, 'A');
        assert_eq!(a.first().map(|x| x.1), Some(-90.0), "{name}: the operation is tilted by the program's angle\n{text}");
        assert_eq!(a.last().map(|x| x.1), Some(0.0), "{name}: A is back at 0 when the program ends\n{text}");
        assert_eq!(a.len(), 2, "{name}: one turn in, one turn back\n{text}");
        let last_cut = *cut_lines(&text).last().unwrap();
        let back = a.last().unwrap().0;
        assert!(back > last_cut, "{name}: the turn back comes after the last cut\n{text}");
        let retract = code_lines(&text, "G53").into_iter().filter(|n| text.lines().nth(*n).unwrap().contains('Z')).collect::<Vec<_>>();
        assert!(retract.iter().any(|n| *n > last_cut && *n < back), "{name}: Z is cleared between the last cut and the turn back\n{text}");
        assert!(code_lines(&text, "M30")[0] > back, "{name}: M30 is last\n{text}");
        // Without a TCP option nothing of TCP is written.
        for code in ["G234", "G43.4", "G49"] {
            assert!(code_lines(&text.replacen("G49", "", 1), code).is_empty(), "{name}: {code} without the option\n{text}");
        }
        let rb = readback(&text, &program, &post.readback_post()).unwrap();
        assert!(rb.within(), "{name}: {rb:?}");
        // Also with `endMove` none, and with the Z retract switched off the turn back still comes after the cut.
        for end in ["none", "g53z"] {
            let t = post.encode_for(&program, Some(&a_table_machine()), &props_of(&[("endMove", json!(end))])).unwrap().text;
            assert_eq!(axis_trace(&t, 'A').last().map(|x| x.1), Some(0.0), "{name} endMove {end}\n{t}");
        }
        // A program that ends upright (the host reset it) writes the turn back once, not twice.
        let flat_end = tilted_program();
        let t = post.encode_for(&flat_end, Some(&a_table_machine()), &Map::new()).unwrap().text;
        assert_eq!(axis_trace(&t, 'A').iter().map(|x| x.1).collect::<Vec<_>>(), vec![-90.0, 0.0], "{name}\n{t}");
        // A program without any tilt writes no axis word at all.
        let mut flat = tilted_program();
        flat.operations.retain(|o| o.orientation.is_none());
        assert!(axis_trace(&post.encode(&flat).unwrap().text, 'A').is_empty(), "{name}");
    }
}

/// Mutations: a wrong angle, a missing turn back and a turn back before the cut are all seen, by the read-back
/// where it can and otherwise by what the text does to the axis.
#[test]
fn a_slip_in_the_angle_or_the_turn_back_is_seen_in_the_axis_values() {
    let program = tilted_end_program();
    for name in ["linuxcnc", "haas"] {
        let good = bundled_source(name);
        let run = |source: &str| {
            let post = JsPost::load(source).unwrap();
            let text = post.encode_for(&program, Some(&a_table_machine()), &Map::new()).unwrap().text;
            let rb = readback(&text, &program, &post.readback_post()).unwrap();
            (text, rb)
        };
        let (text, rb) = run(&good);
        assert!(rb.within() && axis_trace(&text, 'A').last().map(|x| x.1) == Some(0.0), "{name}");
        let anchor = "return a.axis + fmt(a.degrees,";
        assert!(good.contains(anchor), "{name}: anchor");
        // The angle changed by 10 per cent, and with the sign turned: the read-back refuses both.
        for (what, to) in
            [("angle 10 per cent too large", "return a.axis + fmt(a.degrees * 1.1,"), ("angle sign turned", "return a.axis + fmt(-a.degrees,")]
        {
            let (text, rb) = run(&good.replace(anchor, to));
            assert!(!rb.within(), "{name}: {what} passed the read-back\n{text}");
            assert_ne!(axis_trace(&text, 'A').first().map(|x| x.1), Some(-90.0), "{name}: {what}");
        }
        // The turn back left out: the read-back has no operation after it to check, the axis trace sees it.
        let missing = good.replace("if (open.length > 0) turnAxes(", "if (false) turnAxes(");
        assert_ne!(missing, good, "{name}: anchor");
        let (text, _) = run(&missing);
        assert_eq!(axis_trace(&text, 'A').last().map(|x| x.1), Some(-90.0), "{name}: the mutant leaves A tilted\n{text}");
        // The Z retract before the turn back left out (the tool would sweep through the part): the axis words
        // are right, only the order of the axes' values over the text shows it.
        let cleared = |text: &str| {
            let last_cut = *cut_lines(text).last().unwrap();
            let back = axis_trace(text, 'A').last().unwrap().0;
            code_lines(text, "G53").into_iter().any(|n| text.lines().nth(n).unwrap().contains('Z') && n > last_cut && n < back)
        };
        assert!(cleared(&run(&good).0), "{name}");
        let no_retract =
            good.replace("block(\"G53\", \"G0\", \"Z0\");\n  if (open.length", "if (false) block(\"G53\", \"G0\", \"Z0\");\n  if (open.length");
        assert_ne!(no_retract, good, "{name}: anchor");
        let (text, _) = run(&no_retract);
        assert!(!cleared(&text), "{name}: the mutant turns back without clearing Z\n{text}");
    }
}

/// TCP is written only with the option on and a machine that lists it: G234 H<tool> after the turn (Haas),
/// the code in `tcpCode` (LinuxCNC), G49 before the turn back, and the tool length is back for the upright plane.
#[test]
fn tcp_is_written_only_with_the_option_and_a_machine_that_has_it() {
    let tilt_then_flat = tilted_program();
    let tilt_last = tilted_end_program();
    for (name, on) in [("haas", "G234"), ("linuxcnc", "G43.4")] {
        let post = bundled(name);
        let off = post.encode_for(&tilt_then_flat, Some(&tcp_machine()), &Map::new()).unwrap().text;
        assert!(
            code_lines(&off, on).is_empty() && code_lines(&off, "G49").len() == 1,
            "{name}: a machine with TCP alone writes none (the one G49 is the header)\n{off}"
        );
        // On: a flat, a tilted and a flat operation.
        let text = post.encode_for(&tilt_then_flat, Some(&tcp_machine()), &tcp_on()).unwrap().text;
        let a = axis_trace(&text, 'A');
        let (turn_in, turn_out) = (a[0].0, a[1].0);
        assert_eq!((a[0].1, a[1].1), (-90.0, 0.0), "{name}\n{text}");
        let tcp = code_lines(&text, on);
        assert_eq!(tcp.len(), 1, "{name}\n{text}");
        assert!(
            tcp[0] > turn_in && tcp[0] < cut_lines(&text).into_iter().filter(|n| *n > turn_in).min().unwrap(),
            "{name}: TCP on after the turn, before the tilted cuts\n{text}"
        );
        assert!(text.lines().nth(tcp[0]).unwrap().contains("H1"), "{name}: with the tool's number\n{text}");
        let cancel: Vec<usize> = code_lines(&text, "G49").into_iter().filter(|n| *n > tcp[0]).collect();
        assert_eq!(cancel.len(), 1, "{name}: TCP is cancelled once\n{text}");
        let last_tilted_cut = cut_lines(&text).into_iter().filter(|n| *n > tcp[0] && *n < turn_out).max().unwrap();
        assert!(
            cancel[0] > last_tilted_cut && cancel[0] < turn_out,
            "{name}: cancelled after the tilted cuts and before the axis turns back\n{text}"
        );
        assert!(text.lines().skip(turn_out).any(|l| l.contains("G43") && l.contains("H1")), "{name}: the tool length is back after the turn\n{text}");
        // The read-back does not mind the extra codes.
        assert!(readback(&text, &tilt_then_flat, &post.readback_post_with(&tcp_on())).unwrap().within(), "{name}");
        // A program that ends tilted: TCP is cancelled before the program end's retract and turn back.
        let end = post.encode_for(&tilt_last, Some(&tcp_machine()), &tcp_on()).unwrap().text;
        let back = axis_trace(&end, 'A').last().unwrap().0;
        let g49 = code_lines(&end, "G49").into_iter().filter(|n| *n > code_lines(&end, on)[0]).collect::<Vec<_>>();
        assert!(g49.len() == 1 && g49[0] < back, "{name}: TCP off before the turn back\n{end}");
        assert_eq!(axis_trace(&end, 'A').last().map(|x| x.1), Some(0.0), "{name}\n{end}");
        // A flat program writes nothing of TCP, whatever the option says.
        let mut flat = tilted_program();
        flat.operations.retain(|o| o.orientation.is_none());
        assert!(code_lines(&post.encode_for(&flat, Some(&tcp_machine()), &tcp_on()).unwrap().text, on).is_empty(), "{name}");
        // Option on and a machine without TCP, or no machine at all: refused, never written on trust.
        for machine in [Some(a_table_machine()), None] {
            let e = post.encode_for(&tilt_then_flat, machine.as_ref(), &tcp_on()).unwrap_err().to_string();
            assert!(e.contains("TCP"), "{name}: {e}");
        }
        let e = post.encode_for(&tilt_then_flat, Some(&tcp_machine()), &props_of(&[("tcp", json!("yes"))])).unwrap_err().to_string();
        assert!(e.contains("tcp"), "{name}: {e}");
        // The post says in its own words that the TCP part is not checked.
        assert!(bundled_source(name).contains("UNCHECKED"), "{name}");
    }
    // LinuxCNC takes its code from the property, and only a plain G or M code.
    let post = bundled("linuxcnc");
    let text = post.encode_for(&tilt_then_flat, Some(&tcp_machine()), &props_of(&[("tcp", json!(true)), ("tcpCode", json!("G43.9"))])).unwrap().text;
    assert!(!code_lines(&text, "G43.9").is_empty() && code_lines(&text, "G43.4").is_empty(), "{text}");
    let e = post.encode_for(&tilt_then_flat, Some(&tcp_machine()), &props_of(&[("tcpCode", json!("G1 X500"))])).unwrap_err().to_string();
    assert!(e.contains("tcpCode"), "{e}");
}

/// The posts without rotary support refuse a tilted program, so there is no angle they could leave turned.
#[test]
fn posts_without_rotary_support_refuse_a_tilted_program() {
    let program = tilted_program();
    for name in ["grbl", "mach3", "haas-classic"] {
        let e = bundled(name).encode_for(&program, Some(&a_table_machine()), &Map::new()).unwrap_err().to_string();
        assert!(e.contains("onOrientation"), "{name}: {e}");
    }
}

// ---------------------------------------------------------------------------------------------
// D8b: one program with several technologies, the label of an operation, the driven tool's own speed.

/// A post that writes both technologies: each event writes one plain line, so the test reads the order the host calls them in.
const MIXED_POST: &str = r#"
const post = { name: "Mixed", extension: "nc", units: "mm", decimals: 3, technologies: ["milling", "turning"], comment: { open: "(", close: ")" } };
function onTechnology(t, op) { write("MODE " + (t.from === null ? "-" : t.from) + ">" + t.to + " " + t.technology); }
function onToolChange(tool, op) { write("T" + tool.number); }
function onSpindle(rpm, op) { write("S" + rpm + " M3"); }
function onCoolant(on, op, mode) { write(on ? "COOL ON" : "COOL OFF"); }
function onRapid(m) { write("G0 X" + fmt(m.x) + " Z" + fmt(m.z)); }
function onLinear(m) { write("G1 X" + fmt(m.x) + " Z" + fmt(m.z) + " F" + fmt(m.feed, { decimals: 4 })); }
function onDrivenStart(d, op) { write("LIVE ON " + d.mode + " S" + op.spindleRpm); }
function onDrivenEnd(d, op) { write("LIVE OFF"); }
function onDrivenSpeed(rpm, op) { write("LIVE S" + rpm); }
"#;

fn at3(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}

/// Milling (tool 1, water), turning (tool 3, water), milling again (tool 1 again, no coolant).
fn mill_turn_mill() -> Program {
    let mill = |name: &str, coolant: bool, moves: Vec<Move>| op(name, tool(1, 6.0), coolant, Toolpath { moves });
    let turn = Operation {
        name: "Drehen".into(),
        tool: turn_tool(3, 3),
        spindle_rpm: 800.0,
        coolant: Coolant::Water,
        path: Toolpath { moves: vec![Move::Rapid { to: tip(22.0, 2.0) }, Move::Feed { to: tip(20.0, -5.0), feed: 0.25 }] },
        cycles: Vec::new(),
        lathe: Some(LatheSpindle::fixed()),
        orientation: None,
        measure: None,
    };
    Program {
        name: "Mixed".into(),
        comment: String::new(),
        work_offset: Some(1),
        stock: None,
        operations: vec![
            mill("Fraesen", true, vec![Move::Rapid { to: at3(0.0, 0.0, 10.0) }, Move::Feed { to: at3(0.0, 0.0, -1.0), feed: 200.0 }]),
            turn,
            mill("Fraesen 2", false, vec![Move::Rapid { to: at3(5.0, 5.0, 10.0) }]),
        ],
    }
}

#[test]
fn an_operation_knows_its_technology_and_a_program_is_mixed_only_with_milling_and_the_lathe_together() {
    use solidcraft_machining::OpTechnology;
    let p = mill_turn_mill();
    assert_eq!(
        p.operations.iter().map(|o| o.technology()).collect::<Vec<_>>(),
        [OpTechnology::Milling, OpTechnology::Turning, OpTechnology::Milling]
    );
    assert!(p.mixed());
    assert!(!machining_program().mixed() && !turning_program().mixed());
    // A driven tool belongs to the lathe: turning and driven together are no mix, milling and driven are.
    let (t, m) = driven_setup();
    let face = solidcraft_machining::turn_driven::plan_face_drill(
        &driven_base(&t, &m),
        &solidcraft_machining::turn_driven::FaceDrillParams {
            common: solidcraft_machining::turn_driven::DrivenCommon::default(),
            holes: vec![[10.0, 0.0]],
            depth: 5.0,
            peck: None,
            dwell: 0.0,
        },
    )
    .unwrap();
    let driven = driven_program(&face, &t);
    assert_eq!(driven.operations[0].technology(), OpTechnology::Driven);
    assert!(!driven.mixed());
    let mut with_turning = driven.clone();
    with_turning.operations.extend(turning_program().operations);
    assert!(!with_turning.mixed());
    let mut with_milling = driven;
    with_milling.operations.extend(machining_program().operations);
    assert!(with_milling.mixed());
    // A declarative post and the readers know one technology: they refuse a mix, and say so.
    let e = solidcraft_machining::emit(&p, &Post::rs274()).unwrap_err().to_string();
    assert!(e.contains("mixes milling and turning"), "{e}");
    let e = readback("G0 X1\n", &p, &Post::rs274()).unwrap_err().to_string();
    assert!(e.contains("mixes milling and turning"), "{e}");
}

#[test]
fn a_post_with_both_technologies_is_told_each_change_in_the_order_the_host_enforces() {
    let post = JsPost::load_with(MIXED_POST, small()).unwrap();
    assert!(post.info().mills && post.info().lathe);
    let text = post.encode(&mill_turn_mill()).unwrap().text;
    // Derived by hand: the first operation is announced with `from` null; then per change: the coolant stops, the mode changes, the tool is
    // called again (the old tool number means nothing in the other technology), the spindle and the coolant of the new operation follow.
    let want = "MODE ->milling milling\nT1\nS12000 M3\nCOOL ON\nG0 X0 Z10\nG1 X0 Z-1 F200\n\
COOL OFF\nMODE milling>turning turning\nT3\nS800 M3\nCOOL ON\nG0 X22 Z2\nG1 X20 Z-5 F0.25\n\
COOL OFF\nMODE turning>milling milling\nT1\nS12000 M3\nG0 X5 Z10\n";
    assert_eq!(text, want);
    // The marks give each operation's lines, one after the other, up to the end of the text.
    let report = post.encode_report(&mill_turn_mill(), None, &Map::new()).unwrap();
    assert_eq!(report.code.text, want);
    let lines: Vec<&str> = want.lines().collect();
    assert_eq!(report.marks.len(), 3);
    assert_eq!((report.marks[0].first_line, report.marks[2].end_line), (0, lines.len()));
    for pair in report.marks.windows(2) {
        assert_eq!(pair[0].end_line, pair[1].first_line);
    }
    let second: Vec<&str> = lines[report.marks[1].first_line..report.marks[1].end_line].to_vec();
    assert_eq!(second.first(), Some(&"COOL OFF"));
    assert!(second.contains(&"MODE milling>turning turning") && !second.iter().any(|l| l.starts_with("G0 X5")), "{second:?}");
    // A post that does not define the event refuses the change (the first announcement is silently left out).
    let source = MIXED_POST.replace("function onTechnology(", "function notTechnology(");
    let e = JsPost::load_with(&source, small()).unwrap().encode(&mill_turn_mill()).unwrap_err().to_string();
    assert!(e.contains("onTechnology") && e.contains("milling") && e.contains("turning"), "{e}");
    let mill_only = Program { operations: mill_turn_mill().operations[..1].to_vec(), ..mill_turn_mill() };
    assert!(JsPost::load_with(&source, small()).unwrap().encode(&mill_only).is_ok());
}

#[test]
fn a_post_of_one_technology_never_hears_of_technologies_and_keeps_its_text() {
    // A milling post that defines the event is not called (it writes one technology).
    let post = load("function onTechnology(t, op) { write(\"TECHNOLOGY\"); }");
    assert!(!text_of(&post, &arc_program()).contains("TECHNOLOGY"));
    // The older flag still means turning only; `technologies` names the same.
    assert!(!bundled("haas-lathe").info().mills && bundled("haas-lathe").info().lathe);
    assert!(bundled("haas").info().mills && !bundled("haas").info().lathe);
    for name in SHIPPED_LATHE.iter().chain(SHIPPED.iter()) {
        let post = bundled(name);
        assert_eq!(post.info().mills, !post.info().lathe, "{name}");
    }
    let turning_only = JsPost::load_with(&MIXED_POST.replace(r#"["milling", "turning"]"#, r#"["turning"]"#), small()).unwrap();
    assert!(!turning_only.info().mills && turning_only.info().lathe);
    assert!(turning_only.encode(&mill_turn_mill()).unwrap_err().to_string().contains("lathe programs only"));
    // Nothing the shipped posts write changes with a program of one technology: milling programs through lathe posts and back are refused as before.
    assert!(bundled("haas-lathe").encode(&machining_program()).unwrap_err().to_string().contains("lathe programs only"));
    assert!(bundled("haas").encode(&turning_program()).unwrap_err().to_string().contains("milling programs"));
}

#[test]
fn a_post_names_its_technologies_once_and_not_together_with_lathe() {
    for bad in [
        r#"technologies: []"#,
        r#"technologies: ["milling", "milling"]"#,
        r#"technologies: ["drilling"]"#,
        r#"technologies: "milling""#,
        r#"technologies: ["turning"], lathe: true"#,
    ] {
        let source = MIXED_POST.replace(r#"technologies: ["milling", "turning"]"#, bad);
        assert!(JsPost::load_with(&source, small()).is_err(), "{bad}");
    }
}

#[test]
fn a_driven_tool_changes_its_own_speed_and_never_starts_the_main_spindle() {
    use solidcraft_machining::turn_driven::*;
    let (t, m) = driven_setup();
    let face = plan_face_drill(
        &driven_base(&t, &m),
        &FaceDrillParams { common: DrivenCommon::default(), holes: vec![[10.0, 0.0]], depth: 5.0, peck: None, dwell: 0.0 },
    )
    .unwrap();
    let mut program = driven_program(&face, &t);
    program.operations[0].path.moves.insert(1, Move::Spindle { rpm: 2000.0 });
    // A lathe post without `onDrivenSpeed` refuses, and does not write `G97 S2000 M3` (which starts the main spindle).
    let without = bundled_source("haas-lathe").replace("function onDrivenSpeed(", "function notDrivenSpeed(");
    let e = JsPost::load(&without).unwrap().encode(&program).unwrap_err().to_string();
    assert!(e.contains("onDrivenSpeed"), "{e}");
    // A post that has it: the change is its line, between the live tool's start and stop, and `onSpindle` is not called.
    let text = JsPost::load_with(MIXED_POST, small()).unwrap().encode(&program).unwrap().text;
    let lines: Vec<&str> = text.lines().collect();
    let (on, speed, off) = (
        lines.iter().position(|l| l.starts_with("LIVE ON")),
        lines.iter().position(|l| *l == "LIVE S2000"),
        lines.iter().position(|l| *l == "LIVE OFF"),
    );
    assert!(matches!((on, speed, off), (Some(a), Some(b), Some(c)) if a < b && b < c), "{text}");
    assert!(!lines.iter().any(|l| l.ends_with(" M3")), "the main spindle is never started:\n{text}");
    assert!(lines.contains(&"LIVE ON face S3000"), "{text}");
    // A change to the speed it already runs at writes nothing.
    let mut same = driven_program(&face, &t);
    same.operations[0].path.moves.insert(1, Move::Spindle { rpm: face.rpm });
    assert!(!JsPost::load_with(MIXED_POST, small()).unwrap().encode(&same).unwrap().text.contains("LIVE S"));
    // Compensation in the control is not made for a driven tool.
    let mut comp = driven_program(&face, &t);
    comp.operations[0].path.moves.insert(1, Move::Compensate { mode: solidcraft_machining::CompMode::Left, d: 1 });
    let source = MIXED_POST.to_owned() + "function onCompensation(c) { write(\"COMP\"); }";
    let e = JsPost::load_with(&source, small()).unwrap().encode(&comp).unwrap_err().to_string();
    assert!(e.contains("compensation"), "{e}");
}

#[test]
fn a_post_declares_how_its_program_is_read_back() {
    let post = bundled("sinumerik-840d");
    // The default (`dMode` "one") writes D1; the post's own `readBack` says so, the host knows nothing of the property.
    let read = post.readback_post();
    assert_eq!((read.skip_lines.clone(), read.comp_offset), (vec!["WORKPIECE(".to_string()], Some(1)));
    let mut tool_mode = Map::new();
    tool_mode.insert("dMode".into(), json!("tool"));
    assert_eq!(post.readback_post_with(&tool_mode).comp_offset, None);
    // A post without `readBack` leaves everything as read by the plain reader.
    let plain = bundled("linuxcnc").readback_post();
    assert!(plain.skip_lines.is_empty() && plain.comp_offset.is_none());
    // A declaration of the wrong shape is refused when the post loads.
    for (from, to) in [
        ("skip: [\"WORKPIECE(\"]", "skip: [3]"),
        ("skip: [\"WORKPIECE(\"]", "skip: \"WORKPIECE(\""),
        ("values: { one: 1 }", "values: { one: \"D1\" }"),
        ("property: \"dMode\"", "prop: \"dMode\""),
    ] {
        let source = bundled_source("sinumerik-840d");
        assert!(source.contains(from), "{from}");
        assert!(JsPost::load(&source.replace(from, to)).is_err(), "{from} -> {to}");
    }
}

#[test]
fn lines_a_post_declares_as_no_motion_are_not_read_back() {
    let post = bundled("sinumerik-840d");
    let program = Program {
        operations: vec![op("o", tool(1, 6.0), false, Toolpath { moves: vec![Move::Rapid { to: Vec3::new(1.0, 2.0, 3.0) }] })],
        ..Default::default()
    };
    let text = "G21\nN10 WORKPIECE(,,\"\",\"BOX\",112,0,-5,-5,0,0,50,25)\nworkpiece(,,\"\",\"CYLINDER\",112,20,0,0,30,30,20)\nG0 X1 Y2 Z3\n";
    let read = post.readback_post();
    assert!(readback(text, &program, &read).is_ok());
    // Without the declaration the same text is not G-code the reader knows.
    let mut none = read.clone();
    none.skip_lines.clear();
    assert!(readback(text, &program, &none).is_err());
}
