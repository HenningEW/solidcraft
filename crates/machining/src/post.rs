//! Post processors: how a program is written for one kind of controller. A post is data (it
//! can be read from JSON), not code: line templates around the motion blocks, and a few
//! switches for how the motion itself is written.
//!
//! Templates may use `{program}` (program name), `{units}` (`G21` or `G20`), `{work_offset}`
//! (the setup's work offset, `G54` to `G59`), `{tool}` (tool number), `{diameter}` (tool
//! diameter in output units) and `{rpm}` (spindle speed); the dwell template uses `{seconds}` or
//! `{milliseconds}`.

use serde::{Deserialize, Serialize};

use crate::{CamError, Result, invalid};

/// Most lines in one template block.
const MAX_TEMPLATE_LINES: usize = 64;
/// Longest template line.
const MAX_TEMPLATE_LEN: usize = 200;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Units {
    Mm,
    Inch,
}

impl Units {
    /// Millimetres per output unit.
    pub fn mm(self) -> f64 {
        match self {
            Units::Mm => 1.0,
            Units::Inch => 25.4,
        }
    }
    pub fn code(self) -> &'static str {
        match self {
            Units::Mm => "G21",
            Units::Inch => "G20",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CommentStyle {
    /// `(comment)`
    Parentheses,
    /// `; comment`
    Semicolon,
    /// No comments are written.
    None,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct LineNumbers {
    pub start: u32,
    pub step: u32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Post {
    pub name: String,
    /// File extension without the dot.
    pub extension: String,
    pub units: Units,
    /// Decimals of coordinates (at most 6).
    pub decimals: u8,
    /// Decimals of feed rates (at most 4).
    pub feed_decimals: u8,
    #[serde(default)]
    pub line_numbers: Option<LineNumbers>,
    pub comments: CommentStyle,
    /// Written once at the start.
    pub header: Vec<String>,
    /// Written before the first operation of each tool.
    pub tool_change: Vec<String>,
    /// Whether `tool_change` is also written for the program's first tool.
    pub tool_change_first: bool,
    pub spindle_on: Vec<String>,
    pub spindle_off: Vec<String>,
    pub coolant_on: Vec<String>,
    pub coolant_off: Vec<String>,
    /// Written once at the end.
    pub footer: Vec<String>,
    /// Whether arcs are written as `G2`/`G3` with `I` `J`; otherwise as short lines.
    pub arcs: bool,
    /// Chord error of arcs written as lines (mm).
    pub arc_tolerance: f64,
    /// Whether an arc that also moves in Z (a helix, as ramps make) is written as an arc; otherwise as short lines.
    #[serde(default = "yes")]
    pub helical_arcs: bool,
    /// Whether whole numbers are written with a decimal point (`X10.`), for controllers that
    /// read `X10` as ten of their smallest unit.
    #[serde(default)]
    pub trailing_decimal: bool,
    /// Whether motion codes are written with two digits (`G01` rather than `G1`).
    #[serde(default)]
    pub two_digit_codes: bool,
    /// How a dwell is written: `{seconds}` or `{milliseconds}` (a whole number) stands for its length.
    #[serde(default = "default_dwell")]
    pub dwell: String,
    /// Whether the controller has cutter radius compensation (`G41`/`G42`/`G40`); a program that
    /// asks for it is refused by a post without.
    #[serde(default = "yes")]
    pub cutter_compensation: bool,
    /// The offset number the post writes after `G41`/`G42` whatever the planned tool: `Some(1)` for a post that always
    /// selects the cutting edge D1. `None`: the tool's number, as planned. The read-back compares with this.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub comp_offset: Option<u32>,
    /// Lines of the written program the read-back leaves unread: each entry is the start of such a line (after an optional
    /// `N` number, not case sensitive). The post declares them (`readBack.skip`): statements of its control's language that
    /// carry no G-code words, and so no motion.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skip_lines: Vec<String>,
    /// How a lathe is written: `Some` for a post that writes turning programs (their operations
    /// carry [`crate::LatheSpindle`]), `None` for a milling post, which refuses them.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lathe: Option<LathePost>,
    /// How a tilted work plane (3+2) is written: `Some` for a post that sets rotary axes, `None` for
    /// one that does not, which refuses a program with a tilted operation.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary: Option<RotaryPost>,
}

/// How a post sets the rotary axes before a tilted operation. The templates may use `{angles}` (the
/// words of the axes that change: `A-90` or `A90 C180`), `{a}`, `{b}` and `{c}` (the word of that axis alone, or
/// empty when it does not change) besides the usual placeholders. `retract` is written first, with the
/// tool where the previous operation left it, then `position`; the next operation's path starts with
/// its own rapid moves in the tilted plane.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RotaryPost {
    /// Written before the axes turn: take the tool to a place where turning is safe (`G53 G0 Z0`).
    pub retract: Vec<String>,
    /// Written to turn the axes: `G0 {angles}`.
    pub position: Vec<String>,
    /// Whether the angles appear in the code as axis words `A90`, so the read-back can check them. A post that
    /// sets the plane some other way (a cycle with its own parameters) says `false` and is not checked for its angles.
    #[serde(default = "yes")]
    pub angle_words: bool,
    /// Decimals of an angle (0 to 6).
    #[serde(default = "default_angle_decimals")]
    pub decimals: u8,
}

fn default_angle_decimals() -> u8 {
    3
}

impl RotaryPost {
    /// Axis words on a `G0` block after a retract to machine Z 0 (`G53 G0 Z0`, the NIST way).
    pub fn rs274() -> RotaryPost {
        RotaryPost { retract: lines(&["G53 G0 Z0"]), position: lines(&["G0 {angles}"]), angle_words: true, decimals: 3 }
    }

    fn validate(&self) -> Result<()> {
        if self.decimals > 6 {
            return invalid("a post writes at most 6 decimals for an angle");
        }
        for block in [&self.retract, &self.position] {
            if block.len() > MAX_TEMPLATE_LINES {
                return Err(CamError::TooLarge(format!("a post template has more than {MAX_TEMPLATE_LINES} lines")));
            }
            for line in block {
                if line.len() > MAX_TEMPLATE_LEN || line.chars().any(char::is_control) {
                    return invalid("a post template line is too long or has control characters");
                }
                fill(line, &Values::default())?;
            }
        }
        if self.position.is_empty() {
            return invalid("a post that sets rotary axes needs a position template");
        }
        Ok(())
    }
}

/// How a lathe post writes its programs: plane G18 (X across, Z along the spindle), feed per
/// revolution, constant surface speed with a speed limit, the thread as `G32` single blocks, a
/// tool as `T` with the station and its offset (`T0101`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LathePost {
    /// X is the diameter (the usual way a lathe is programmed): the radius of the path times two.
    /// Off: X is the radius. The arc centre `I` is always a radius, as on Fanuc and Haas controls.
    pub diameter: bool,
    /// The code for feed per revolution (`G99` Fanuc and Haas, `G95` Siemens).
    pub feed_per_rev: String,
    /// The codes for constant surface speed on and off (`G96`, `G97`).
    pub css_on: String,
    pub css_off: String,
    /// The code whose `S` is the highest spindle speed (`G50`, or `G92`).
    pub speed_limit: String,
    /// The code for a thread cut of one pass (`G32`, or `G33`).
    pub thread: String,
    /// Decimals of feeds per revolution (1 to 5); threads take two more for inch.
    pub feed_decimals: u8,
    /// Written before every tool change except the first: the way to the change point, e.g. `G53 X0`.
    pub change_point: Vec<String>,
    /// How driven tools are written (see [`LiveCodes`]).
    #[serde(default)]
    pub live: LiveCodes,
}

/// The codes of a lathe's driven (live) tools. The defaults follow the Haas lathe manual (NGC, 2020): `P<rpm> M133` / `M135` for the live
/// tool, `G17` with `G112`/`G113` (Cartesian to polar) for the face, `G18` (`G19` with a Y offset) for the cylinder, `G98` feed per minute.
/// The manual says the C axis engages by itself when it is commanded: `c_engage` and `c_release` (e.g. `M154`/`M155` of other Haas controls,
/// which are NOT in that manual) are written only when set. The main spindle is stopped with the post's `spindle_off` before a driven operation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LiveCodes {
    pub tool_on: String,
    pub tool_off: String,
    pub face_on: String,
    pub face_off: String,
    pub face_plane: String,
    pub side_plane: String,
    pub side_plane_y: String,
    pub feed_per_min: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_engage: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_release: Option<String>,
}

impl Default for LiveCodes {
    fn default() -> LiveCodes {
        let t = |s: &str| s.to_owned();
        LiveCodes {
            tool_on: t("M133"),
            tool_off: t("M135"),
            face_on: t("G112"),
            face_off: t("G113"),
            face_plane: t("G17"),
            side_plane: t("G18"),
            side_plane_y: t("G19"),
            feed_per_min: t("G98"),
            c_engage: None,
            c_release: None,
        }
    }
}

impl LiveCodes {
    fn validate(&self) -> Result<()> {
        let mut all = vec![
            ("live tool on", &self.tool_on),
            ("live tool off", &self.tool_off),
            ("face transformation on", &self.face_on),
            ("face transformation off", &self.face_off),
            ("face plane", &self.face_plane),
            ("cylinder plane", &self.side_plane),
            ("cylinder plane with Y", &self.side_plane_y),
            ("feed per minute", &self.feed_per_min),
        ];
        if let Some(c) = &self.c_engage {
            all.push(("C axis engage", c));
        }
        if let Some(c) = &self.c_release {
            all.push(("C axis release", c));
        }
        for (what, code) in all {
            let mut chars = code.chars();
            let ok = matches!(chars.next(), Some('G' | 'M')) && code.len() <= 5 && code.len() >= 2 && chars.all(|c| c.is_ascii_digit());
            if !ok {
                return invalid(format!("the lathe code for {what} must be a G or M word followed by digits, not `{code}`"));
            }
        }
        Ok(())
    }
}

impl LathePost {
    /// Fanuc style: diameter programming, `G99`, `G96`/`G97`, `G50`, `G32`.
    pub fn fanuc() -> LathePost {
        LathePost {
            diameter: true,
            feed_per_rev: "G99".into(),
            css_on: "G96".into(),
            css_off: "G97".into(),
            speed_limit: "G50".into(),
            thread: "G32".into(),
            feed_decimals: 4,
            change_point: lines(&["G53 X0", "G53 Z0"]),
            live: LiveCodes::default(),
        }
    }

    fn validate(&self) -> Result<()> {
        for (what, code) in [
            ("feed per revolution", &self.feed_per_rev),
            ("constant surface speed on", &self.css_on),
            ("constant surface speed off", &self.css_off),
            ("speed limit", &self.speed_limit),
            ("thread", &self.thread),
        ] {
            let digits = code.strip_prefix('G').unwrap_or("");
            if digits.is_empty() || digits.len() > 3 || !digits.chars().all(|c| c.is_ascii_digit()) {
                return invalid(format!("the lathe code for {what} must be a G word followed by digits, not `{code}`"));
            }
        }
        if !(1..=5).contains(&self.feed_decimals) {
            return invalid("a lathe post writes 1 to 5 decimals of the feed per revolution");
        }
        self.live.validate()?;
        if self.change_point.len() > MAX_TEMPLATE_LINES {
            return Err(CamError::TooLarge(format!("a post template has more than {MAX_TEMPLATE_LINES} lines")));
        }
        for line in &self.change_point {
            if line.len() > MAX_TEMPLATE_LEN || line.chars().any(char::is_control) {
                return invalid("a post template line is too long or has control characters");
            }
            fill(line, &Values::default())?;
        }
        Ok(())
    }
}

fn yes() -> bool {
    true
}

fn default_dwell() -> String {
    "G4 P{seconds}".into()
}

fn lines(l: &[&str]) -> Vec<String> {
    l.iter().map(|s| s.to_string()).collect()
}

impl Post {
    /// Controllers that follow the NIST RS-274/NGC language closely (LinuxCNC and relatives):
    /// automatic tool change with tool length offsets.
    pub fn rs274() -> Post {
        Post {
            name: "rs274".into(),
            extension: "ngc".into(),
            units: Units::Mm,
            decimals: 4,
            feed_decimals: 1,
            line_numbers: None,
            comments: CommentStyle::Parentheses,
            header: lines(&["G17 {units} G40 G49 {work_offset} G80 G90 G94"]),
            tool_change: lines(&["M5", "T{tool} M6", "G43 H{tool}"]),
            tool_change_first: true,
            spindle_on: lines(&["S{rpm} M3"]),
            spindle_off: lines(&["M5"]),
            coolant_on: lines(&["M8"]),
            coolant_off: lines(&["M9"]),
            footer: lines(&["M30"]),
            arcs: true,
            arc_tolerance: 0.005,
            helical_arcs: true,
            trailing_decimal: false,
            two_digit_codes: false,
            dwell: default_dwell(),
            cutter_compensation: true,
            comp_offset: None,
            skip_lines: Vec::new(),
            lathe: None,
            rotary: None,
        }
    }

    /// A lathe controller of the Fanuc family (Haas, and relatives): G18, millimetres, diameter
    /// programming, feed per revolution, constant surface speed with a limit, threads as G32.
    pub fn rs274_lathe() -> Post {
        Post {
            name: "rs274-lathe".into(),
            header: lines(&["G18 {units} G40 G80 {work_offset}"]),
            tool_change: Vec::new(),
            tool_change_first: false,
            lathe: Some(LathePost::fanuc()),
            ..Post::rs274()
        }
    }

    /// The built-in post called `name`.
    pub fn builtin(name: &str) -> Option<Post> {
        match name.trim().to_ascii_lowercase().as_str() {
            "rs274" | "linuxcnc" => Some(Post::rs274()),
            _ => None,
        }
    }

    pub const BUILTIN: &'static [&'static str] = &["rs274"];

    /// Whether the post writes the work offset (a `{work_offset}` in its header or tool change).
    pub fn writes_work_offset(&self) -> bool {
        self.header.iter().chain(&self.tool_change).any(|l| l.contains("{work_offset}"))
    }

    pub fn validate(&self) -> Result<()> {
        if self.decimals > 6 || self.feed_decimals > 4 {
            return invalid("a post writes at most 6 decimals for coordinates and 4 for feeds");
        }
        if !(self.arc_tolerance > 0.0) || !self.arc_tolerance.is_finite() {
            return invalid("the post's arc tolerance must be above 0");
        }
        if self.line_numbers.is_some_and(|n| n.step == 0) {
            return invalid("the post's line number step must be above 0");
        }
        if self.extension.is_empty() || self.extension.len() > 8 || !self.extension.chars().all(|c| c.is_ascii_alphanumeric()) {
            return invalid("the post's file extension must be 1 to 8 letters or digits");
        }
        if self.dwell.len() > MAX_TEMPLATE_LEN || self.dwell.chars().any(char::is_control) {
            return invalid("the post's dwell template is too long or has control characters");
        }
        fill(&self.dwell, &Values::default())?;
        if let Some(lathe) = &self.lathe {
            lathe.validate()?;
        }
        if let Some(rotary) = &self.rotary {
            rotary.validate()?;
        }
        for block in [&self.header, &self.tool_change, &self.spindle_on, &self.spindle_off, &self.coolant_on, &self.coolant_off, &self.footer] {
            if block.len() > MAX_TEMPLATE_LINES {
                return Err(CamError::TooLarge(format!("a post template has more than {MAX_TEMPLATE_LINES} lines")));
            }
            for line in block {
                if line.len() > MAX_TEMPLATE_LEN || line.chars().any(char::is_control) {
                    return invalid("a post template line is too long or has control characters");
                }
                // Catches unknown placeholders before any program is written.
                fill(line, &Values::default())?;
            }
        }
        Ok(())
    }
}

/// What the placeholders stand for.
#[derive(Clone, Debug, Default)]
pub(crate) struct Values {
    pub program: String,
    pub units: String,
    pub work_offset: String,
    pub tool: String,
    pub diameter: String,
    pub rpm: String,
    pub seconds: String,
    pub milliseconds: String,
    pub angles: String,
    /// The word of each rotary axis that turns (`A` and `A-90.000`): `{a}`, `{b}`... in a template.
    pub words: Vec<(char, String)>,
}

/// `line` with its placeholders replaced.
pub(crate) fn fill(line: &str, v: &Values) -> Result<String> {
    let mut out = String::with_capacity(line.len());
    let mut rest = line;
    while let Some(open) = rest.find('{') {
        let (before, after) = rest.split_at(open);
        out.push_str(before);
        let Some(close) = after.find('}') else { return invalid(format!("post template `{line}`: `{{` without `}}`")) };
        let (name, tail) = after.split_at(close);
        let text: &str = match name.strip_prefix('{').unwrap_or(name) {
            "program" => &v.program,
            "units" => &v.units,
            "work_offset" => &v.work_offset,
            "tool" => &v.tool,
            "diameter" => &v.diameter,
            "rpm" => &v.rpm,
            "seconds" => &v.seconds,
            "milliseconds" => &v.milliseconds,
            "angles" => &v.angles,
            other => {
                // `{a}`: the word of the rotary axis called A (empty when it does not turn here).
                let mut chars = other.chars();
                match (chars.next(), chars.next()) {
                    (Some(c), None) if c.is_ascii_lowercase() && crate::machine::valid_axis_name(&c.to_ascii_uppercase().to_string()) => {
                        let letter = c.to_ascii_uppercase();
                        v.words.iter().find(|(l, _)| *l == letter).map_or("", |(_, w)| w.as_str())
                    }
                    _ => return invalid(format!("post template `{line}`: unknown placeholder `{{{other}}}`")),
                }
            }
        };
        out.push_str(text);
        rest = tail.strip_prefix('}').unwrap_or(tail);
    }
    out.push_str(rest);
    Ok(out)
}
