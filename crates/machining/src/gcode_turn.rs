//! Turning programs as G-code: [`emit_turn`] writes the operations of a lathe (plane G18, X the
//! diameter or the radius, feed per revolution, constant surface speed, threads as G32 single
//! blocks), [`parse_turn`] reads the motion and the spindle back for the read-back check.
//!
//! The path of a turning operation is the imaginary tool tip in `(radius, 0, Z)`; the corner radius
//! is compensated in the path, so no G41/G42 is written. Which way an arc turns: an
//! [`Move::ArcXz`] with `ccw` runs from +X towards +Z, which in the usual picture of a lathe (Z to
//! the right, X up) is clockwise, so it is `G2`; the other sense is `G3`. The worked example is the
//! Haas manual's fillet `G02 X1.25 Z-1. R0.25` after `X0.75 Z-0.75` (diameters), whose centre lies at
//! `I0.25`: from the start the angle from +X to +Z grows by a quarter turn.

use cad_values::{Vec2, Vec3};

use crate::coolant::Coolant;
use crate::gcode::{number, plain, words};
use crate::path::{Move, arc_sweep_xz};
use crate::post::{CommentStyle, LathePost, Post, Values, fill};
use crate::program::Program;
use crate::{CamError, Result, invalid};

/// Most lines [`parse_turn`] reads.
const MAX_LINES: usize = 5_000_000;
/// Metres per minute of one surface foot per minute.
const SFM: f64 = 0.3048;

/// What the spindle does at a move: constant surface speed (m/min) with its speed limit
/// (rev/min), or a fixed speed (rev/min).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Spin {
    Css { speed: f64, limit: Option<f64> },
    Rpm(f64),
}

/// A lathe program read back: the moves of the tool tip in `(radius, 0, Z)`, and for each move
/// whether it was written in feed per revolution and what the spindle did at it.
#[derive(Clone, Debug, PartialEq)]
pub struct TurnRead {
    pub moves: Vec<Move>,
    /// For each move: feed per revolution was active.
    pub per_rev: Vec<bool>,
    /// For each move: the spindle's state.
    pub spin: Vec<Option<Spin>>,
}

struct TurnWriter<'a> {
    post: &'a Post,
    lathe: &'a LathePost,
    out: String,
    line: Option<u32>,
    x: Option<String>,
    z: Option<String>,
    pos: Option<(f64, f64)>,
    feed: Option<String>,
}

impl TurnWriter<'_> {
    fn block(&mut self, text: &str) {
        if let (Some(n), Some(numbering)) = (self.line, self.post.line_numbers) {
            self.out.push_str(&format!("N{n} "));
            self.line = Some(n.saturating_add(numbering.step));
        }
        self.out.push_str(text);
        self.out.push('\n');
    }

    fn comment(&mut self, text: &str) {
        let text = plain(text);
        match self.post.comments {
            CommentStyle::Parentheses => self.out.push_str(&format!("({text})\n")),
            CommentStyle::Semicolon => self.out.push_str(&format!("; {text}\n")),
            CommentStyle::None => {}
        }
    }

    fn template(&mut self, lines: &[String], values: &Values) -> Result<()> {
        for line in lines {
            let text = fill(line, values)?;
            self.block(&text);
        }
        Ok(())
    }

    fn value(&self, v: f64, decimals: u8) -> String {
        let s = number(v, decimals);
        if self.post.trailing_decimal && !s.contains('.') { format!("{s}.") } else { s }
    }

    /// X as the controller counts it: the diameter or the radius, in the post's units.
    fn x_word(&self, radius: f64) -> String {
        let x = if self.lathe.diameter { 2.0 * radius } else { radius };
        self.value(x / self.post.units.mm(), self.post.decimals)
    }

    fn z_word(&self, z: f64) -> String {
        self.value(z / self.post.units.mm(), self.post.decimals)
    }

    fn motion(&self, n: u8) -> String {
        if self.post.two_digit_codes { format!("G{n:02}") } else { format!("G{n}") }
    }

    fn feed_text(&self, feed: f64, decimals: u8) -> String {
        self.value(feed / self.post.units.mm(), decimals)
    }

    /// ` F…` when the feed word changes.
    fn feed_word(&mut self, f: String) -> String {
        if self.feed.as_ref() == Some(&f) {
            return String::new();
        }
        self.feed = Some(f.clone());
        format!(" F{f}")
    }

    fn reset(&mut self) {
        (self.x, self.z, self.pos, self.feed) = (None, None, None, None);
    }

    /// A line move: the axes that change (`force`: both), then the feed.
    fn line(&mut self, code: u8, to: (f64, f64), feed: Option<f64>, force: bool) {
        let (nx, nz) = (self.x_word(to.0), self.z_word(to.1));
        let mut words = String::new();
        if force || self.x.as_ref() != Some(&nx) {
            words.push_str(&format!(" X{nx}"));
        }
        if force || self.z.as_ref() != Some(&nz) {
            words.push_str(&format!(" Z{nz}"));
        }
        self.x = Some(nx);
        self.z = Some(nz);
        self.pos = Some(to);
        if words.is_empty() {
            return;
        }
        let feed = match feed {
            Some(f) => {
                let text = self.feed_text(f, self.lathe.feed_decimals);
                self.feed_word(text)
            }
            None => String::new(),
        };
        let code = self.motion(code);
        self.block(&format!("{code}{words}{feed}"));
    }

    fn arc(&mut self, to: (f64, f64), center: Vec2, ccw: bool, feed: f64) -> Result<()> {
        let Some(from) = self.pos else { return Err(CamError::Unsafe("an arc before the first positioning move".into())) };
        let (nx, nz) = (self.x_word(to.0), self.z_word(to.1));
        // An arc whose end is written as its start would be read as a full circle.
        if self.x.as_ref() == Some(&nx) && self.z.as_ref() == Some(&nz) {
            self.line(1, to, Some(feed), false);
            return Ok(());
        }
        if !self.post.arcs {
            let (a, b) = (Vec3::new(from.0, 0.0, from.1), Vec3::new(to.0, 0.0, to.1));
            let part = crate::path::Toolpath { moves: vec![Move::Rapid { to: a }, Move::ArcXz { to: b, center, ccw, feed }] };
            for (p, _) in part.points(self.post.arc_tolerance).into_iter().skip(1) {
                self.line(1, (p.x, p.z), Some(feed), false);
            }
            return Ok(());
        }
        let text = self.feed_text(feed, self.lathe.feed_decimals);
        let feed_word = self.feed_word(text);
        // The centre as a distance from the start; I is a radius whatever X counts.
        let i = self.value((center.x - from.0) / self.post.units.mm(), self.post.decimals);
        let k = self.value((center.y - from.1) / self.post.units.mm(), self.post.decimals);
        // ccw (from +X towards +Z) is clockwise with Z to the right and X up: G2.
        let code = self.motion(if ccw { 2 } else { 3 });
        self.block(&format!("{code} X{nx} Z{nz} I{i} K{k}{feed_word}"));
        (self.x, self.z, self.pos) = (Some(nx), Some(nz), Some(to));
        Ok(())
    }

    fn thread(&mut self, to: (f64, f64), lead: f64) {
        let (nx, nz) = (self.x_word(to.0), self.z_word(to.1));
        // The thread lead carries two decimals more in inch: 1.5 mm is 0.059055 inch.
        let decimals = self.lathe.feed_decimals + if self.post.units.mm() > 1.0 { 2 } else { 0 };
        let f = self.value(lead / self.post.units.mm(), decimals);
        self.feed = Some(f.clone());
        self.block(&format!("{} X{nx} Z{nz} F{f}", self.lathe.thread));
        (self.x, self.z, self.pos) = (Some(nx), Some(nz), Some(to));
    }
}

fn station_of(tool: &crate::tool::Tool) -> Result<u32> {
    let station = tool.station.unwrap_or(tool.number);
    if !(1..=99).contains(&station) {
        return invalid(format!("tool {}: the turret station must be 1 to 99 to write T{station}", tool.number));
    }
    Ok(station)
}

/// Writes the turning `program` for the lathe `post`.
pub(crate) fn emit_turn(program: &Program, post: &Post, lathe: &LathePost) -> Result<String> {
    if program.operations.iter().any(|op| op.lathe.is_none()) {
        return Err(CamError::Unsafe("a program with turning and milling operations cannot be written in one piece: post them separately".into()));
    }
    let offset = program.work_offset.unwrap_or(1);
    if offset != 1 && !post.writes_work_offset() {
        return invalid(format!("post `{}` writes no work offset, so the program would run in whatever offset the machine is in", plain(&post.name)));
    }
    let mut w = TurnWriter { post, lathe, out: String::new(), line: post.line_numbers.map(|n| n.start), x: None, z: None, pos: None, feed: None };
    let mut values = Values {
        program: plain(&program.name),
        units: post.units.code().into(),
        work_offset: crate::gcode::work_offset_code(offset)?,
        ..Values::default()
    };
    w.comment(&program.name);
    w.template(&post.header, &values)?;
    let mut tool: Option<u32> = None;
    let mut spin: Option<String> = None;
    let mut limit: Option<String> = None;
    let mut running = false;
    let mut per_rev = false;
    let mut coolant = Coolant::Off;
    let speed_text = |css: bool, v: f64, inch: bool| -> String { number(if css && inch { v / SFM } else { v }, 0) };
    for op in &program.operations {
        op.tool.validate()?;
        let Some(spindle) = op.lathe else { continue };
        if !(op.spindle_rpm > 0.0) || !(op.spindle_rpm <= 1.0e6) {
            return invalid(format!("operation `{}`: the spindle speed must be above 0", plain(&op.name)));
        }
        let inch = post.units.mm() > 1.0;
        values.tool = op.tool.number.to_string();
        values.rpm = number(op.spindle_rpm, 0);
        w.comment(&format!("{}: T{} {}", op.name, op.tool.number, op.tool.kind.label()));
        if tool != Some(op.tool.number) {
            if tool.is_some() {
                if coolant != Coolant::Off {
                    w.template(&post.coolant_off, &values)?;
                    coolant = Coolant::Off;
                }
                w.template(&post.spindle_off, &values)?;
                w.template(&lathe.change_point, &values)?;
                running = false;
            }
            let station = station_of(&op.tool)?;
            w.block(&format!("T{station:02}{station:02}"));
            tool = Some(op.tool.number);
            spin = None;
        }
        // The spindle: constant surface speed with its limit, or a fixed speed.
        let (code, text) = match spindle.css {
            Some(v) => {
                if !(v > 0.0) || !v.is_finite() {
                    return invalid(format!("operation `{}`: the cutting speed must be above 0", plain(&op.name)));
                }
                let Some(l) = spindle.rpm_limit.filter(|l| *l > 0.0 && l.is_finite()) else {
                    return Err(CamError::Unsafe(format!(
                        "operation `{}` runs at constant surface speed with no spindle speed limit: near the centre the speed would climb without end (set the machine's maximum spindle speed)",
                        plain(&op.name)
                    )));
                };
                let l = number(l, 0);
                if limit.as_ref() != Some(&l) {
                    w.block(&format!("{} S{l}", lathe.speed_limit));
                    limit = Some(l);
                }
                (lathe.css_on.clone(), speed_text(true, v, inch))
            }
            None => (lathe.css_off.clone(), number(op.spindle_rpm, 0)),
        };
        let key = format!("{code} {text}");
        if spin.as_ref() != Some(&key) || !running {
            let on = if running { "" } else { " M3" };
            w.block(&format!("{code} S{text}{on}"));
            spin = Some(key);
            running = true;
        }
        if !per_rev {
            w.block(&lathe.feed_per_rev);
            per_rev = true;
        }
        if op.coolant != coolant {
            if coolant == Coolant::Water {
                w.template(&post.coolant_off, &values)?;
            }
            match op.coolant {
                Coolant::Off => {}
                Coolant::Water => w.template(&post.coolant_on, &values)?,
                other => w.comment(&format!("coolant {} is not supported by this post", other.key())),
            }
            coolant = op.coolant;
        }
        w.reset();
        for m in &op.path.moves {
            if m.target().is_some_and(|to| !to.is_finite() || to.y.abs() > 1e-9) {
                return Err(CamError::Unsafe(format!("operation `{}` has a coordinate that is not a finite number or leaves the X-Z plane", plain(&op.name))));
            }
            match *m {
                Move::Rapid { to } => w.line(0, (to.x, to.z), None, false),
                Move::Feed { to, feed } | Move::ArcXz { to, feed, .. } if !(feed > 0.0) || !feed.is_finite() => {
                    let _ = to;
                    return Err(CamError::Unsafe(format!("operation `{}` has a feed that is not above 0", plain(&op.name))));
                }
                Move::Feed { to, feed } => w.line(1, (to.x, to.z), Some(feed), false),
                Move::ArcXz { to, center, ccw, feed } => w.arc((to.x, to.z), center, ccw, feed)?,
                Move::Thread { to, lead } => {
                    if !(lead > 0.0) || !lead.is_finite() {
                        return Err(CamError::Unsafe(format!("operation `{}` has a thread lead that is not above 0", plain(&op.name))));
                    }
                    // A thread runs at a fixed speed: constant surface speed would change the lead's timing.
                    if spin.as_ref().is_some_and(|k| k.starts_with(&lathe.css_on)) {
                        return Err(CamError::Unsafe(format!("operation `{}` cuts a thread at constant surface speed: a thread needs a fixed speed", plain(&op.name))));
                    }
                    w.thread((to.x, to.z), lead);
                }
                Move::Dwell { seconds } => {
                    if !(seconds >= 0.0) || !seconds.is_finite() {
                        return Err(CamError::Unsafe("a dwell must be 0 seconds or longer".into()));
                    }
                    values.seconds = w.value(seconds, 3);
                    values.milliseconds = number(seconds * 1000.0, 0);
                    let dwell = fill(&post.dwell, &values)?;
                    w.block(&dwell);
                }
                Move::Spindle { rpm } => {
                    if !(rpm > 0.0) || !(rpm <= 1.0e6) {
                        return Err(CamError::Unsafe(format!("operation `{}`: the spindle speed must be above 0", plain(&op.name))));
                    }
                    let key = format!("{} {}", lathe.css_off, number(rpm, 0));
                    if spin.as_ref() != Some(&key) {
                        w.block(&format!("{} S{}", lathe.css_off, number(rpm, 0)));
                        spin = Some(key);
                    }
                }
                Move::Compensate { .. } => {
                    return Err(CamError::Unsupported(format!(
                        "operation `{}`: the lathe post does not write tool nose compensation (G41/G42): the corner radius is in the path",
                        plain(&op.name)
                    )));
                }
                Move::Arc { .. } => {
                    return Err(CamError::Unsupported(format!("operation `{}` has an arc in the X-Y plane: a lathe works in X-Z", plain(&op.name))));
                }
            }
        }
    }
    if coolant == Coolant::Water {
        w.template(&post.coolant_off, &values)?;
    }
    w.template(&post.spindle_off, &values)?;
    w.template(&lathe.change_point, &values)?;
    w.template(&post.footer, &values)?;
    Ok(w.out)
}

/// Reads the motion and the spindle of a lathe program in absolute coordinates: `G0` to `G3`,
/// the thread codes `G32`/`G33` with `X Z I K F`, `G4`, `G20`/`G21`, the feed modes `G94`/`G95`/`G98`/`G99`,
/// `G96`/`G97` with `S`, and the speed limit `G50`/`G92` with `S`. `G53` blocks (the way to the
/// change point) are skipped. With `diameter` the X words are halved into radii. Lengths come out in
/// millimetres, feeds in mm per revolution or per minute as written, the cutting speed in m/min.
pub fn parse_turn(text: &str, diameter: bool) -> Result<TurnRead> {
    let mut units = 1.0;
    let mut mode: Option<u16> = None;
    let mut feed: Option<f64> = None;
    let mut rev = false;
    let mut css = false;
    let mut limit: Option<f64> = None;
    let mut speed: Option<f64> = None;
    let mut rpm: Option<f64> = None;
    let (mut x, mut z): (Option<f64>, Option<f64>) = (None, None);
    let mut pos: Option<Vec3> = None;
    let mut out = TurnRead { moves: Vec::new(), per_rev: Vec::new(), spin: Vec::new() };
    let half = if diameter { 0.5 } else { 1.0 };
    for (i, line) in text.lines().enumerate() {
        let n = i + 1;
        if n > MAX_LINES {
            return Err(CamError::TooLarge(format!("more than {MAX_LINES} lines")));
        }
        let ws = words(line, n)?;
        let mut dwell = false;
        let mut machine = false;
        let mut limit_line = false;
        let mut css_line = false;
        for &(c, v) in &ws {
            if c != 'G' {
                continue;
            }
            match (v * 10.0).round() as i64 {
                0 => mode = Some(0),
                10 => mode = Some(1),
                20 => mode = Some(2),
                30 => mode = Some(3),
                320 | 330 => mode = Some(32),
                40 => dwell = true,
                200 => units = 25.4,
                210 => units = 1.0,
                530 => machine = true,
                500 | 920 => limit_line = true,
                940 | 980 => rev = false,
                950 | 990 => rev = true,
                960 => {
                    css = true;
                    css_line = true;
                }
                970 => css = false,
                180 | 400 | 410 | 420 | 800 | 900 => {}
                170 | 190 => return Err(CamError::Parse(n, "a lathe program works in the plane G18".into())),
                910 => return Err(CamError::Parse(n, "not supported yet: incremental coordinates (G91)".into())),
                _ => {}
            }
        }
        let word = |letter: char| ws.iter().find(|(c, _)| *c == letter).map(|(_, v)| *v);
        if let Some(s) = word('S') {
            if limit_line {
                limit = Some(s);
            } else if css {
                // Surface feet per minute under G20.
                speed = Some(s * if units > 1.0 { SFM } else { 1.0 });
                let _ = css_line;
            } else {
                rpm = Some(s);
            }
        }
        if machine {
            // The way to the change point: in machine coordinates, not part of the work path.
            x = None;
            z = None;
            pos = None;
            continue;
        }
        if dwell {
            out.moves.push(Move::Dwell { seconds: word('X').or(word('P')).unwrap_or(0.0).max(0.0) });
            out.per_rev.push(rev);
            out.spin.push(None);
            continue;
        }
        if let Some(f) = word('F') {
            feed = Some(f * units);
        }
        let (tx, tz, ti, tk) = (word('X'), word('Z'), word('I'), word('K'));
        if tx.is_none() && tz.is_none() && ti.is_none() && tk.is_none() {
            continue;
        }
        let Some(mode) = mode else { return Err(CamError::Parse(n, "coordinates before any G0, G1, G2 or G3".into())) };
        x = tx.map(|v| v * units * half).or(x);
        z = tz.map(|v| v * units).or(z);
        let (Some(px), Some(pz)) = (x, z) else { continue };
        let to = Vec3::new(px, 0.0, pz);
        let state = if css { speed.map(|s| Spin::Css { speed: s, limit }) } else { rpm.map(Spin::Rpm) };
        let mut push = |m: Move| {
            out.moves.push(m);
            out.per_rev.push(rev);
            out.spin.push(state);
        };
        match mode {
            0 => push(Move::Rapid { to }),
            1 | 2 | 3 | 32 => {
                let Some(f) = feed.filter(|f| *f > 0.0) else { return Err(CamError::Parse(n, "a cutting move without a feed rate".into())) };
                match mode {
                    1 => push(Move::Feed { to, feed: f }),
                    32 => {
                        if !rev {
                            return Err(CamError::Parse(n, "a thread block needs feed per revolution (G95/G99)".into()));
                        }
                        push(Move::Thread { to, lead: f });
                    }
                    _ => {
                        let Some(from) = pos else { return Err(CamError::Parse(n, "an arc before the position is known".into())) };
                        if ti.is_none() && tk.is_none() {
                            return Err(CamError::Parse(n, "not supported yet: arcs without I and K".into()));
                        }
                        let center = Vec2::new(from.x + ti.unwrap_or(0.0) * units, from.z + tk.unwrap_or(0.0) * units);
                        push(Move::ArcXz { to, center, ccw: mode == 2, feed: f });
                    }
                }
            }
            _ => {}
        }
        pos = Some(to);
    }
    Ok(out)
}

/// The sweep of an arc as the parser reads it (for tests of the sense): see [`arc_sweep_xz`].
pub(crate) fn sweep(from: Vec3, to: Vec3, center: Vec2, ccw: bool) -> f64 {
    arc_sweep_xz(from, to, center, ccw)
}
