//! JavaScript post processors for SolidCraft CAM: a post is a small script that turns a
//! [`Program`] into the text a controller reads. Scripts run in a sandboxed [Boa] interpreter
//! with no access to files, network, clock or randomness, under hard limits, so a buggy or
//! malicious post can fail but not crash, hang or exhaust the host.
//!
//! The scripting API is SolidCraft's own. No post is compiled in: posts are `.js` files the host
//! reads from a folder every time it writes G-code, so editing one needs no rebuild. Reference
//! posts for LinuxCNC and GRBL ship as files in `assets/machining/posts/`; `README.md` has the
//! same reference with a full example.
//!
//! # Rust API
//!
//! ```ignore
//! let post = JsPost::load(&std::fs::read_to_string("posts/linuxcnc.js")?)?;
//! let code = post.encode(&program)?;              // fresh sandbox, deterministic
//! let rb = readback(&code.text, &program, &post.readback_post())?;
//! ```
//!
//! # JavaScript API
//!
//! A post script defines one object, `post`, and any of the event functions below.
//!
//! ```js
//! const post = {
//!   name: "My post",                 // required, shown in the UI
//!   description: "What it is for",
//!   extension: "nc",                 // file extension, 1 to 8 letters or digits
//!   units: "mm",                     // required: "mm" or "inch"
//!   decimals: 3,                     // default decimals of fmt() and the readback precision
//!   technologies: ["milling"],       // what it writes: "milling", "turning" or both (default: milling; `lathe: true` is turning only)
//!   lineNumbers: null,               // or { start: 10, step: 10 }
//!   comment: { open: "(", close: ")" },  // or { open: "; ", close: "" }, or null for none
//!   properties: { coolant: true },   // defaults of options the user may override
//! };
//! ```
//!
//! **Events** (all optional except `onRapid` and `onLinear`; the host calls them in this order):
//!
//! | event | called |
//! |---|---|
//! | `onProgramStart(program)` | once, first |
//! | `onTechnology(t, op)` | only for a post with `technologies: ["milling", "turning"]`: before the first operation of a run of one technology (`t` is `{ from: null or "milling"/"turning", to: "milling" or "turning", technology: the operation's own label: "milling", "turning" or "driven" }`; a driven tool belongs to turning). The host stops the coolant first; the post leaves the old mode (clear of the work, the old spindle off, the control's mode); then every remembered state is forgotten (tool, speed, `modal()` values) so the tool, spindle and coolant of the operation follow. A change with no `onTechnology` is refused |
//! | `onOperationStart(op)` | at the start of each operation; all `modal()` values are reset just before |
//! | `onToolChange(tool, op)` | when the operation's tool differs from the one in use (always for the first operation); an active coolant is switched off first |
//! | `onSpindle(rpm, op)` | when the speed differs from the current one, and after every tool change |
//! | `onCoolant(on, op, mode)` | when the operation's coolant differs from the current state (a change of kind switches the old one off first); `mode` is the kind being switched: `"water"`, `"water_through"`, `"air"`, `"air_through"`, `"high_pressure"` or `"high_pressure_through"`; and with `on == false` before a tool change and at program end |
//! | `onRapid(move)`, `onLinear(move)`, `onArc(move)` | for each move |
//! | `onDwell(seconds)` | for each dwell |
//! | `onOrientation(o, op)` | before the moves of an operation whose rotary angles differ from the one before (a tilted work plane, 3+2), and back to 0 after one; see the README; without it a program with a tilted operation is refused |
//! | `onDrivenSpeed(rpm, op)` | inside a driven-tool operation, when the speed of its own spindle changes (a speed change of a driven tool never calls `onSpindle`, which starts the main spindle); without it such a change is refused. The operation's own speed is the one `onDrivenStart` writes |
//! | `onCompensation(c)` | when the controller's cutter radius compensation changes: `c` is `{ mode: "left" (G41), "right" (G42) or "off" (G40), d: tool number, from }`; without it the program is refused |
//! | `onSpindleReverse(reverse, op)` | in a tap written as single blocks (an operation that asks for no canned cycles), before the move out of the hole with `reverse == true` and after it with `false`; without it such a program is refused |
//! | `onCycle(cycle)` | for each drilling cycle (hole), instead of its plain moves, when the post defines it and does not return `false`; see below |
//! | `onOperationEnd(op)` | at the end of each operation |
//! | `onProgramEnd(program)` | once, last |
//!
//! A move that has no handler (an arc with no `onArc`) is an error, never silently dropped.
//!
//! **Canned cycles.** Drilling operations carry one cycle per hole besides their plain moves. A
//! post opts in by defining `onCycle(c)`: it writes the hole (`G81` and so on) and the host skips
//! the hole's plain moves; returning `false` leaves the hole to the plain moves (`onRapid`,
//! `onLinear`, `onDwell`), which is how a controller without canned cycles is served. `c`:
//! `{ type ("drill", "dwell", "peck", "chip_break", "tap", "bore"), gCode, x, y, clearance, retract
//! (R plane), top, bottom, peck, retractAmount, dwell (seconds), feed, pitch (or null), returnToR,
//! endZ, repeat (same settings as the hole just before: write only X Y), from }`. A post must end
//! an open cycle (`G80`) in every other event, and in `onOperationEnd`.
//!
//! **Data.** The host converts everything to the post's units before calling an event
//! (lengths, coordinates, feeds in units per minute; angles stay radians).
//! - `program`: `{ name, comment, workOffset (1 to 6, for G54 to G59), operationCount, units }`
//! - `op`: `{ index, name, tool, previousTool (number or null), spindleRpm, coolant (true unless off), coolantMode ("off" or the kinds above) }`
//! - `tool`: `{ number, kind ("flat_endmill", "ball_endmill", "drill"), kindLabel, diameter,
//!   fluteLength, flutes, description }`
//! - `move`: `{ type, x, y, z, from, feed }`: the absolute target, the position before (`null`
//!   for the first move of an operation) as `{ x, y, z }`, the feed (`null` for rapids). An arc
//!   adds `cx, cy` (absolute centre), `i, j` (centre relative to the start), `ccw`, `sweep`
//!   (signed radians) and `plane` (`"XY"`); its `z` differs from `from.z` for a helix.
//!
//! **Host functions.**
//! - `write(text)`: one raw line (a text with newlines is several lines).
//! - `block(...words)`: one block of the words that are not empty, `null`, `undefined` or
//!   `false`, joined by single spaces; an `N` number first if `lineNumbers` is set; nothing if no word is left.
//! - `comment(text)`: a comment in the post's style; delimiters in the text are removed,
//!   non-ASCII characters become `?`, long text is cut at 120 characters.
//! - `fmt(value, { decimals, trailingZeros, forceSign, forceDecimal })`: the number as a
//!   string. Defaults: `post.decimals`, no trailing zeros, no sign for positives, no decimal point
//!   for whole numbers; `-0` is written `0`. A value that is not a finite number is an error.
//! - `modal(prefix, options)`: `{ format(v), force(v), reset() }`. `format` gives
//!   `prefix + fmt(v, options)`, or `""` when the written value is the same as last time;
//!   `force` always writes; `reset` forgets the last value.
//! - `property(name)`: the option's value: the user's if given, else the default from `post.properties`.
//! - `error(message)`: stops the run with `message`.
//!
//! Every text a post writes is limited to printable ASCII. `Math.random()` is a fixed sequence
//! and `Date.now()` is `0`, so the same program gives the same text every time.
//!
//! # Limits
//!
//! [`Limits`] bounds the source size (1 MiB), the output (64 MiB, 2 million lines), loop
//! iterations per call frame, recursion depth and the total instruction budget of a run. Boa has
//! no wall clock interrupt; the instruction budget (checked every few thousand instructions,
//! also inside loops and recursion that make no loop iterations) stops a runaway script. Work done by
//! native built-ins on large arrays or strings (`sort`, `join`) is not metered, and Boa has no memory limit: `String.prototype.repeat`, `padStart` and `padEnd`
//! are capped, but a script can still build large strings by doubling them in a loop. A host that
//! cannot tolerate that should run posts on a worker it can abandon.
//!
//! [Boa]: https://boajs.dev
#![deny(clippy::unwrap_used, clippy::expect_used, clippy::panic, clippy::unimplemented, clippy::todo, clippy::unreachable)]
#![forbid(unsafe_code)]

mod engine;
mod info;
mod run;

use serde_json::{Map, Value};
use solidcraft_machining::{CamError, LathePost, MachineCode, MachineOutput, Post, Program, RotaryPost};

pub use info::{CommentDelimiters, PostInfo};

/// What a post run may use. The defaults suit programs of a few hundred thousand moves.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// Longest post source (bytes).
    pub max_source: usize,
    /// Most bytes a post may write.
    pub max_output: usize,
    /// Most lines a post may write.
    pub max_lines: usize,
    /// Most iterations of loops in one call of a function.
    pub loop_iterations: u64,
    /// Deepest nesting of calls.
    pub recursion: usize,
    /// Instruction budget of one run, in Boa's cost units (about one unit per simple instruction).
    pub max_cost: u64,
}

impl Default for Limits {
    fn default() -> Limits {
        Limits {
            max_source: 1 << 20,
            max_output: 64 << 20,
            max_lines: 2_000_000,
            loop_iterations: 5_000_000,
            recursion: 128,
            max_cost: 1_500_000_000,
        }
    }
}

/// Where an operation's lines are in the text a post wrote: from `first_line` to one before `end_line` (0-based, as `text.lines()` counts), what
/// the post wrote for the operation, including a change of technology and a tool change before it. The lines before the first mark are the program's start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct OpMark {
    /// The operation's index in the program.
    pub op: usize,
    pub first_line: usize,
    pub end_line: usize,
}

/// A post's text with the lines of each operation.
#[derive(Clone, Debug, PartialEq)]
pub struct EncodedProgram {
    pub code: MachineCode,
    pub marks: Vec<OpMark>,
}

/// A loaded, validated post script.
#[derive(Clone, Debug)]
pub struct JsPost {
    source: String,
    info: PostInfo,
    limits: Limits,
}

impl JsPost {
    /// Parses `source`, runs its top level once to read the `post` object, and checks it.
    pub fn load(source: &str) -> Result<JsPost, CamError> {
        JsPost::load_with(source, Limits::default())
    }

    /// [`JsPost::load`] with other [`Limits`].
    pub fn load_with(source: &str, limits: Limits) -> Result<JsPost, CamError> {
        if source.len() > limits.max_source {
            return Err(CamError::TooLarge(format!("the post script is longer than {} bytes", limits.max_source)));
        }
        let info = run::read_info(source, &limits)?;
        Ok(JsPost { source: source.to_string(), info, limits })
    }

    pub fn info(&self) -> &PostInfo {
        &self.info
    }

    pub fn limits(&self) -> &Limits {
        &self.limits
    }

    /// Writes `program` with the post's default properties.
    pub fn encode(&self, program: &Program) -> Result<MachineCode, CamError> {
        self.encode_with(program, &Map::new())
    }

    /// Writes `program`; `properties` override the defaults in `post.properties` (an unknown
    /// name, or a value of another type than the default, is an error). Every call runs in a
    /// fresh sandbox, so the same input always gives the same output.
    pub fn encode_with(&self, program: &Program, properties: &Map<String, Value>) -> Result<MachineCode, CamError> {
        self.encode_for(program, None, properties)
    }

    /// Writes `program` for `machine`: the post reads what the machine can do as `program.machine`
    /// (see the README), for example a lathe's driven tools, C axis or counter spindle.
    pub fn encode_for(
        &self,
        program: &Program,
        machine: Option<&solidcraft_machining::Machine>,
        properties: &Map<String, Value>,
    ) -> Result<MachineCode, CamError> {
        Ok(self.encode_report(program, machine, properties)?.code)
    }

    /// [`JsPost::encode_for`] and where each operation's lines are in the text (see [`OpMark`]).
    pub fn encode_report(
        &self,
        program: &Program,
        machine: Option<&solidcraft_machining::Machine>,
        properties: &Map<String, Value>,
    ) -> Result<EncodedProgram, CamError> {
        let (text, lines) = run::encode(&self.source, &self.info, program, machine, properties, &self.limits)?;
        let marks =
            lines.iter().enumerate().map(|(op, [first_line, end_line])| OpMark { op, first_line: *first_line, end_line: *end_line }).collect();
        Ok(EncodedProgram { code: MachineCode { format: "gcode".into(), extension: self.info.extension.clone(), text }, marks })
    }

    /// A declarative [`Post`] that describes how this post's G-code is written (units, decimals,
    /// line numbers), for [`solidcraft_machining::readback`] to check what came out against the
    /// toolpaths. The JS post must write the motion in the dialect `readback` reads: absolute
    /// `G0` to `G3` with `X Y Z I J F` and `G4 P` in seconds.
    pub fn readback_post(&self) -> Post {
        self.readback_post_with(&Map::new())
    }

    /// As [`JsPost::readback_post`] with the properties of the run: a lathe post reads the
    /// property `diameterProgramming` (default true) to know whether its X words are diameters.
    pub fn readback_post_with(&self, properties: &Map<String, Value>) -> Post {
        let mut post = Post::rs274();
        post.name = self.info.name.clone();
        post.extension = self.info.extension.clone();
        post.units = self.info.units;
        post.decimals = self.info.decimals;
        post.line_numbers = self.info.line_numbers;
        if self.info.lathe {
            let diameter = properties
                .get("diameterProgramming")
                .or_else(|| self.info.properties.get("diameterProgramming"))
                .and_then(Value::as_bool)
                .unwrap_or(true);
            post.lathe = Some(LathePost { diameter, feed_decimals: self.info.feed_decimals, ..LathePost::fanuc() });
        }
        // What the post declares for the read-back (`readBack`): lines that carry no motion, and the offset number after G41/G42.
        post.skip_lines = self.info.read_skip.clone();
        if let Some(rule) = &self.info.read_comp {
            let set = properties.get(&rule.property).or_else(|| self.info.properties.get(&rule.property)).and_then(Value::as_str);
            post.comp_offset = set.and_then(|s| rule.values.iter().find(|(k, _)| k == s)).map(|(_, n)| *n);
        }
        if self.info.orientation_event {
            post.rotary = Some(RotaryPost { angle_words: self.info.angle_words, ..RotaryPost::rs274() });
        }
        post
    }
}

impl MachineOutput for JsPost {
    fn name(&self) -> &str {
        &self.info.name
    }

    fn extension(&self) -> &str {
        &self.info.extension
    }

    fn encode(&self, program: &Program) -> Result<MachineCode, CamError> {
        JsPost::encode(self, program)
    }
}

#[cfg(test)]
mod tests;
