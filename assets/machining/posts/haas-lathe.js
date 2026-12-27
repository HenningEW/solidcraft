// Haas lathe post (Next Generation Control: ST-25, TL-2 and the like) for SolidCraft.
// Millimetres, X as the diameter, plane G18, feed per revolution (G99), constant surface speed
// G96 with the speed limit G50 S, a fixed speed G97 for threads and drills, threads as single
// blocks G32 (no G76 cycle), arcs as G2/G3 with I (a radius) and K, tool changes as T0101
// (station and offset number), a way to the change point with G53 X0 / G53 Z0.
//
// Written after the Haas lathe operator's manual (NGC, 2020): the "safe startup" line
// `G00 G18 G20 G40 G80 G99` after every tool change, G96/G97/G50 as in the CSS chapter, G32 with
// G99 active, G02/G03 with I and K in the XZ plane (G18), M8/M9 coolant, M88/M89 high pressure,
// M30 and the closing %.
//
// Driven (live) tools: after the Haas lathe manual (NGC, 2020) the live tool is started with
// `P<rpm> M133` (M134 reverse) and stopped with M135, the C axis engages by itself when a C move is
// written, the end face is worked in the plane G17 with the Cartesian to polar conversion G112 (off
// with G113; X is a radius there and a path never crosses the spindle centre), a radial hole or a
// groove on the cylinder in G18 (G19 with a Y offset) with X (diameter), C (degrees) and Z, the feed
// per minute with G98 (the feed of a C move is taken at the diameter of setting 102 when G112 is
// not on: the post writes that diameter in a comment). The main spindle is stopped first (M5).
// M154/M155 (C axis engage/disengage) are NOT in that manual: they are written only when the
// properties `cAxisEngage` and `cAxisRelease` name them (assumption: they exist on the control).
//
// The path is the imaginary tool tip. The corner radius is already compensated in it, so no G41/G42
// is written. A multi-start thread is cut with the start shifted along Z by the planner, so no
// start angle (Q) is written either.

const post = {
  name: "Haas Lathe NGC",
  description: "Haas lathe (NGC, ST/TL) mm, % and O number, G18 G99, X diameter, G96 S with G50 S limit, T0101, G32 threads, G2/G3 with I K, coolant M8/M88",
  extension: "nc",
  units: "mm",
  decimals: 4,                         // as the Haas mill post
  feedDecimals: 4,                     // feed per revolution, for the read-back
  lathe: true,                         // writes turning operations only
  comment: { open: "(", close: ")" },
  properties: {
    // The program's O number, 1 to 99999 (written as O00001).
    programNumber: 1,
    // X as the diameter (twice the radius, the usual way a lathe is programmed); false: as the radius.
    diameterProgramming: true,
    // Write the way to the change point (G53 X0, G53 Z0) before each tool change and at the end.
    changePoint: true,
    // The safe startup line after each tool change: G00 G18 G20/G21 G40 G80 G99.
    safeBlock: true,
    // Line numbers: 0 for none, otherwise the step (N10, N20, ...).
    lineNumberStep: 0,
    // Driven tools. The code that engages the C axis before a driven operation, e.g. "M154", or "" for none:
    // the 2020 manual says the axis engages by itself, M154/M155 are an ASSUMPTION of other control versions.
    cAxisEngage: "",
    // The code that disengages it after, e.g. "M155", or "".
    cAxisRelease: "",
  },
};

const motion = modal("G");
const axis = { x: modal("X"), z: modal("Z"), y: modal("Y"), c: modal("C", { decimals: 3 }) };
const feed = modal("F", { decimals: 4 });

let number = 0;

// A block with an N number when the property asks for it.
function blk() {
  const step = property("lineNumberStep");
  let any = false;
  for (let i = 0; i < arguments.length; i++) if (arguments[i] !== "" && arguments[i] !== undefined && arguments[i] !== null) any = true;
  if (!any) return;
  if (step > 0) {
    number += step;
    block.apply(null, ["N" + number].concat(Array.prototype.slice.call(arguments)));
  } else {
    block.apply(null, arguments);
  }
}

function two(n) {
  return ("0" + n).slice(-2);
}

function x(m) {
  return property("diameterProgramming") ? 2 * m : m;
}

function onProgramStart(program) {
  const n = property("programNumber");
  if (typeof n !== "number" || n !== Math.floor(n) || n < 1 || n > 99999) {
    error("programNumber must be a whole number from 1 to 99999, not " + n);
  }
  const step = property("lineNumberStep");
  if (typeof step !== "number" || step < 0 || step !== Math.floor(step)) error("lineNumberStep must be 0 or a whole number");
  number = 0;
  block("%");
  block("O" + ("00000" + n).slice(-5));
  comment(program.name);
  if (program.comment) comment(program.comment);
  safe(program);
  blk("G" + (53 + program.workOffset));
}

let units = "G21";

function safe(program) {
  units = program.units === "inch" ? "G20" : "G21";
  blk("G00", "G18", units, "G40", "G80", "G99");
}

function onOperationStart(op) {
  comment(op.name + ": T" + op.tool.number + " " + op.tool.kindLabel);
}

function toChangePoint() {
  if (!property("changePoint")) return;
  blk("G53", "X0");
  blk("G53", "Z0");
  axis.x.reset();
  axis.z.reset();
}

function onToolChange(tool, op) {
  blk("M5");
  toChangePoint();
  const station = tool.station === undefined ? tool.number : tool.station;
  if (station < 1 || station > 99) error("tool " + tool.number + ": the turret station must be 1 to 99");
  blk("T" + two(station) + two(station));
  if (property("safeBlock")) blk("G00", "G18", units, "G40", "G80", "G99");
  motion.reset();
  feed.reset();
}

// Constant surface speed: the highest speed first (G50), then G96 with the speed in m/min
// (feet per minute in an inch program) and the spindle on.
function onSpindleCss(c, op) {
  if (c.limit === undefined) error("constant surface speed needs a spindle speed limit (G50 S): set the machine's maximum spindle speed");
  blk("G50", "S" + fmt(c.limit, { decimals: 0 }));
  blk("G96", "S" + fmt(c.speed, { decimals: 0 }), "M3");
}

// A fixed speed (G97): threads, drilling, and the operations without constant surface speed.
function onSpindle(rpm, op) {
  blk("G97", "S" + fmt(rpm, { decimals: 0 }), "M3");
}

function onCoolant(on, op, mode) {
  if (mode === "water") blk(on ? "M8" : "M9");
  else if (mode === "high_pressure" || mode === "high_pressure_through") blk(on ? "M88" : "M89");
  else if (on) comment("coolant " + mode + " has no code on a Haas lathe: switch it by hand");
}

// The axes of a move of a driven operation. On the face (G112 on) X and Y are Cartesian, X a radius; on the cylinder X is the
// diameter, C the angle in degrees (never scaled), Y the offset of the tool's line.
let driven = null;

function drivenAxes(m) {
  if (driven.mode === "face") return [axis.x.format(m.x), axis.y.format(m.y), axis.z.format(m.z)];
  const y = driven.yOffset !== 0 ? [axis.y.format(driven.yOffset)] : [];
  return [axis.x.format(x(m.x))].concat(y, [axis.c.format(m.y), axis.z.format(m.z)]);
}

function onRapid(m) {
  if (driven) return blk.apply(null, [motion.format(0)].concat(drivenAxes(m)));
  blk(motion.format(0), axis.x.format(x(m.x)), axis.z.format(m.z));
}

function onLinear(m) {
  if (driven) return blk.apply(null, [motion.format(1)].concat(drivenAxes(m), [feed.format(m.feed)]));
  blk(motion.format(1), axis.x.format(x(m.x)), axis.z.format(m.z), feed.format(m.feed));
}

// An arc on the end face under G112 (the plane G17): I and J from the start.
function onArc(m) {
  if (!driven || driven.mode !== "face") error("an arc is only written on the end face of a driven operation");
  blk.apply(null, [motion.format(m.ccw ? 3 : 2)].concat([axis.x.force(m.x), axis.y.force(m.y), axis.z.format(m.z)], ["I" + fmt(m.i), "J" + fmt(m.j), feed.format(m.feed)]));
}

// A driven (live) tool starts: the main spindle stops, feed per minute, the plane, the live tool, and on the face the conversion.
function onDrivenStart(d, op) {
  driven = d;
  blk("M5");
  comment("driven tool: the C feed is taken at the diameter " + fmt(d.diameter, { decimals: 3 }) + " (setting 102 must match)");
  blk("G98");
  blk(d.mode === "face" ? "G17" : d.yOffset !== 0 ? "G19" : "G18");
  if (property("cAxisEngage")) blk(property("cAxisEngage"));
  blk("P" + fmt(op.spindleRpm, { decimals: 0 }), "M133");
  if (d.mode === "polar") comment("polar path: X and C are interpolated together as written (the path is already cut into short lines)");
  if (d.mode === "face") {
    blk("G00", "X" + fmt(x(d.diameter / 2 + 10)), "C0", "Z" + fmt(d.firstZ));
    blk("G112");
  }
  ["x", "y", "z", "c"].forEach(function (k) { axis[k].reset(); });
  motion.reset();
  feed.reset();
}

// A speed change of the live tool inside a driven operation (a mixed program: the main spindle is never touched here).
function onDrivenSpeed(rpm, op) {
  blk("P" + fmt(rpm, { decimals: 0 }), "M133");
}

function onDrivenEnd(d, op) {
  if (d.mode === "face") blk("G113");
  blk("M135");
  if (property("cAxisRelease")) blk(property("cAxisRelease"));
  blk("G18");
  blk("G99");
  driven = null;
  ["x", "y", "z", "c"].forEach(function (k) { axis[k].reset(); });
  motion.reset();
  feed.reset();
}

// G2 is clockwise with Z to the right and X up, which is from +X towards +Z: the move's `ccw`
// (the sense of increasing angle from +X to +Z) is G2. I is the radius distance to the centre,
// K the distance along Z, both from the start.
function onTurnArc(m) {
  // An arc whose end is written the same as its start would be read as a full circle.
  if (m.from && fmt(x(m.x)) === fmt(x(m.from.x)) && fmt(m.z) === fmt(m.from.z)) {
    onLinear(m);
    return;
  }
  blk(motion.format(m.ccw ? 2 : 3), axis.x.force(x(m.x)), axis.z.force(m.z), "I" + fmt(m.i), "K" + fmt(m.k), feed.format(m.feed));
}

// One pass of a thread: G32 with the lead as F (mm per revolution; G99 and G97 are on).
function onThread(m) {
  const more = units === "G20" ? 2 : 0;
  blk("G32", axis.x.force(x(m.x)), axis.z.force(m.z), "F" + fmt(m.lead, { decimals: 4 + more }));
  motion.reset();
  feed.reset();
}

function onDwell(seconds) {
  blk("G4", "P" + fmt(seconds, { decimals: 3, forceDecimal: true }));
}

function onProgramEnd() {
  blk("M5");
  if (property("changePoint")) {
    blk("G53", "X0");
    blk("G53", "Z0");
  }
  blk("M30");
  block("%");
}
