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
  },
};

const motion = modal("G");
const axis = { x: modal("X"), z: modal("Z") };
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

function onRapid(m) {
  blk(motion.format(0), axis.x.format(x(m.x)), axis.z.format(m.z));
}

function onLinear(m) {
  blk(motion.format(1), axis.x.format(x(m.x)), axis.z.format(m.z), feed.format(m.feed));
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
