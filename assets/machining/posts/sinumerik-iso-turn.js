// Sinumerik lathe post for the ISO dialect mode (Powerline, e.g. SPRINT 65/3), WITHOUT ShopTurn,
// for SolidCraft: single blocks, no cycles.
//
// !!! NOT CHECKED AGAINST THE SIEMENS MANUAL. !!!
// The Siemens programming manual for the ISO dialects was not available when this post was
// written. What is written here is the common Fanuc-T style that the ISO dialect of the Sinumerik
// follows as far as the maker knows it: G18, G96/G97 constant surface speed, a spindle speed limit
// as `G50 S` (some controls take `G92 S`), feed per revolution as G95 (G99 in the Fanuc system),
// threads as G32, arcs as G2/G3 with I (a radius) and K, tool as T0101, M3/M5, M8/M9, M30.
// Every code that may differ is a property below with a clearly named default: the person who
// knows the machine must read the first program through, with the spindle off, and set the
// properties to what the control expects. The G28/G53 way to the change point, the unit codes
// G20/G21 and the switch G291 into the ISO mode are the most likely to need a change.
//
// The path is the imaginary tool tip: the corner radius is already compensated in it, so no
// G41/G42 is written. A multi-start thread is cut with its start shifted along Z by the planner.

const post = {
  name: "Sinumerik ISO Turn",
  description: "Sinumerik lathe in ISO dialect (no ShopTurn), G18, X diameter, G96/G97 with G50 S limit, G95 feed, T0101, G32 threads, G2/G3 with I K. NOT checked against the Siemens manual",
  extension: "mpf",
  units: "mm",
  decimals: 3,
  feedDecimals: 4,
  lathe: true,
  comment: { open: "; ", close: "" },
  properties: {
    // Switch the control into the ISO dialect first (G291; G290 is the Siemens mode again at the end).
    isoMode: true,
    // X as the diameter (twice the radius); false: as the radius.
    diameterProgramming: true,
    // The code whose S is the highest spindle speed under G96: "G50" (Fanuc T), or "G92".
    speedLimitCode: "G50",
    // Feed per revolution: "G95" (the Siemens code) or "G99" (the Fanuc code).
    feedPerRevCode: "G95",
    // One thread pass: "G32" (Fanuc T) or "G33" (Siemens).
    threadCode: "G32",
    // The tool: "t0101" writes T0101 (station and offset), "t1d1" writes T1 D1.
    toolFormat: "t0101",
    // The way to the change point before each tool change and at the end: "g28" (G28 U0 then
    // G28 W0, the reference point by the way of the present position), "g53" (G53 X0, G53 Z0, the
    // machine's zero), or "none".
    changePoint: "g28",
    // The safe startup line (plane, units, no compensation, feed per revolution) after each tool change.
    safeBlock: true,
    // Line numbers: 0 for none, otherwise the step (N10, N20, ...).
    lineNumberStep: 0,
  },
};

const motion = modal("G");
const axis = { x: modal("X"), z: modal("Z") };
const feed = modal("F", { decimals: 4 });
let number = 0;
let units = "G21";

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

function x(m) {
  return property("diameterProgramming") ? 2 * m : m;
}

function choice(name, allowed) {
  const v = property(name);
  if (allowed.indexOf(v) < 0) error(name + " must be one of " + allowed.join(", ") + ", not " + v);
  return v;
}

function onProgramStart(program) {
  choice("speedLimitCode", ["G50", "G92"]);
  choice("feedPerRevCode", ["G95", "G99"]);
  choice("threadCode", ["G32", "G33"]);
  choice("toolFormat", ["t0101", "t1d1"]);
  choice("changePoint", ["g28", "g53", "none"]);
  const step = property("lineNumberStep");
  if (typeof step !== "number" || step < 0 || step !== Math.floor(step)) error("lineNumberStep must be 0 or a whole number");
  number = 0;
  units = program.units === "inch" ? "G20" : "G21";
  comment(program.name);
  if (program.comment) comment(program.comment);
  comment("NOT checked against the Siemens ISO manual: read through with the spindle off");
  if (property("isoMode")) blk("G291");
  blk("G18", units, "G40", "G80", property("feedPerRevCode"));
  blk("G" + (53 + program.workOffset));
}

function onOperationStart(op) {
  comment(op.name + ": T" + op.tool.number + " " + op.tool.kindLabel);
}

function toChangePoint() {
  const mode = property("changePoint");
  if (mode === "g28") {
    blk("G28", "U0");
    blk("G28", "W0");
  } else if (mode === "g53") {
    blk("G53", "X0");
    blk("G53", "Z0");
  } else {
    return;
  }
  axis.x.reset();
  axis.z.reset();
}

function onToolChange(tool, op) {
  blk("M5");
  toChangePoint();
  const station = tool.station === undefined ? tool.number : tool.station;
  if (station < 1 || station > 99) error("tool " + tool.number + ": the turret station must be 1 to 99");
  if (property("toolFormat") === "t1d1") blk("T" + station, "D" + station);
  else blk("T" + ("0" + station).slice(-2) + ("0" + station).slice(-2));
  if (property("safeBlock")) blk("G18", units, "G40", "G80", property("feedPerRevCode"));
  motion.reset();
  feed.reset();
}

function onSpindleCss(c, op) {
  if (c.limit === undefined) error("constant surface speed needs a spindle speed limit: set the machine's maximum spindle speed");
  blk(property("speedLimitCode"), "S" + fmt(c.limit, { decimals: 0 }));
  blk("G96", "S" + fmt(c.speed, { decimals: 0 }), "M3");
}

function onSpindle(rpm, op) {
  blk("G97", "S" + fmt(rpm, { decimals: 0 }), "M3");
}

function onCoolant(on, op, mode) {
  if (mode === "water") blk(on ? "M8" : "M9");
  else if (on) comment("coolant " + mode + " has no code in this post: switch it by hand");
}

function onRapid(m) {
  blk(motion.format(0), axis.x.format(x(m.x)), axis.z.format(m.z));
}

function onLinear(m) {
  blk(motion.format(1), axis.x.format(x(m.x)), axis.z.format(m.z), feed.format(m.feed));
}

// `ccw` (the sense of increasing angle from +X towards +Z) is clockwise with Z to the right and
// X up, which is G2 (ISO 6983 for the plane G18); I is a radius distance, K along Z.
function onTurnArc(m) {
  if (m.from && fmt(x(m.x)) === fmt(x(m.from.x)) && fmt(m.z) === fmt(m.from.z)) {
    onLinear(m);
    return;
  }
  blk(motion.format(m.ccw ? 2 : 3), axis.x.force(x(m.x)), axis.z.force(m.z), "I" + fmt(m.i), "K" + fmt(m.k), feed.format(m.feed));
}

function onThread(m) {
  const more = units === "G20" ? 2 : 0;
  blk(property("threadCode"), axis.x.force(x(m.x)), axis.z.force(m.z), "F" + fmt(m.lead, { decimals: 4 + more }));
  motion.reset();
  feed.reset();
}

function onDwell(seconds) {
  blk("G4", "F" + fmt(seconds, { decimals: 3 }));
}

function onProgramEnd() {
  blk("M5");
  toChangePoint();
  if (property("isoMode")) blk("G290");
  blk("M30");
}
