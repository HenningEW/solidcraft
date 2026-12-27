// Haas mill post (Next Generation Control) for SolidCraft: millimetres, absolute coordinates,
// XY plane, program between two `%` lines with an O number, tool change with length
// compensation, arcs written as G2/G3 with incremental I and J, canned cycles in Haas syntax.
//
// Everything a machinist is likely to change is either in `post.properties` below (the user can
// override those per job) or in one short function that says what it does. The API is described
// in the README of the machining-js crate.

const post = {
  name: "Haas NGC",
  description: "Haas mill (NGC) mm, % and O number, G17 G21 G90, T M6 with G43 H, G2/G3 arcs with I J, G81/G83 cycles, coolant M8/M88/M73",
  extension: "nc",
  units: "mm",
  decimals: 4,                         // Haas reads four decimals in millimetres
  lineNumbers: null,                   // or { start: 10, step: 10 } for N numbers
  comment: { open: "(", close: ")" },  // Haas comments are in parentheses
  properties: {
    // Before the rotary axes turn for a tilted operation (3+2): "g53z" retracts Z to the machine's Z zero
    // (G53 G0 Z0), "none" writes nothing (a safe place is up to the program).
    rotaryRetract: "g53z",
    // The program's O number, 1 to 99999 (written as O00001).
    programNumber: 1,
    // G43 H<tool>: apply the tool length from the offset table after a tool change.
    toolLengthComp: true,
    // Write drilling and tapping as canned cycles (G81 G82 G83 G73 G84 G85). Off: every hole is
    // written as plain G0/G1 moves.
    cannedCycles: true,
    // The smoothing level written once after the safety line: 0 for none, or 1 (roughing, fast),
    // 2 (medium) or 3 (finishing, accurate) as `G187 P<level>`. It holds for the whole program;
    // the operations do not tell the post whether they rough or finish.
    smoothness: 0,
    // What to do after the last operation: "none", "g53z" (retract Z to the machine's Z zero,
    // G53 G0 Z0) or "g53zy" (Z, then Y to the machine's Y zero, to bring the table forward).
    endMove: "g53z",
  },
};

// Modal words: a value is written only when it changes.
const motion = modal("G");
const axis = { x: modal("X"), y: modal("Y"), z: modal("Z") };
const feed = modal("F", { decimals: 1 });

// One G0/G1 block with the axes that changed (`xy` for X and Y, `withZ` for Z); nothing if none
// changed.
function moveAxes(code, m, xy, withZ, feedRate) {
  const x = xy ? axis.x.format(m.x) : "";
  const y = xy ? axis.y.format(m.y) : "";
  const z = withZ ? axis.z.format(m.z) : "";
  if (x === "" && y === "" && z === "") return;
  block(motion.format(code), x, y, z, feedRate === undefined ? "" : feed.format(feedRate));
}

// A time in seconds with a decimal point: a Haas dwell word without one is read as milliseconds.
function seconds(value) {
  return fmt(value, { decimals: 3, forceDecimal: true });
}

// Canned cycles: one block per hole, the next hole of the same kind only X and Y (the cycle
// stays on until G80). `G98` returns to the clearance level after each hole, `G99` to the R plane.
// G83 and G73 take the peck depth in Q, G82 and G85 a dwell in P, G84 is rigid tapping with the
// feed the operation computed (pitch times spindle speed).
let cycleOpen = false;

function closeCycle() {
  if (!cycleOpen) return;
  block("G80");
  cycleOpen = false;
  motion.reset();
  axis.x.reset();
  axis.y.reset();
  axis.z.reset();
}

function onCycle(c) {
  if (!property("cannedCycles")) return false;
  if (cycleOpen && !c.repeat) closeCycle();
  if (c.repeat && cycleOpen) {
    block(axis.x.format(c.x), axis.y.format(c.y));
    return true;
  }
  const withQ = c.type === "peck" || c.type === "chip_break";
  const withP = (c.type === "dwell" || c.type === "bore") && c.dwell > 0;
  block(
    c.returnToR ? "G99" : "G98",
    "G" + c.gCode,
    axis.x.force(c.x),
    axis.y.force(c.y),
    "Z" + fmt(c.bottom),
    "R" + fmt(c.retract),
    withQ ? "Q" + fmt(c.peck) : "",
    withP ? "P" + seconds(c.dwell) : "",
    feed.force(c.feed)
  );
  cycleOpen = true;
  return true;
}

function onProgramStart(program) {
  const number = property("programNumber");
  if (typeof number !== "number" || number !== Math.floor(number) || number < 1 || number > 99999) {
    error("programNumber must be a whole number from 1 to 99999, not " + number);
  }
  const smoothness = property("smoothness");
  if (smoothness !== 0 && smoothness !== 1 && smoothness !== 2 && smoothness !== 3) {
    error("smoothness must be 0, 1, 2 or 3, not " + smoothness);
  }
  block("%");
  block("O" + ("00000" + number).slice(-5));
  comment(program.name);
  if (program.comment) comment(program.comment);
  // Plane XY, millimetres, no cutter or length compensation, cancel canned cycles, absolute
  // distances, feed per minute, and the setup's work offset G54 to G59.
  block("G17", "G21", "G40", "G49", "G80", "G90", "G94");
  block("G" + (53 + program.workOffset));
  if (smoothness > 0) block("G187", "P" + smoothness);
}

function onOperationStart(op) {
  comment(op.name + ": T" + op.tool.number + " D" + fmt(op.tool.diameter) + " " + op.tool.kindLabel);
}

function onToolChange(tool) {
  closeCycle();
  block("M5");
  block("M9");
  block("T" + tool.number, "M6");
  if (property("toolLengthComp")) block("G43", "H" + tool.number);
}

function onSpindle(rpm) {
  block("S" + fmt(rpm, { decimals: 0 }), "M3");
}

// A tap written as single blocks turns the spindle round at the bottom (M4) and back (M3).
function onSpindleReverse(reverse) {
  block("M5");
  block(reverse ? "M4" : "M3");
}

// Coolant on a Haas, as the operator's manual lists the M-codes:
//   water from outside    M8 on, M9 off
//   water through spindle M88 on, M89 off (the option "TSC")
//   high-pressure water   M8 P2 on, M9 off (the coolant pump's speed, for a pump with a drive)
//   air through the tool  M73 on, M74 off (the option "tool air blast")
// The auto air gun (M83) is not tool air, and a Haas has no code for air from outside nozzles or
// for high-pressure water through the spindle: those get a comment instead of a wrong code.
function onCoolant(on, op, mode) {
  if (mode === "water") block(on ? "M8" : "M9");
  else if (mode === "water_through") block(on ? "M88" : "M89");
  else if (mode === "high_pressure") block(on ? "M8 P2" : "M9");
  else if (mode === "air_through") block(on ? "M73" : "M74");
  else if (on) comment("coolant " + mode + " has no code on a Haas: switch it by hand");
}

// Never a diagonal rapid: up first when rising, across first when descending.
function onRapid(m) {
  closeCycle();
  if (m.from && m.z > m.from.z) {
    moveAxes(0, m, false, true);
    moveAxes(0, m, true, false);
  } else {
    moveAxes(0, m, true, false);
    moveAxes(0, m, false, true);
  }
}

function onLinear(m) {
  closeCycle();
  moveAxes(1, m, true, true, m.feed);
}

function onArc(m) {
  closeCycle();
  // An arc whose end is written the same as its start would be read as a full circle:
  // write it as a line instead.
  if (m.from && fmt(m.x) === fmt(m.from.x) && fmt(m.y) === fmt(m.from.y)) {
    onLinear(m);
    return;
  }
  // X and Y are always written on an arc, even when one is unchanged; I and J are from the start.
  block(
    motion.format(m.ccw ? 3 : 2),
    axis.x.force(m.x),
    axis.y.force(m.y),
    axis.z.format(m.z),
    "I" + fmt(m.i),
    "J" + fmt(m.j),
    feed.format(m.feed)
  );
}

function onDwell(secondsToWait) {
  closeCycle();
  block("G4", "P" + seconds(secondsToWait));
}

// Cutter radius compensation: G41 (tool left of the programmed path), G42 (right), G40 (off).
// `d` is the tool's number, used as the offset number.
function onCompensation(c) {
  closeCycle();
  if (c.mode === "off") block("G40");
  else block(c.mode === "left" ? "G41" : "G42", "D" + c.d);
}

// A tilted work plane (3+2): the rotary axes turn before the operation. The moves that follow are in the
// tilted plane relative to the work zero, which is what the machine runs when its rotary axes pass through
// the point the operation turns about (the "pivot", by default the work zero): put the work zero on the axis.
// `o.changes` lists the axes that turn (`{ axis, degrees }`), `o.reset` is true when the plane goes back to the
// setup's. `retract` writes the safe way up first; the tool must be clear of the part and the table's turning
// circle when it turns: SolidCraft does not check that. Written as axis words, so the read-back checks them.
function onOrientation(o) {
  closeCycle();
  if (property("rotaryRetract") === "g53z") block("G53", "G0", "Z0");
  block("G0", ...o.changes.map(function (a) { return a.axis + fmt(a.degrees, { decimals: 3, forceDecimal: true }); }));
  // The controller's position is unchanged in X, Y and Z, but the next move states every axis.
  motion.reset();
  axis.x.reset();
  axis.y.reset();
  axis.z.reset();
}

function onOperationEnd() {
  closeCycle();
}

function onProgramEnd() {
  block("M5");
  block("M9");
  const end = property("endMove");
  if (end === "g53z" || end === "g53zy") block("G53", "G0", "Z0");
  if (end === "g53zy") block("G53", "G0", "Y0");
  else if (end !== "none" && end !== "g53z") error("endMove must be none, g53z or g53zy, not " + end);
  block("M30");
  block("%");
}
