// LinuxCNC post for SolidCraft: millimetres, absolute coordinates, XY plane, tool change with
// length compensation, arcs written as G2/G3 with I and J.
//
// Everything a machinist is likely to change is either in `post.properties` below (the user can
// override those per job) or in one short function that says what it does. The API is described
// in the README of the machining-js crate.

const post = {
  name: "LinuxCNC",
  description: "LinuxCNC (RS-274) mm, G17 G90, T M6 with G43 H, G2/G3 arcs with I J",
  extension: "ngc",
  units: "mm",
  decimals: 3,                         // coordinates are written to a thousandth of a millimetre
  lineNumbers: null,                   // or { start: 10, step: 10 } for N numbers
  comment: { open: "(", close: ")" },  // LinuxCNC comments are in parentheses
  properties: {
    // Before the rotary axes turn for a tilted operation (3+2): "g53z" retracts Z to the machine's Z zero
    // (G53 G0 Z0), "none" writes nothing (a safe place is up to the program).
    rotaryRetract: "g53z",
    // G43 H<tool>: apply the tool length from the tool table after a tool change.
    toolLengthComp: true,
    // What to do after the last operation: "none", or "g53z" (retract Z to the machine's Z
    // zero, G53 G0 Z0; needs the machine to be homed with Z zero at the top). G28 is left out on
    // purpose: it needs G91, which the readback check cannot read.
    endMove: "none",
  },
};

// Modal words: a value is written only when it changes. Axes are written with the decimals of
// `post.decimals`, feeds to a tenth of a millimetre per minute.
const motion = modal("G");
const axis = { x: modal("X"), y: modal("Y"), z: modal("Z") };
const feed = modal("F", { decimals: 1 });

// One G0/G1 block with the axes that changed (`xy` for X and Y, `withZ` for Z); nothing if none
// changed. Written without helpers on purpose: it runs once per move.
function moveAxes(code, m, xy, withZ, feedRate) {
  const x = xy ? axis.x.format(m.x) : "";
  const y = xy ? axis.y.format(m.y) : "";
  const z = withZ ? axis.z.format(m.z) : "";
  if (x === "" && y === "" && z === "") return;
  block(motion.format(code), x, y, z, feedRate === undefined ? "" : feed.format(feedRate));
}

// Canned cycles (drilling and tapping): one block per hole, the next hole of the same kind only
// X and Y. `G98` returns to the clearance level after each hole, `G99` to the R plane. A cycle is
// ended with G80 before any other motion. G73 lifts by the machine's own small amount, G84 is
// rigid tapping with the feed the operation computed (pitch times spindle speed).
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
  if (cycleOpen && !c.repeat) closeCycle();
  if (c.repeat && cycleOpen) {
    block(axis.x.format(c.x), axis.y.format(c.y));
    return true;
  }
  const withQ = c.type === "peck" || c.type === "chip_break";
  const withP = (c.type === "dwell" || c.type === "tap" || c.type === "bore") && c.dwell > 0;
  block(
    c.returnToR ? "G99" : "G98",
    "G" + c.gCode,
    axis.x.force(c.x),
    axis.y.force(c.y),
    "Z" + fmt(c.bottom),
    "R" + fmt(c.retract),
    withQ ? "Q" + fmt(c.peck) : "",
    withP ? "P" + fmt(c.dwell) : "",
    feed.force(c.feed)
  );
  cycleOpen = true;
  return true;
}

function onProgramStart(program) {
  comment(program.name);
  if (program.comment) comment(program.comment);
  // Plane XY, millimetres, no cutter or length compensation, cancel canned cycles, absolute
  // distances, feed per minute, and the setup's work offset G54 to G59.
  block("G17", "G21", "G40", "G49", "G80", "G90", "G94");
  block("G" + (53 + program.workOffset));
}

function onOperationStart(op) {
  comment(op.name + ": T" + op.tool.number + " D" + fmt(op.tool.diameter) + " " + op.tool.kindLabel);
}

function onToolChange(tool) {
  block("M5");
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

// M8 flood coolant, M7 mist (air from outside), M9 off. Through-spindle and high-pressure kinds
// have no standard code: a comment says so instead of writing a wrong one.
function onCoolant(on, op, mode) {
  if (!on) block("M9");
  else if (mode === "water") block("M8");
  else if (mode === "air") block("M7");
  else comment("coolant " + mode + " has no code on LinuxCNC");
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
  // X and Y are always written on an arc, even when one is unchanged.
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

function onDwell(seconds) {
  closeCycle();
  block("G4", "P" + fmt(seconds));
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
  block("G0", ...o.changes.map(function (a) { return a.axis + fmt(a.degrees, { decimals: 3 }); }));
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
  const end = property("endMove");
  if (end === "g53z") block("G53", "G0", "Z0");
  else if (end !== "none") error("endMove must be none or g53z, not " + end);
  block("M30");
}
