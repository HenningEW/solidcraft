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

function onProgramStart(program) {
  comment(program.name);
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

function onCoolant(on) {
  block(on ? "M8" : "M9");
}

// Never a diagonal rapid: up first when rising, across first when descending.
function onRapid(m) {
  if (m.from && m.z > m.from.z) {
    moveAxes(0, m, false, true);
    moveAxes(0, m, true, false);
  } else {
    moveAxes(0, m, true, false);
    moveAxes(0, m, false, true);
  }
}

function onLinear(m) {
  moveAxes(1, m, true, true, m.feed);
}

function onArc(m) {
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
  block("G4", "P" + fmt(seconds));
}

function onProgramEnd() {
  block("M5");
  const end = property("endMove");
  if (end === "g53z") block("G53", "G0", "Z0");
  else if (end !== "none") error("endMove must be none or g53z, not " + end);
  block("M30");
}
