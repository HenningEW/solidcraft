// GRBL post for SolidCraft: millimetres, absolute coordinates, XY plane. GRBL has no tool
// changer, so a tool change is a comment and an M0 pause: change the tool by hand, press
// cycle start, and the program goes on with the spindle speed set again. No length
// compensation (set the tool's Z zero by hand), and comments are in parentheses.

const post = {
  name: "GRBL",
  description: "GRBL 1.1 mm, G17 G90, manual tool change with M0, G2/G3 arcs with I J",
  extension: "nc",
  units: "mm",
  decimals: 3,
  lineNumbers: null,
  comment: { open: "(", close: ")" },
  properties: {
    // Write M8/M9 for a flood or mist output. Leave off if the machine has none.
    coolant: false,
    // Stop (M0) for a manual tool change. Off: only a comment names the tool.
    pauseForToolChange: true,
  },
};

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

// GRBL has no canned cycles: drilling is written as plain moves (the host expands every hole).
// Tapping is the exception: the spindle has to turn back for the way out, so a tap is written
// here with M4 (GRBL cannot synchronise feed and spindle; use a tension-compression tap holder).
function onCycle(c) {
  if (c.type !== "tap") return false;
  const from = c.from;
  const at = (z) => ({ x: c.x, y: c.y, z: z, from: from });
  const here = { x: c.x, y: c.y };
  onRapid(Object.assign(at(Math.max(c.clearance, c.retract)), { from: from }));
  onRapid(Object.assign(at(c.retract), { from: { x: here.x, y: here.y, z: Math.max(c.clearance, c.retract) } }));
  onLinear(Object.assign(at(c.bottom), { feed: c.feed, from: { x: here.x, y: here.y, z: c.retract } }));
  if (c.dwell > 0) onDwell(c.dwell);
  block("M5");
  block("M4");
  onLinear(Object.assign(at(c.retract), { feed: c.feed, from: { x: here.x, y: here.y, z: c.bottom } }));
  block("M5");
  block("M3");
  if (c.endZ > c.retract) onRapid(Object.assign(at(c.endZ), { from: { x: here.x, y: here.y, z: c.retract } }));
  return true;
}

function onProgramStart(program) {
  comment(program.name);
  if (program.comment) comment(program.comment);
  // Plane XY, millimetres, absolute distances, feed per minute, then the work offset.
  block("G17", "G21", "G90", "G94");
  block("G" + (53 + program.workOffset));
}

function onOperationStart(op) {
  comment(op.name + ": T" + op.tool.number + " D" + fmt(op.tool.diameter) + " " + op.tool.kindLabel);
}

function onToolChange(tool, op) {
  block("M5");
  comment("Tool change: T" + tool.number + " " + tool.kindLabel + " D" + fmt(tool.diameter));
  if (property("pauseForToolChange")) block("M0");
}

function onSpindle(rpm) {
  block("S" + fmt(rpm, { decimals: 0 }), "M3");
}

// A tap written as single blocks turns the spindle round at the bottom (M4) and back (M3).
function onSpindleReverse(reverse) {
  block("M5");
  block(reverse ? "M4" : "M3");
}

// M8 is the flood coolant, M7 the second output (mist or air blast), M9 switches both off. Nothing
// else has a code on GRBL: that is said in a comment instead of writing a wrong one. The property
// `coolant` says whether the machine has the coolant pins wired at all.
function onCoolant(on, op, mode) {
  if (!property("coolant")) {
    if (on) comment("coolant " + mode + " asked for, the post's coolant property is off");
    return;
  }
  if (!on) block("M9");
  else if (mode === "water") block("M8");
  else if (mode === "air") block("M7");
  else comment("coolant " + mode + " has no code on GRBL");
}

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
  // Never a full circle by rounding: an arc that ends where it starts becomes a line.
  if (m.from && fmt(m.x) === fmt(m.from.x) && fmt(m.y) === fmt(m.from.y)) {
    onLinear(m);
    return;
  }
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

// GRBL has no cutter radius compensation (G41/G42): the program would silently cut the wrong
// size. Ask for the contour with SolidCraft compensation instead.
function onCompensation() {
  error("GRBL has no cutter radius compensation (G41/G42): set the operation's compensation to 'in SolidCraft' (tool centre path)");
}

function onProgramEnd() {
  block("M5");
  block("M30");
}
