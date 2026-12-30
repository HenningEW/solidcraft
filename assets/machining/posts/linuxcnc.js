// LinuxCNC post for SolidCraft: millimetres, absolute coordinates, XY plane, tool change with
// length compensation, arcs written as G2/G3 with I and J.
//
// Everything a machinist is likely to change is either in `post.properties` below (the user can
// override those per job) or in one short function that says what it does. The API is described
// in the README of the machining-js crate.
//
// ROTARY AXES (3+2): `onOrientation` turns the axes the machine lists (any names) as axis words, after a safe
// retract, and the program end turns every axis that is still tilted back to 0 (Z is cleared first).
// TCP (property `tcp`, default OFF): a tilted plane is written with the tool-tip-following code `tcpCode`
// (default G43.4 H<tool>), cancelled with G49 before the next turn, tool change and the program end.
// !!! UNCHECKED !!! No LinuxCNC documentation for it was at hand. To the maker's knowledge a stock LinuxCNC
// does its tip following in the kinematics module of the machine's configuration (and not with a G code of
// its own), so the code is a property: set `tcpCode` to what the machine's configuration takes. Nothing
// here was run on a machine; Henning checks it in the air, spindle off. Also unchecked: the moves are still
// the host's tilted-plane coordinates; a tip-following mode reads X Y Z in the part's frame. Do not cut
// with `tcp` on before that is clear. The post only refuses `tcp` for a machine that does not list TCP.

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
    // TCP for a tilted plane (see the head of the file): UNCHECKED, so OFF. Needs a machine that lists TCP
    // (`program.machine.rotary.tcp`); with another machine the program is refused.
    tcp: false,
    // The code that switches it on (written with H<tool>): G or M followed by a number, e.g. G43.4.
    tcpCode: "G43.4",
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

// The rotary axes that are turned out of the setup's plane, by name -> degrees; the tool in use; TCP on.
let tilted = {};
let currentTool = null;
let tcpOn = false;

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
  tilted = {};
  currentTool = null;
  tcpOn = false;
  const tcp = property("tcp");
  if (tcp !== true && tcp !== false) error("tcp must be true or false, not " + tcp);
  const code = property("tcpCode");
  if (typeof code !== "string" || !/^[GM][0-9]{1,3}(\.[0-9])?$/.test(code)) error("tcpCode must be a G or M code such as G43.4, not " + code);
  const machineTcp = !!(program.machine && program.machine.rotary && program.machine.rotary.tcp === true);
  if (tcp && !machineTcp) error("tcp is switched on in the post, but the machine does not list TCP (tool centre point control)");
  comment(program.name);
  if (program.comment) comment(program.comment);
  // Plane XY, millimetres, no cutter or length compensation, cancel canned cycles, absolute
  // distances, feed per minute, and the setup's work offset G54 to G59.
  block("G17", "G21", "G40", "G49", "G80", "G90", "G94");
  block("G" + (53 + program.workOffset));
}

// A measuring operation (touch probe) with LinuxCNC's probing: G38.2 moves until the probe triggers (an error when it does not), the contact
// position is the machine's. SolidCraft hands over only the machine-neutral task `m`. For a work offset result the post sets
// the offset with G10 L20 so that the touched edge is at the nominal place: the centre of the ball stands one ball radius from the edge, the
// radius is half the tool's diameter plus its calibration `offsetX` (the machine's own calibration, from the tool). Bores, bosses and
// tool offsets are refused (no cycle for them in this post).
function onMeasure(m, op) {
  closeCycle();
  if (m.kind === "circle") error("this post probes edges and surfaces only: a bore or boss is not written");
  if (m.target.what === "tool_offset") error("this post writes no tool offset from a measurement: use a work offset or a report");
  comment("measuring: " + m.kind + " at X" + fmt(m.x) + " Y" + fmt(m.y) + " Z" + fmt(m.z) + ", result " + m.target.what);
  block("G0", "Z" + fmt(m.clearance));
  block("G0", "X" + fmt(m.start.x), "Y" + fmt(m.start.y));
  block("G0", "Z" + fmt(m.start.z));
  const end = m.kind === "edge_x" ? "X" + fmt(m.x - (m.fromPositive ? m.travel : -m.travel))
    : m.kind === "edge_y" ? "Y" + fmt(m.y - (m.fromPositive ? m.travel : -m.travel))
    : "Z" + fmt(m.z - m.travel);
  block("G38.2", end, "F" + fmt(m.feed, { decimals: 1 }));
  if (m.target.what === "origin") {
    const r = op.tool.diameter / 2 + (op.tool.offsetX || 0);
    const side = m.fromPositive ? 1 : -1;
    const word = m.kind === "edge_x" ? "X" + fmt(m.x + side * r) : m.kind === "edge_y" ? "Y" + fmt(m.y + side * r) : "Z" + fmt(m.z);
    block("G10", "L20", "P" + m.target.offset, word);
  }
  block("G0", "Z" + fmt(m.clearance));
  motion.reset();
  axis.x.reset();
  axis.y.reset();
  axis.z.reset();
  feed.reset();
}

function onOperationStart(op) {
  comment(op.name + ": T" + op.tool.number + " D" + fmt(op.tool.diameter) + " " + op.tool.kindLabel);
}

function onToolChange(tool) {
  block("M5");
  cancelTcp();
  currentTool = tool;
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
  if (!o || !Array.isArray(o.changes)) error("onOrientation needs the host's changes list");
  const wasTcp = tcpOn;
  cancelTcp();
  if (property("rotaryRetract") === "g53z") block("G53", "G0", "Z0");
  turnAxes(o.changes);
  if (!o.reset && property("tcp")) {
    if (currentTool === null) error("TCP needs a tool before the axes turn");
    block(property("tcpCode"), "H" + currentTool.number);
    tcpOn = true;
  } else if (wasTcp && property("toolLengthComp") && currentTool !== null) {
    block("G43", "H" + currentTool.number);
  }
  // The controller's position is unchanged in X, Y and Z, but the next move states every axis.
  motion.reset();
  axis.x.reset();
  axis.y.reset();
  axis.z.reset();
}

// G49 ends the tip following (and the tool length with it); the caller writes G43 again where it is wanted.
function cancelTcp() {
  if (!tcpOn) return;
  block("G49");
  tcpOn = false;
}

// The axis words of one turn; remembers what is still turned.
function turnAxes(changes) {
  const words = changes.map(function (a) {
    if (typeof a.axis !== "string" || typeof a.degrees !== "number" || !isFinite(a.degrees)) error("a rotation needs an axis name and an angle in degrees");
    if (a.degrees === 0) delete tilted[a.axis]; else tilted[a.axis] = a.degrees;
    return a.axis + fmt(a.degrees, { decimals: 3 });
  });
  if (words.length > 0) block.apply(null, ["G0"].concat(words));
}

function onOperationEnd() {
  closeCycle();
}

function onProgramEnd() {
  block("M5");
  cancelTcp();
  const end = property("endMove");
  if (end !== "g53z" && end !== "none") error("endMove must be none or g53z, not " + end);
  const open = Object.keys(tilted);
  // Clear in Z first, only then turn the axes that are still tilted back to 0 (the host does not do it
  // after the last operation). A Z retract is written for that even with endMove "none", unless
  // rotaryRetract is "none" too.
  if (end === "g53z" || (open.length > 0 && property("rotaryRetract") === "g53z")) block("G53", "G0", "Z0");
  if (open.length > 0) turnAxes(open.map(function (n) { return { axis: n, degrees: 0 }; }));
  block("M30");
}
