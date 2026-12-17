// Haas mill post for SolidCraft, for the control before the Next Generation Control ("Classic"):
// millimetres (Setting 9 on the control must be MM), absolute coordinates, XY plane, %-framed
// program with an O number, side mount tool changer, G43 length offset, arcs as G02/G03 with
// incremental I and J. Every coordinate and feed carries a decimal point.

const post = {
  name: "Haas Classic",
  description: "Haas mill, pre-NGC control, mm, % and O number, T M06, G43 H, G02/G03 with I J, canned cycles, G41/G42",
  extension: "nc",
  units: "mm",
  decimals: 3,
  lineNumbers: null,
  comment: { open: "(", close: ")" },
  properties: {
    programNumber: 1001,      // the O number if the program name of the setup is not a number
    cannedCycles: true,       // G73 G81 G82 G83 G84 (rigid) G85; off: holes as G00/G01, no tapping
    optionalStop: true,       // M01 before every tool change after the first
    retractBetweenOps: true,  // G53 Z home before every further operation
    homeYAtEnd: false,        // also G53 Y0 at the end of the program
    throughSpindle: false,    // M88/M89 (through spindle coolant) in place of M08/M09
    smoothness: 0,            // 0: leave it to the control; 1 rough, 2 medium, 3 finish (G187 P)
    maxRpm: 12000,            // the post stops above this spindle speed
    maxFeed: 21200,           // and above this cutting feed (mm/min)
  },
};

const DECIMAL = { forceDecimal: true };
const motion = modal("");
const axis = { x: modal("X", DECIMAL), y: modal("Y", DECIMAL), z: modal("Z", DECIMAL) };
const feed = modal("F", { decimals: 1, forceDecimal: true });

let tool = 0;
let applyLength = false; // the next Z move carries G43 H
let opsStarted = 0;
let toolChanged = false;
let programOffset = 1;
let workOffsetWord = "";
let cycleOpen = false;
let atHome = true;        // Z is at machine home: position before the next cycle
let compensation = "";    // G41/G42/G40, written with the next cutting move

function two(n) {
  return n < 10 ? "0" + n : "" + n;
}

// Haas comments: upper case, German letters spelled out.
function note(text) {
  const map = { "Ä": "AE", "Ö": "OE", "Ü": "UE", "ä": "AE", "ö": "OE", "ü": "UE", "ß": "SS", "Ø": "D" };
  comment(String(text).replace(/[ÄÖÜäöüßØ]/g, function (c) { return map[c]; }).toUpperCase());
}

// Z to machine home. The Z word of the program no longer says where the tool is afterwards.
function retract() {
  block("G53", "G00", "Z0.");
  axis.z.reset();
  motion.reset();
  atHome = true;
}

function closeCycle() {
  if (!cycleOpen) return;
  block("G80");
  cycleOpen = false;
  motion.reset();
  axis.x.reset();
  axis.y.reset();
  axis.z.reset();
}

function flushCompensation() {
  if (compensation === "") return;
  block(compensation);
  compensation = "";
}

function checkFeed(value) {
  if (value > property("maxFeed")) error("feed " + value + " mm/min is above the maximum of " + property("maxFeed"));
}

function onProgramStart(program) {
  programOffset = program.workOffset;
  const named = String(program.name).trim();
  const number = /^[0-9]{1,5}$/.test(named) ? Number(named) : property("programNumber");
  if (!(number >= 1 && number <= 99999 && Math.floor(number) === number)) {
    error("programNumber must be a whole number from 1 to 99999, not " + number);
  }
  const smooth = property("smoothness");
  if ([0, 1, 2, 3].indexOf(smooth) < 0) error("smoothness must be 0, 1, 2 or 3");
  write("%");
  const digits = "00000" + number;
  write("O" + digits.slice(digits.length - 5));
  if (!/^[0-9]+$/.test(named)) note(named);
  if (program.comment) note(program.comment);
  block("G00", "G17", "G21", "G40", "G49", "G80", "G90", "G94");
  if (smooth !== 0) block("G187", "P" + smooth);
}

function onOperationStart(op) {
  workOffsetWord = "G" + (53 + programOffset);
  toolChanged = op.tool.number !== tool;
  if (opsStarted > 0 && property("retractBetweenOps") && !toolChanged) retract();
  opsStarted += 1;
  note(op.name + " - T" + op.tool.number + " D" + fmt(op.tool.diameter) + " " + op.tool.kindLabel);
}

function onToolChange(next) {
  closeCycle();
  block("M09");
  block("M05");
  retract();
  if (tool !== 0 && property("optionalStop")) block("M01");
  block("T" + next.number, "M06");
  tool = next.number;
  applyLength = true;
}

function onSpindle(rpm) {
  closeCycle();
  if (rpm > property("maxRpm")) error("spindle speed " + rpm + " is above the machine's " + property("maxRpm") + " rpm");
  block("S" + fmt(rpm, { decimals: 0 }), "M03");
}

function onCoolant(on) {
  if (property("throughSpindle")) block(on ? "M88" : "M89");
  else block(on ? "M08" : "M09");
}

function moveXY(code, m, feedRate) {
  const x = axis.x.format(m.x);
  const y = axis.y.format(m.y);
  if (x === "" && y === "") return;
  // The work offset is named on the first positioning after a retract or tool change.
  const first = workOffsetWord;
  workOffsetWord = "";
  block(motion.format(code), first, x, y, feedRate === undefined ? "" : feed.format(feedRate));
}

function moveZ(code, m, feedRate) {
  if (applyLength) {
    applyLength = false;
    motion.reset();
    block(motion.format(code), "G43", "H" + two(tool), axis.z.force(m.z));
    atHome = false;
    return;
  }
  const z = axis.z.format(m.z);
  if (z === "") return;
  atHome = false;
  block(motion.format(code), z, feedRate === undefined ? "" : feed.format(feedRate));
}

// Never a diagonal rapid: up first when rising, across first otherwise.
function onRapid(m) {
  closeCycle();
  flushCompensation();
  if (m.from && m.z > m.from.z) {
    moveZ("G00", m);
    moveXY("G00", m);
  } else {
    moveXY("G00", m);
    moveZ("G00", m);
  }
}

function onLinear(m) {
  closeCycle();
  if (applyLength) error("a cutting move before the tool length offset was applied");
  checkFeed(m.feed);
  const x = axis.x.format(m.x);
  const y = axis.y.format(m.y);
  const z = axis.z.format(m.z);
  if (x === "" && y === "" && z === "") return;
  const comp = compensation;
  compensation = "";
  atHome = false;
  block(comp, motion.format("G01"), x, y, z, feed.format(m.feed));
}

function onArc(m) {
  closeCycle();
  flushCompensation();
  checkFeed(m.feed);
  // An arc whose end is written like its start would be read as a full circle.
  if (m.from && fmt(m.x) === fmt(m.from.x) && fmt(m.y) === fmt(m.from.y)) {
    onLinear(m);
    return;
  }
  block(
    motion.format(m.ccw ? "G03" : "G02"),
    axis.x.force(m.x),
    axis.y.force(m.y),
    axis.z.format(m.z),
    "I" + fmt(m.i, DECIMAL),
    "J" + fmt(m.j, DECIMAL),
    feed.format(m.feed)
  );
}

// G04 P with a decimal point is seconds; without one the control reads milliseconds.
function onDwell(seconds) {
  closeCycle();
  block("G04", "P" + fmt(seconds, DECIMAL));
  motion.reset();
}

// One block per hole, further holes of the same kind only X and Y. G98 returns to the level the
// tool was at, G99 to the R plane. G84 is rigid tapping: F is pitch times spindle speed.
function onCycle(c) {
  if (!property("cannedCycles")) return false;
  checkFeed(c.feed);
  if (cycleOpen && !c.repeat) closeCycle();
  if (cycleOpen) {
    block(axis.x.format(c.x), axis.y.format(c.y));
    return true;
  }
  if (applyLength || atHome) {
    moveXY("G00", c);
    moveZ("G00", { z: c.clearance });
  }
  const withQ = c.type === "peck" || c.type === "chip_break";
  const withP = (c.type === "dwell" || c.type === "bore") && c.dwell > 0;
  block(
    c.returnToR ? "G99" : "G98",
    "G" + c.gCode,
    axis.x.force(c.x),
    axis.y.force(c.y),
    "Z" + fmt(c.bottom, DECIMAL),
    "R" + fmt(c.retract, DECIMAL),
    withQ ? "Q" + fmt(c.peck, DECIMAL) : "",
    withP ? "P" + fmt(c.dwell, DECIMAL) : "",
    feed.force(c.feed)
  );
  cycleOpen = true;
  return true;
}

// Cutter compensation: D is the number of the tool. Written on the move that follows.
function onCompensation(c) {
  closeCycle();
  flushCompensation();
  if (c.mode === "off") compensation = "G40";
  else compensation = (c.mode === "left" ? "G41" : "G42") + " D" + two(c.d);
}

function onOperationEnd() {
  closeCycle();
  flushCompensation();
}

function onProgramEnd() {
  closeCycle();
  block("M09");
  block("M05");
  retract();
  if (property("homeYAtEnd")) block("G53", "G00", "Y0.");
  block("M30");
  write("%");
}
