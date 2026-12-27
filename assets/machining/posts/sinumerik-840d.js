// Sinumerik 840D mill post for SolidCraft: three axes complete, a fourth (rotary) axis prepared.
// Written for a small mill with a Sinumerik 840D; two dialects (property `dialect`):
//   "siemens"  the Siemens language: G17 G90 G71 G94, G54, T and M6 then D, G41/G42, comments after `;`
//   "iso"      the ISO dialect mode (G291 on, G290 off at the end): G21, T M6 with G43 H, comments in ( )
//
// !!! NOT CHECKED AGAINST A SIEMENS MANUAL OR A MACHINE. !!!
// No Siemens documentation was at hand; every code below is written from the maker's general
// knowledge of the Sinumerik and in its own words. Every line that may differ on the machine is a
// NAMED PROPERTY with a default that is an assumption (listed here). UNCHECKED: Henning must read
// the first program against the 840D, with the SPINDLE OFF, and set the properties to what the
// control takes. The assumptions:
//   1. G71 is millimetres in the Siemens dialect, G21 in the ISO dialect (inch is not offered:
//      the post is declared in millimetres).
//   2. `T<n>` then `M6` then `D1` selects and changes the tool (property `toolFormat`: "number";
//      "name" writes T="NAME" as a tool management with names would take it). D is the CUTTING EDGE of
//      the tool, normally D1 (`dMode`: "one", the default). `dMode: "tool"` writes D<tool number>
//      instead and is right ONLY on a control set to free D numbers (a machine datum). The ISO dialect
//      writes `T<n> M6` and `G43 H<n>`. The host's read-back compares the D of G41/G42 with the tool
//      number: with "one" a compensated program of a tool other than T1 reads back as a deviation.
//   3. Arcs are G2/G3 with I J (incremental from the start); `arcWords` "cr" writes the radius word
//      `CR=` instead (Siemens dialect only; negative for more than half a turn).
//   4. A dwell is `G4 F<seconds>` in the Siemens dialect and `G4 X<seconds>` in the ISO dialect
//      (`dwellWord`).
//   5. The way to the tool change position is `G53 G0 Z0` (and Y0), machine zero as the retracted
//      position (`changePoint`, `changeZ`, `changeY`, `machineCode`: G53, G153 or SUPA; SUPA is not
//      understood by the host's read-back). RISK: whether G53 also cancels the tool length depends on a
//      machine datum ($MN_G53_TOOLCORR) and is not known here. So before the retract the tool offset is
//      cancelled (`cancelToolOffset`, default on): `D0` in the Siemens dialect, `G49` in the ISO dialect.
//      A control that keeps the length under G53 would otherwise run the spindle too high.
//   6. Coolant: M8 on, M9 off; through-spindle water and air have NO on code by default (a comment is
//      written, never a wrong code): set `coolantThroughOn`/`coolantThroughOff` and `coolantAirOn`/
//      `coolantAirOff` if the machine has them. Each has its OWN off code (default M9).
//   7. Cutter radius compensation G41/G42 only where the planner asks for it.
//   8. No canned drilling cycles (CYCLE81 and the others): every hole is single moves. TAPPING is
//      REFUSED by default: single moves do not couple spindle and feed (rigid tapping on the control is
//      G331/G332, UNCHECKED here). `tapWithoutSync: true` writes it as single moves anyway (M4 at the
//      bottom, M3 back up): only with a floating tap holder, and at your own risk.
//   10. WORK OFFSETS: G54 to G57 as such. The 5th and 6th are G505 and G506 in the Siemens dialect (G58
//      and G59 are programmable shifts on the 840D, not settable zeros). In the ISO dialect they stay
//      G58 and G59: UNCLEARED, check against the machine before using offsets 5 and 6.
//   9. Line numbers N only with `lineNumberStep` above 0; the program end is M30.
//
// THE FOURTH AXIS is prepared, not yet used: `rotaryAxis` ("A", the default: the table axis of
// the maker's mill, a classic mill without turning; "B" stays selectable), `rotaryMode` ("positioned" writes `G0 A<angle>`, "cycle800" writes the CYCLE800 line of
// `cycle800Template` (its parameter list is an UNCHECKED ASSUMPTION), "traori" switches the
// orientation transformation on and writes the tool direction as A3 B3 C3). The host has NO event
// for a rotary position yet: the event `onOrientation(o)` below is the place a rotation will arrive,
// built by the agent "solidcraft-rot1"; until it exists nothing here is called, and the shape of
// `o` (here: `o.angle`, degrees) is a guess to be adjusted to what that event hands over. The host's
// read-back of the written text also does not read CYCLE800, T="..." or CR=: with those the program
// is refused by the read-back until the host knows them.

const post = {
  name: "Sinumerik 840D",
  description: "Sinumerik 840D mill, Siemens language or ISO dialect, G17 G90, G54, T M6 D, G41/G42, G2/G3 with I J, single moves instead of cycles, 4th axis prepared. NOT checked against a manual or the machine",
  extension: "mpf",
  units: "mm",
  decimals: 3,
  lineNumbers: null,                   // N numbers are written here (lineNumberStep), not by the host
  comment: { open: "; ", close: "" },  // the Siemens style; the ISO dialect writes ( ) itself
  properties: {
    // "siemens" or "iso".
    dialect: "siemens",
    // ISO dialect only: G291 at the start and G290 at the end switch the control into and out of it.
    isoMode: true,
    // Line numbers: 0 for none, otherwise the step (N10, N20, ...).
    lineNumberStep: 0,
    // The tool call: "number" (T5) or "name" (T="NAME", from the tool's description).
    toolFormat: "number",
    // The cutting edge: "one" (always D1, the default) or "tool" (D<tool number>, also in G41/G42;
    // only for a control with free D numbers).
    dMode: "one",
    // ISO dialect: G43 H<tool> after a tool change.
    toolLengthComp: true,
    // Arc words: "ij" (centre from the start) or "cr" (radius, Siemens dialect only).
    arcWords: "ij",
    // The dwell word: "auto" (F in the Siemens dialect, X in the ISO dialect), "F" or "X"; seconds.
    dwellWord: "auto",
    // Never a diagonal rapid: up first when rising, across first when descending.
    safeRapids: true,
    // The way to the tool change position before each tool change and at the end: "none", "z"
    // (Z only) or "zy" (Z, then Y), written with the machine code and the positions below.
    changePoint: "z",
    machineCode: "G53",
    changeZ: 0,
    changeY: 0,
    // Coolant codes. Through-spindle water and air: "" writes a comment instead of a code.
    coolantOn: "M8",
    coolantOff: "M9",
    coolantThroughOn: "",
    coolantThroughOff: "M9",
    coolantAirOn: "",
    coolantAirOff: "M9",
    // Cancel the tool offset before the retract to the change position (see assumption 5).
    cancelToolOffset: true,
    // Tapping as single moves without synchronisation (assumption 8): refused unless true.
    tapWithoutSync: false,
    // The fourth axis (prepared): its letter, and how a rotation is written.
    rotaryAxis: "A",
    rotaryMode: "positioned",
    // The CYCLE800 line: {a} is the angle when the axis is A (else 0), {b} when it is B, {angle} always.
    // UNCHECKED: the parameter list is the maker's recollection of CYCLE800, not the manual's.
    cycle800Template: "CYCLE800(1,\"TABLE\",100000,57,0,0,0,{a},{b},0,0,0,0,-1,100,1)",
    // traori: the code that switches the orientation transformation on, and off again.
    traoriOn: "TRAORI(1)",
    traoriOff: "TRAFOOF",
  },
};

const motion = modal("G");
const axis = { x: modal("X"), y: modal("Y"), z: modal("Z") };
const feed = modal("F", { decimals: 1 });
let number = 0;
let iso = false;
let rotaryUsed = false;
let traoriOn = false;
let rotaryAllowed = true;

function choice(name, allowed) {
  const v = property(name);
  if (allowed.indexOf(v) < 0) error(name + " must be one of " + allowed.join(", ") + ", not " + v);
  return v;
}

// A code that is written as it is (an M code, a G code, TRAORI(1)): only letters, digits and a
// few signs, so that a property cannot write a whole second program.
function code(name, allowEmpty) {
  const v = property(name);
  if (allowEmpty && v === "") return "";
  if (typeof v !== "string" || !/^[A-Z][A-Z0-9_]{0,12}(\([0-9A-Z,.\-"_ ]{0,40}\))?$/.test(v)) error(name + " is not a plain code: " + v);
  return v;
}

function blk() {
  let any = false;
  for (let i = 0; i < arguments.length; i++) if (arguments[i] !== "" && arguments[i] !== undefined && arguments[i] !== null && arguments[i] !== false) any = true;
  if (!any) return;
  const step = property("lineNumberStep");
  if (step > 0) {
    number += step;
    block.apply(null, ["N" + number].concat(Array.prototype.slice.call(arguments)));
  } else {
    block.apply(null, arguments);
  }
}

// A comment in the dialect's style, made safe the way the host does it: no delimiters inside,
// printable ASCII only, at most 120 characters.
function note(text) {
  let t = String(text).replace(/[();]/g, "").replace(/[^\x20-\x7e]/g, "?").slice(0, 120);
  write(iso ? "(" + t + ")" : "; " + t);
}

function resetModal() {
  motion.reset();
  feed.reset();
  axis.x.reset();
  axis.y.reset();
  axis.z.reset();
}

function toChangePoint() {
  const mode = property("changePoint");
  if (mode === "none") return;
  const g53 = code("machineCode", false);
  if (property("cancelToolOffset")) blk(iso ? "G49" : "D0");
  blk(g53, "G0", "Z" + fmt(property("changeZ")));
  if (mode === "zy") blk(g53, "G0", "Y" + fmt(property("changeY")));
  resetModal();
}

function toolName(tool) {
  const base = tool.description && String(tool.description).length > 0 ? tool.description : tool.kindLabel + " D" + fmt(tool.diameter);
  const clean = String(base).toUpperCase().replace(/[^A-Z0-9]+/g, "_").replace(/^_+|_+$/g, "").slice(0, 31);
  return clean.length > 0 ? clean : "TOOL" + tool.number;
}

function onProgramStart(program) {
  choice("dialect", ["siemens", "iso"]);
  choice("toolFormat", ["number", "name"]);
  choice("dMode", ["tool", "one"]);
  choice("arcWords", ["ij", "cr"]);
  choice("dwellWord", ["auto", "F", "X"]);
  choice("changePoint", ["none", "z", "zy"]);
  choice("machineCode", ["G53", "G153", "SUPA"]);
  choice("rotaryAxis", ["A", "B"]);
  choice("rotaryMode", ["positioned", "cycle800", "traori"]);
  code("coolantOn", false);
  code("coolantOff", false);
  code("coolantThroughOn", true);
  code("coolantAirOn", true);
  code("coolantThroughOff", false);
  code("coolantAirOff", false);
  const step = property("lineNumberStep");
  if (typeof step !== "number" || step < 0 || step !== Math.floor(step)) error("lineNumberStep must be 0 or a whole number");
  iso = property("dialect") === "iso";
  if (iso && property("arcWords") === "cr") error("arcWords cr is not available in the ISO dialect");
  if (iso && property("toolFormat") === "name") error("toolFormat name is not available in the ISO dialect");
  const template = property("cycle800Template");
  if (typeof template !== "string" || !/^CYCLE800\([0-9A-Za-z,.\-"_ {}]{0,120}\)$/.test(template) || template.replace(/\{(a|b|angle)\}/g, "").indexOf("{") >= 0) {
    error("cycle800Template must be CYCLE800(...) with only {a}, {b} and {angle} as placeholders");
  }
  number = 0;
  currentTool = null;
  rotaryUsed = false;
  traoriOn = false;
  // Only a machine that says it has no rotary axis refuses a rotation; no machine means no refusal.
  rotaryAllowed = !(program.machine && program.machine.rotaryAxes.length === 0);
  note(program.name);
  if (program.comment) note(program.comment);
  note("Sinumerik 840D post: NOT checked against a manual, first run with the spindle off");
  if (iso) {
    if (property("isoMode")) blk("G291");
    blk("G17", "G21", "G40", "G49", "G80", "G90", "G94");
  } else {
    blk("G17", "G90", "G71", "G94", "G40");
  }
  // 5 and 6 are G505 and G506 in the Siemens dialect (G58 and G59 are shifts there).
  const wo = program.workOffset;
  blk(!iso && wo >= 5 ? "G50" + wo : "G" + (53 + wo));
}

function onOperationStart(op) {
  note(op.name + ": T" + op.tool.number + " D" + fmt(op.tool.diameter) + " " + op.tool.kindLabel);
}

let currentTool = null;

// The tool's edge (Siemens) or length offset (ISO), selected after a tool call and after a retract
// that cancelled it.
function selectEdge(tool) {
  if (iso) {
    if (property("toolLengthComp")) blk("G43", "H" + tool.number);
  } else {
    blk("D" + (property("dMode") === "one" ? 1 : tool.number));
  }
}

// The coolant is switched off by the host before this (onCoolant with its own off code).
function onToolChange(tool) {
  blk("M5");
  toChangePoint();
  const station = property("toolFormat") === "name" ? "T=\"" + toolName(tool) + "\"" : "T" + tool.number;
  blk(station, "M6");
  currentTool = tool;
  selectEdge(tool);
}

function onSpindle(rpm) {
  blk("S" + fmt(rpm, { decimals: 0 }), "M3");
}

// A tap written as single blocks turns the spindle round at the bottom (M4) and back (M3).
function onSpindleReverse(reverse) {
  if (!property("tapWithoutSync")) error("tapping is refused: single moves do not couple spindle and feed, rigid tapping (G331/G332) is not checked in this post; set tapWithoutSync only with a floating tap holder");
  blk("M5");
  blk(reverse ? "M4" : "M3");
}

function onCoolant(on, op, mode) {
  if (!on) blk(code(mode === "water_through" ? "coolantThroughOff" : mode === "air" ? "coolantAirOff" : "coolantOff", false));
  else if (mode === "water") blk(code("coolantOn", false));
  else if (mode === "water_through" && code("coolantThroughOn", true) !== "") blk(code("coolantThroughOn", true));
  else if (mode === "air" && code("coolantAirOn", true) !== "") blk(code("coolantAirOn", true));
  else note("coolant " + mode + " has no code set in this post: switch it by hand");
}

// One G0/G1 block with the axes that changed; nothing if none changed.
function moveAxes(g, m, xy, withZ, feedRate) {
  const x = xy ? axis.x.format(m.x) : "";
  const y = xy ? axis.y.format(m.y) : "";
  const z = withZ ? axis.z.format(m.z) : "";
  if (x === "" && y === "" && z === "") return;
  blk(motion.format(g), x, y, z, feedRate === undefined ? "" : feed.format(feedRate));
}

function onRapid(m) {
  if (!property("safeRapids")) return moveAxes(0, m, true, true);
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
  // An arc whose end is written the same as its start would be read as a full circle: write a line.
  if (m.from && fmt(m.x) === fmt(m.from.x) && fmt(m.y) === fmt(m.from.y)) return onLinear(m);
  let centre;
  if (property("arcWords") === "cr") {
    // The radius is negative for an arc of more than half a turn.
    const r = Math.sqrt(m.i * m.i + m.j * m.j);
    centre = ["CR=" + fmt(Math.abs(m.sweep) > Math.PI ? -r : r)];
  } else {
    centre = ["I" + fmt(m.i), "J" + fmt(m.j)];
  }
  blk.apply(null, [motion.format(m.ccw ? 3 : 2), axis.x.force(m.x), axis.y.force(m.y), axis.z.format(m.z)].concat(centre, [feed.format(m.feed)]));
}

function onDwell(seconds) {
  const word = property("dwellWord") === "auto" ? (iso ? "X" : "F") : property("dwellWord");
  blk("G4", word + fmt(seconds, { decimals: 3 }));
}

// Cutter radius compensation: G41 (tool left of the programmed path), G42 (right), G40 (off).
// `d` is the tool's number, the cutting edge when dMode is "tool".
function onCompensation(c) {
  if (c.mode === "off") blk("G40");
  else blk(c.mode === "left" ? "G41" : "G42", "D" + (property("dMode") === "one" ? 1 : c.d));
}

// THE FOURTH AXIS, prepared. The host gives no event for a rotation yet: when the agent that builds
// `onOrientation` is done, this function is its writer. `o.angle` in degrees is a GUESS at its shape.
function onOrientation(o) {
  if (!rotaryAllowed) error("the machine has no rotary axis");
  if (typeof o.angle !== "number" || !isFinite(o.angle)) error("a rotation needs an angle in degrees");
  rotaryUsed = true;
  // Clear the tool first; the retract cancels the tool offset, so select it again after the turn.
  toChangePoint();
  const letter = property("rotaryAxis");
  const mode = property("rotaryMode");
  if (mode === "positioned") {
    blk("G0", letter + fmt(o.angle));
  } else if (mode === "cycle800") {
    const a = letter === "A" ? o.angle : 0;
    const b = letter === "B" ? o.angle : 0;
    blk(property("cycle800Template").replace("{a}", fmt(a)).replace("{b}", fmt(b)).replace("{angle}", fmt(o.angle)));
  } else {
    if (!traoriOn) {
      blk(code("traoriOn", false));
      traoriOn = true;
    }
    // The tool direction after a turn about X (A) or Y (B); the sign of the turn is an assumption.
    const t = o.angle * Math.PI / 180;
    const s = Math.sin(t);
    const c = Math.cos(t);
    blk("A3=" + fmt(letter === "A" ? 0 : s), "B3=" + fmt(letter === "A" ? -s : 0), "C3=" + fmt(c));
  }
  if (currentTool) selectEdge(currentTool);
  resetModal();
}

function onProgramEnd() {
  blk("M5");
  // First clear in Z, only then turn the rotary axis back (the tool must not hit the part).
  toChangePoint();
  if (rotaryUsed) {
    if (property("rotaryMode") === "traori") blk(code("traoriOff", false));
    else if (property("rotaryMode") === "cycle800") blk(property("cycle800Template").replace("{a}", "0").replace("{b}", "0").replace("{angle}", "0"));
    else blk("G0", property("rotaryAxis") + "0");
  }
  if (iso && property("isoMode")) blk("G290");
  blk("M30");
}
