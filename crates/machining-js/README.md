# solidcraft-machining-js

JavaScript post processors for SolidCraft CAM. A post is a small script that turns a toolpath
program into the text a controller reads. The scripts run in a sandboxed [Boa] interpreter with no
access to files, network, clock or randomness, under hard limits: a buggy or malicious post fails
with an error, it does not crash or hang the app.

The API is SolidCraft's own. No post is compiled into the program: a post is a `.js` file that is
read and interpreted again every time G-code is made, so editing a post needs no rebuild. Two
reference posts ship as files in [`assets/machining/posts/`](../../assets/machining/posts/)
(`linuxcnc.js`, `grbl.js`); copy and adapt them.

## Where posts live

- The posts folder is `posts` in SolidCraft's settings folder (the folder that holds
  `machining-tools.json`; `SOLIDCRAFT_SETTINGS_DIR` moves it). When the folder is missing or holds no
  `.js` file, the posts that ship with SolidCraft (`share/solidcraft/posts` of the install) are copied
  into it on first use. A file that is already there is never overwritten.
- `machining.post` takes `post`: a file name (`linuxcnc` reads `linuxcnc.js` in the posts folder) or
  the path of a `.js` file, and `posts_dir` to read from another folder. Without `post` it uses the
  setup's post, else its machine's post, else `linuxcnc`. `source` is the text of a script instead.
  `properties` override the defaults of the script's options. Every result is read back and held
  against the toolpaths, so a post that writes the wrong coordinates is refused.
- `machining.posts.list` lists the files: name, path, and the script's own `name`, `description` and
  `extension` (or the error that keeps it from loading), and the folder.

From Rust: `JsPost::load(&source)?` parses and checks a script, `post.encode(&program)?` writes it in a
fresh sandbox, and `readback(&code.text, &program, &post.readback_post())?` checks the result.

## The `post` object

```js
const post = {
  name: "My post",                      // required
  description: "What it is for",               // optional; shown in the post list
  extension: "nc",                      // 1 to 8 letters or digits (default "nc")
  units: "mm",                          // required: "mm" or "inch"
  decimals: 3,                          // default decimals of fmt(), and the readback precision (0 to 6)
  lineNumbers: null,                    // or { start: 10, step: 10 }
  comment: { open: "(", close: ")" },   // or { open: "; ", close: "" }, or null for no comments
  properties: { toolLengthComp: true }, // options and their defaults: text, number or true/false
};
```

## Events

Define the ones you need. `onRapid` and `onLinear` are required. The host calls them in this order:

| event | called |
|---|---|
| `onProgramStart(program)` | once, first |
| `onOperationStart(op)` | at the start of each operation; every `modal()` value is reset just before |
| `onToolChange(tool, op)` | when the tool differs from the one in use (always for the first operation); an active coolant is switched off first |
| `onSpindle(rpm, op)` | when the speed differs from the current one, and after every tool change |
| `onCoolant(on, op, mode)` | when the operation's coolant differs from the current state (a change of kind switches the old one off first; `mode` is `"water"`, `"water_through"`, `"air"`, `"air_through"`, `"high_pressure"` or `"high_pressure_through"`), and with `on == false` before a tool change and at program end |
| `onRapid(move)`, `onLinear(move)`, `onArc(move)` | for each move |
| `onDwell(seconds)` | for each dwell |
| `onCompensation(c)` | when the controller's cutter radius compensation changes: `c` is `{ mode: "left" (G41) \| "right" (G42) \| "off" (G40), d: tool number, from }`; a post without it refuses a program that asks for compensation |
| `onCycle(cycle)` | for each drilling cycle (one hole), in place of its plain moves; see Canned cycles |
| `onOperationEnd(op)` | at the end of each operation |
| `onProgramEnd(program)` | once, last |

A move without a handler (an arc, but no `onArc`) is an error, never silently dropped. An
`onSpindle` or `onCoolant` you do not define writes nothing.

## Lathe posts

A post with `lathe: true` (and `feedDecimals`, default 4) writes turning operations and only those; every other post
refuses them, and a lathe post refuses milling operations. A turning move has `x` as the **radius** (the post
doubles it for diameter programming) and `y` 0. Feeds are mm per revolution (inch: inch per revolution). Events:

| event | called |
|---|---|
| `onSpindleCss(c, op)` | when an operation runs at constant surface speed (G96): `c` is `{ speed, speedMetric, limit }` (`speed` in m/min, in feet per minute in an inch program; `limit` the highest rev/min, always set: the post must write it, e.g. `G50 S`). Instead of `onSpindle` for that operation |
| `onSpindle(rpm, op)` | as before, for a fixed speed (G97): threads, drills, machines without G96 |
| `onToolChange(tool, op)` | as before; `tool.turret`, `tool.station`, `tool.offsetX`, `tool.offsetZ` say where the tool sits (T0101) |
| `onTurnArc(m)` | an arc in the X-Z plane: `m.x`, `m.z`, `m.i` (radius distance from the start to the centre), `m.k` (along Z), `m.ccw` (the sense of increasing angle from +X towards +Z, which is **G2** with Z to the right and X up), `m.feed` |
| `onThread(m)` | one pass of a thread: `m.x`, `m.z`, `m.lead` (mm per revolution), written as `G32 X Z F` (single blocks) |

`op.lathe` is `{ css, speed, rpmLimit }` for a turning operation. The read-back needs to know how X is written: it reads
the property `diameterProgramming` (default true) of the lathe post. A machine that cannot turn, or has no constant
surface speed where an operation asks for it, is refused. A multi-start thread is shifted along Z by the planner, so no
start angle is written. The tool nose radius is already in the path: no G41/G42.

Shipped lathe posts: `haas-lathe.js` (after the Haas NGC lathe manual) and `sinumerik-iso-turn.js` (Sinumerik ISO
dialect, no ShopTurn). **The Sinumerik post is NOT checked against a Siemens manual**; its codes are the common Fanuc-T
ones as properties with named defaults, to be checked on the machine with the spindle off.

## Canned cycles

A drilling operation (drill, tap) hands the post one cycle per hole besides its plain moves. A post
opts in by defining `onCycle(c)`. It writes the hole, and the host then skips the hole's plain moves.
Returning `false` from `onCycle` (or not defining it) leaves the hole to `onRapid`, `onLinear` and
`onDwell`: that is how a controller without canned cycles gets plain G0/G1 moves.

`c` is `{ type, gCode, x, y, clearance, retract, top, bottom, peck, retractAmount, dwell, feed, pitch,
returnToR, endZ, repeat, from }`:

| field | meaning |
|---|---|
| `type` | `"drill"` (G81), `"dwell"` (G82), `"peck"` (G83), `"chip_break"` (G73), `"tap"` (G84), `"bore"` (G85); `gCode` is the RS-274 number |
| `x`, `y` | the hole |
| `clearance` | level the tool travels at (G98 returns here); `retract`: the R plane; `top`: top of the hole; `bottom`: final Z of the tool tip |
| `peck`, `retractAmount` | depth of one peck and the chip-break lift (0 when unused) |
| `dwell` | seconds at the bottom; `feed`: units/min (tapping: pitch times speed); `pitch`: tap pitch or `null` |
| `returnToR` | G99 instead of G98; `endZ` is the level after the hole |
| `repeat` | same settings as the hole directly before: write only the new X and Y |
| `from` | position before the hole, or `null` |

The post is responsible for cancelling an open cycle (`G80`) before any other motion and at the end of
the operation. The readback expands `G73`, `G81` to `G85` with `G98`/`G99` the same way the host
expands them to plain moves, so a cycle written wrongly is caught like any other move.

## Data

The host converts everything to the post's units before it calls an event: lengths, coordinates and
feeds (units per minute). Angles are radians.

- `program`: `{ name, comment, workOffset (1 to 6, for G54 to G59), operationCount, units }`: the
  setup's program name or number and program comment (`comment` is `""` when there is none); write
  them in `onProgramStart`
- `program.machine` (only when the setup has a machine): `{ id, name, controller (when set), technologies: { milling, turning, cutting, printing }, rotaryAxes, maxSpindleRpm, toolPositions, travel: { x, y, z }, lathe: { drivenTools, cAxis, yAxis, subSpindle, tailstock, constantSurfaceSpeed, turrets, stationsPerTurret, subSpindleMaxRpm, cssRpmLimit } }`: what the machine can do, from the machine list (or the design's copy of it). Lengths are in the post's units; a number the machine record does not have is `undefined`. `lathe` is all off (0, `false`) unless the machine turns (`technologies.turning`) and has the abilities ticked.
- `op`: `{ index, name, tool, previousTool (number or null), spindleRpm, coolant (true unless off), coolantMode ("off" or the kinds above) }`
- `tool`: `{ number, kind ("flat_endmill", "ball_endmill", "drill", ..., "turning_tool", "grooving_tool", "parting_tool", "thread_turning_tool"), kindLabel, diameter, fluteLength, flutes, description }`; a turning tool also has `turning`: `{ insertCode, insertShape, clearance, edgeLength, thickness, cornerRadius, insertMaterial, coating, holderStyle, hand, approachAngle, tipOrientation (1 to 9), internal, minBore, grooveWidth, threadProfile, maxCutDepth }` (only what is set); any tool can have `turret`, `station`, `offsetX` and `offsetZ` (its place on a lathe), only when set
- `move`: `{ type, x, y, z, from, feed }`. `x, y, z` is the absolute target, `from` the position
  before it as `{ x, y, z }` (`null` for the first move of an operation), `feed` is `null` for a rapid.
  An arc adds `cx, cy` (absolute centre), `i, j` (centre relative to the start), `ccw`, `sweep`
  (signed radians) and `plane` (`"XY"`); a helix has a `z` different from `from.z`.

## Host functions

| function | what it does |
|---|---|
| `write(text)` | one raw line (a text with line breaks is several lines); no line number |
| `block(...words)` | one block of the words that are not empty, `null`, `undefined` or `false`, joined by single spaces; an `N` number first when `lineNumbers` is set; nothing if no word is left |
| `comment(text)` | a comment in the post's style. The style's delimiters are removed from the text, line breaks and non-ASCII characters become `?`, text is cut at 120 characters |
| `fmt(value, options)` | the number as a string. Options: `decimals` (default `post.decimals`), `trailingZeros` (false), `forceSign` (false), `forceDecimal` (false, writes `5.`). `-0` is `0`. Anything but a finite number is an error |
| `modal(prefix, options)` | `{ format(v), force(v), reset() }`. `format` gives `prefix + fmt(v, options)`, or `""` when the written value is the same as the last one; `force` always writes; `reset` forgets. A string value is compared and written as it is |
| `property(name)` | the option's value: the user's if given, else the default in `post.properties` |
| `error(message)` | stops the run with `message` |

Everything written is printable ASCII (a tab becomes a space, anything else a `?`).

## Limits and determinism

`Math.random()` is a fixed sequence, `Date.now()` is `0` and `Date()` cannot be called without
`new`, so one program gives one text. The limits (see `Limits`): source 1 MiB, output 64 MiB and two
million lines, 5 million loop iterations per function call, 128 nested calls, and an instruction
budget for the whole run (about 1.5 billion Boa cost units; roughly 30 seconds of Boa time, or 400 000
moves with the bundled posts). Boa has no wall clock interrupt, so that budget is the guard
against runaway scripts; it counts inside loops and inside recursion. Known gaps:

- Boa has no memory limit. `String.prototype.repeat`, `padStart` and `padEnd` are capped, but a
  script can still build large strings by doubling them in a loop.
- `forEach`, `map`, `filter`, `some`, `every`, `find`, `findIndex` and `reduce` are replaced by
  plain JavaScript so their callbacks are metered (they ignore `thisArg`). Callbacks that Boa's other
  built-ins run (a `sort` comparator, a `replace` function, a getter read by `JSON.stringify`) are
  not metered.

## Example

A complete post for a controller that wants `;` comments, line numbers and inch units:

```js
const post = {
  name: "Example inch",
  description: "Absolute G-code in inches with N numbers",
  extension: "nc",
  units: "inch",
  decimals: 4,
  lineNumbers: { start: 10, step: 10 },
  comment: { open: "; ", close: "" },
  properties: { coolant: true },
};

const motion = modal("G");
const x = modal("X"), y = modal("Y"), z = modal("Z");
const feed = modal("F", { decimals: 2 });

function onProgramStart(program) {
  comment(program.name);
  block("G20", "G90", "G17", "G" + (53 + program.workOffset));
}
function onToolChange(tool) {
  block("T" + tool.number, "M6");
}
function onSpindle(rpm) {
  block("S" + fmt(rpm, { decimals: 0 }), "M3");
}
function onCoolant(on) {
  if (property("coolant")) block(on ? "M8" : "M9");
}
function onRapid(m) {
  block(motion.format(0), x.format(m.x), y.format(m.y), z.format(m.z));
}
function onLinear(m) {
  block(motion.format(1), x.format(m.x), y.format(m.y), z.format(m.z), feed.format(m.feed));
}
function onArc(m) {
  block(motion.format(m.ccw ? 3 : 2), x.force(m.x), y.force(m.y), z.format(m.z),
        "I" + fmt(m.i), "J" + fmt(m.j), feed.format(m.feed));
}
function onDwell(seconds) {
  block("G4", "P" + fmt(seconds));
}
function onProgramEnd() {
  block("M5");
  block("M30");
}
```

Notes for writing a post:

- Units: if you declare `"inch"`, the post must write the inch code itself (`G20`), because the
  readback reads the units from the text.
- The readback understands absolute `G0` to `G3` with `X Y Z I J F`, `G4 P` and `G20`/`G21`; `G91`
  is refused. Other words (`T`, `M`, `S`, `H`, `N`, comments in `(...)` or after `;`) are skipped.
- A modal word is compared as written: with three decimals, `1.0004` after `1` writes nothing.
- An arc whose end rounds to its start would be read as a full circle: write it as a line, as the
  bundled posts do.
- Controllers with other dialects (`;` comments, `T="name"`, `CYCLE81(...)` lines, `G18`) are
  written with `write`/`block` and `comment: { open: "; ", close: "" }`; the readback only needs the
  motion blocks to stay in the dialect above.

[Boa]: https://boajs.dev
