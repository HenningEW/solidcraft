# Writing a post

A post turns a SolidCraft CAM program (tools, moves, spindle, coolant, orientations, cycles)
into the text one controller reads. This page is a guide for people who write or adapt posts
for [the CAM in this fork](cam.md). The complete API reference is
[`crates/machining-js/README.md`](../crates/machining-js/README.md); this page does not copy it,
it shows how the parts fit together. For the events added later (`onTechnology`,
`onDrivenSpeed`, `onSpindleReverse`) the reference in the crate's source documentation
(`crates/machining-js/src/lib.rs`) is the newer one.

## The principle

The CAM core is control-neutral. It plans paths and hands the post a program: operations, each
with a tool, speed, coolant and a list of moves. The post knows the dialect: which word starts a
tool change, how an arc is written, whether the control has canned cycles. When a control is
new to SolidCraft, a new post is the whole job, not a change to the program.

After the post has written its text, the host reads the text back and holds it against the tool
paths (see [read-back](cam.md#simulation-and-checks)). A post that writes wrong coordinates is
refused. The read-back understands absolute `G0` to `G3` with `X Y Z I J F`, `G4`, the unit
codes and the usual canned cycles; words it does not know (`T`, `M`, `S`, `H`, `N`, comments)
are skipped. Keep the motion blocks in that dialect and write everything else as you like.

## Where posts live

Posts are plain `.js` files, read and interpreted every time G-code is made. **Editing a post
needs no rebuild and no restart of the build**: save the file and post again.

- The shipped posts are in [`assets/machining/posts/`](../assets/machining/posts/).
- The posts folder is `posts` in SolidCraft's settings folder:
  - Linux: `~/.local/share/solidcraft/posts` (or `$XDG_DATA_HOME/solidcraft/posts`)
  - macOS: `~/Library/Application Support/SolidCraft/posts`
  - Windows: `%APPDATA%\SolidCraft\data\posts`
  - `SOLIDCRAFT_SETTINGS_DIR` moves the whole settings folder.
- When the folder is missing or holds no `.js` file, the shipped posts are copied there on first
  use. A file that is already there is never overwritten, so **a newer shipped post does not
  replace your copy**: copy it over yourself.
- `machining.posts.list` lists the folder, with each post's name, description and extension, or
  the error that keeps a file from loading.

Start by copying the shipped post closest to your control and rename it.

## The shape of a post

```js
const post = {
  name: "My post",                     // required
  description: "What it is for",
  extension: "nc",
  units: "mm",                         // required: "mm" or "inch"
  decimals: 3,
  comment: { open: "(", close: ")" },
  properties: { toolLengthComp: true }, // options with defaults, overridable per call
};

const motion = modal("G");
const x = modal("X"), y = modal("Y"), z = modal("Z");
const feed = modal("F", { decimals: 1 });

function onProgramStart(program) { comment(program.name); block("G21", "G90", "G17"); }
function onToolChange(tool)      { block("T" + tool.number, "M6"); }
function onSpindle(rpm)          { block("S" + fmt(rpm, { decimals: 0 }), "M3"); }
function onRapid(m)  { block(motion.format(0), x.format(m.x), y.format(m.y), z.format(m.z)); }
function onLinear(m) { block(motion.format(1), x.format(m.x), y.format(m.y), z.format(m.z), feed.format(m.feed)); }
function onProgramEnd() { block("M5"); block("M30"); }
```

`onRapid` and `onLinear` are required. A move with no handler (an arc with no `onArc`) is an
error, never silently dropped. A complete post with inch units, arcs and line numbers is the
example at the end of the crate README.

## Events

The host calls them in this order. Define the ones you need.

| Event | When |
|---|---|
| `onProgramStart(program)` | once, first |
| `onTechnology(t, op)` | only for a post with `technologies: ["milling", "turning"]`, when the program goes from one technology to the other |
| `onOperationStart(op)` | each operation; every `modal()` is reset just before |
| `onToolChange(tool, op)` | the tool differs from the one in use (always for the first operation) |
| `onSpindle(rpm, op)` | the speed changes, and after every tool change |
| `onSpindleCss(c, op)` | lathe: constant surface speed |
| `onCoolant(on, op, mode)` | the coolant state changes; also off before a tool change and at the end |
| `onOrientation(o, op)` | rotary angles change (3+2) |
| `onDrivenStart(d, op)`, `onDrivenSpeed(rpm, op)`, `onDrivenEnd(d, op)` | around an operation with a driven (live) tool on a lathe |
| `onCompensation(c)` | cutter radius compensation changes |
| `onCycle(cycle)` | one drilling cycle (hole); return `false` to get plain moves instead |
| `onRapid`, `onLinear`, `onArc`, `onTurnArc`, `onThread`, `onDwell` | moves |
| `onSpindleReverse(reverse, op)` | a tap written as single blocks |
| `onOperationEnd(op)`, `onProgramEnd(program)` | ends |

Data: lengths, coordinates and feeds arrive in the post's units (feeds per minute; on a lathe
per revolution); angles are radians. `program.machine` tells what the machine can do: its
technologies, rotary axes, lathe capabilities and spindle limit. A number the machine record
does not have is `undefined`.

## Properties

`post.properties` declares options (text, number or true/false) with defaults. The user
overrides them per call (`properties` of `machining.post`), and the post reads them with
`property(name)`. Use them for everything a machinist is likely to change: the tool-change
position, whether tool length compensation is written, the dialect.

## Examples from the shipped posts

- **Modal words, plain mill:** [`linuxcnc.js`](../assets/machining/posts/linuxcnc.js) is the
  shortest complete mill post. Its header shows how it handles 3+2 and TCP.
- **Rotary axes:** `onOrientation(o, op)` receives `o.changes`, the axes that turn
  (`{ axis, degrees, direction, kind }`, names and number from the machine, never from the
  post), and `o.reset` when the plane goes back to the setup's own. The shipped mill posts
  retract first (property `rotaryRetract`) and then write `G0 A..` with the angle as an axis
  word, which lets the read-back check every angle. A control that takes a plane command
  instead reads `o.x`, `o.y`, `o.z`, `o.origin` and `o.pivot`.
- **Another dialect:** [`sinumerik-840d.js`](../assets/machining/posts/sinumerik-840d.js) writes
  the Siemens language or an ISO dialect from one property (`dialect`), with its assumptions
  listed in the file header.
- **Canned cycles:** `onCycle(c)` in [`haas.js`](../assets/machining/posts/haas.js) writes
  `G81` and friends from `c.type`, `c.x`, `c.y`, `c.retract`, `c.bottom`; end an open cycle
  in every other event and in `onOperationEnd`.
- **Lathe:** [`haas-lathe.js`](../assets/machining/posts/haas-lathe.js) has `lathe: true`; a
  turning move has `x` as the radius, which the post doubles for diameter programming
  (property `diameterProgramming`); feeds are per revolution.
- **Driven tools:** the same file's `onDrivenStart` stops the main spindle, selects the plane
  and starts the live tool; `onDrivenSpeed` changes its speed without ever calling
  `onSpindle`, which would start the main spindle; `onDrivenEnd` undoes it.
- **Mixed programs:** a post that lists both technologies must define `onTechnology`. Before
  it the host switches the coolant off. The post moves clear, stops the old spindle and
  switches the control's mode. Then the host forgets the remembered tool, speed and all
  `modal()` values. No shipped post writes mixed programs yet; the lathe posts are the model
  for the turning half.

## Testing a post

1. Put the post in the posts folder (or pass its path as `post`, or its text as `source`).
2. Make a setup with a few operations, in a design or a script (see
   [driving it from the command line](cam.md#driving-it-from-the-command-line-scripts-and-agents)):

   ```json
   {"commands": [
     {"command": "machining.posts.list", "params": {}},
     {"command": "machining.post", "params": {"setup": "Setup 1", "post": "my-post",
        "properties": {"toolLengthComp": false}}}
   ]}
   ```

   ```sh
   solidcraft-cli run post-test.json --in part.sc --results
   ```

3. Read the `code` in the result and the `readback`. A post that fails to load shows its error
   in `machining.posts.list`; a mismatch is reported by `machining.post`.
4. Run it in the air first: spindle off, tool far from the work, single-block mode.

A post is deterministic: `Math.random()` is a fixed sequence and `Date.now()` is `0`, so one
program gives one text. It cannot read files, the network or the clock, and it runs under hard
limits (source size, output size, loop iterations, an instruction budget); a post that exceeds
them fails with an error instead of hanging the app. Everything it writes is printable ASCII.

## Notes

- If you declare `"inch"`, the post must write the inch code itself; the read-back reads the
  unit from the text.
- A modal word is compared as written: with three decimals, `1.0004` after `1` writes nothing.
- An arc whose end rounds to its start would be read as a full circle: write it as a line.
- Say in the post header what you assumed about the control and what you did not check. Posts
  for controls that nobody has run are marked as such in this fork, and yours should be too.
