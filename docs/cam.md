# CAM in this fork

This fork of SolidCraft adds a manufacturing (CAM) workspace: setups, tool paths, a
simulation and machine code for milling, turning and rotary axes. It is not part of
upstream SolidCraft. Upstream is [tangency-labs/solidcraft](https://github.com/tangency-labs/solidcraft);
the CAM work is developed here by HenningEW and rebased on upstream from time to time.

**Status: experimental.** Read [Status and limits](#status-and-limits) before you cut anything
with the output.

<!-- screenshot: the Manufacture workspace on a milled part: browser tree with a setup and its operations, tool paths in the 3D view, ribbon tab CAM MILLING -->

## Contents

- [What it does](#what-it-does)
- [The workspace](#the-workspace)
- [Libraries: machines, tools, materials](#libraries-machines-tools-materials)
- [Operations](#operations)
- [Rotary axes (3+2)](#rotary-axes-32)
- [Milling on a lathe](#milling-on-a-lathe)
- [Simulation and checks](#simulation-and-checks)
- [Posts: from tool path to G-code](#posts-from-tool-path-to-g-code)
- [Driving it from the command line, scripts and agents](#driving-it-from-the-command-line-scripts-and-agents)
- [Status and limits](#status-and-limits)
- [Planned](#planned)

## What it does

| Technology | What is there |
|---|---|
| Milling | 2D contour, 2D pocket, roughing (2D and 3D with rest material), face milling, chamfer, drilling, tapping, thread milling |
| Turning | facing, roughing, finishing, grooving, parting off, drilling, threading; constant surface speed, feed per revolution, tool nose radius already in the path |
| 3+2 | each milling operation can work in its own tilted plane; the machine's rotary axes are described freely (name, direction vector, offset, limits, table or head) |
| Milling on a lathe | milling operations on the end face or a side plane of a turned part with driven (live) tools, using the C axis |
| Polar output | an end-face path written as a radius and a C angle, for machines that can run it |

Every action is a `machining.*` command, so the buttons, the CLI, scripts and MCP agents do
exactly the same thing (see [below](#driving-it-from-the-command-line-scripts-and-agents)).

## The workspace

Open **Manufacture** from the workspace switcher. It has one ribbon tab per technology,
**CAM MILLING** and **CAM TURNING**. Every tab is laid out the same way, left to right:

| Group | Milling tab | Turning tab |
|---|---|---|
| Setup | Setup | Setup |
| Operations | 2D (roughing, face, contour, pocket, chamfer), Drilling (drill, thread) | Turning (face, rough, finish, groove, part), Holes (drill, thread) |
| Simulation | Simulation | Simulation |
| Output | Post process | Post process |
| Libraries | Tools, Machines, Materials | Tools, Machines, Materials |

<!-- screenshot: the CAM TURNING ribbon tab with all groups visible -->

A **setup** holds the work coordinate system (zero point, tool axis, optionally picked from
model faces and edges), the stock, how the workpiece is held (chuck, collet, center, vise),
the workpiece material and hardness, the machine and the post. The **browser** lists setups and
their operations; each operation shows its estimated time and can be hidden, moved or deleted.
Tool paths are drawn over the model. An operation opens in a window with its fields grouped in
tabs; when the setup's machine has rotary axes, or is a lathe with driven tools, there is an
**Orientation** tab (see [Rotary axes](#rotary-axes-32)).

<!-- screenshot: an operation window (roughing) with the tool, geometry and height tabs -->

Heights (clearance, retract, top, bottom) can be measured from stock, model, picked faces or
zero. Operations can be limited by faces or sketch elements, with the tool inside, centered on
or outside the limit and single edges marked as open.

## Libraries: machines, tools, materials

Three libraries live in files of their own in SolidCraft's settings folder, outside every
design, so they can be copied between computers. A design keeps its own copy of what it uses
and stays complete without the libraries. `machining.setup.refresh_library` updates the copy
from the library on request.

- **Machines** (`machining.machines.*`): technologies (milling, turning, cutting, printing), post,
  controller name, travel, spindle speed, feed and rapid limits, acceleration, lookahead and
  block rate, tool positions, which coolants exist, rotary axes (3+2, 4th axis, simultaneous,
  TCP, polar) and, for lathes, driven tools, C axis, Y axis, sub-spindle, tailstock, constant
  surface speed, turrets and stations.
- **Tools** (`machining.library.*`, `machining.tool.define`): flat, ball and bull end mills,
  chamfer mills, face mills, drills, spot drills, taps, thread mills, and the turning tools
  (turning, grooving, parting, thread turning) with insert code (ISO 1832), holder style, hand,
  approach angle and tip orientation. Cutting data can be stored per workpiece material as
  presets, including the thickest chip (`hmax`). A tool can be marked as driven and given a
  turret and station.
- **Materials** (`machining.materials.*`): a material group with specific cutting force values,
  speed, feed and engagement ranges. Feeds and speeds are worked out from tool, material,
  hardness and machine. They are starting values: the tool maker's data comes first.

<!-- screenshot: the tool library window with the cutting-data table for one tool -->

## Operations

All operations below exist as commands; `machining.list` lists the stored ones.

**Milling**

| Command | Operation |
|---|---|
| `machining.op.contour` | 2D contour along a picked face outline, edge chain or sketch; side outside, inside or on; lead-in and lead-out (line or arc), several side passes, spring passes, controller radius compensation, other feed on stretches of the contour |
| `machining.op.pocket` | 2D pocket, or the area around picked outlines inside the stock |
| `machining.op.adaptive` | constant-engagement clearing (kept as a command; roughing replaces it in the ribbon) |
| `machining.op.rough` | roughing in 2D or 3D from the stock, loops from the outside in, trochoidal loops in narrow places, rest material from earlier operations, helix, ramp or open entry; feed from the thickest chip |
| `machining.op.face` | face milling: zigzag, one way or spiral |
| `machining.op.chamfer` | chamfer along picked faces or hole openings |
| `machining.op.drill` | drilling with drill, dwell, peck, chip break or bore cycles; holes are recognized from the model (`machining.holes.find`) |
| `machining.op.tap` | tapping (a choice in the drilling window in the UI) |
| `machining.op.thread` | thread milling, inside and outside |

**Turning** (the part's half section is read from the model by `machining.turn.profile`)

| Command | Operation |
|---|---|
| `machining.turn.face` | facing |
| `machining.turn.rough`, `machining.turn.finish` | roughing and finishing of the outside or inside contour |
| `machining.turn.groove` | grooving, radial or on the face |
| `machining.turn.part` | parting off |
| `machining.turn.drill` | drilling on the axis |
| `machining.turn.thread` | threading, single or multi-start |

Driven-tool operations on a lathe (`machining.turn.driven.face_drill`, `face_mill`,
`lateral_drill`, `lateral_mill`) are still available as commands. In the UI the same work is
done with the normal milling operations on a lathe setup, see
[Milling on a lathe](#milling-on-a-lathe).

## Rotary axes (3+2)

A machine lists its rotary axes from the workpiece to the tool. Each axis is a line in space
with a name (one letter), a direction vector, an offset point, optional limits and a kind
(table or head); the lines need not meet or be square to each other. Angles follow ISO 841.
Up to six axes can be listed; two freely turning axes are solved in closed form, further axes are held at given angles.

Each milling operation can have its own **orientation**: given as axis angles, or from a
picked planar face whose outward normal the tool follows (`machining.orientation.from_face`).
Where two axis solutions exist, the operation picks one. The moves of a tilted operation are
the 3-axis path in the tilted plane. Before the first move the post gets the angles
(`onOrientation`), and the angles go back to zero before the next upright operation and at the
end of the program.

<!-- screenshot: the Orientation tab of an operation on a machine with an A axis, with the tilted tool shown in the view -->

## Milling on a lathe

A machine with the technology turning and driven tools can mill on a turned part. A milling
operation on a lathe setup works either on the **end face** (square to the turning axis, the C
axis indexes the plane) or on a **side plane** that touches the cylinder at a C angle. With
polar output the end-face path is converted to a radius and a C angle, split into short
lines so that each piece stays within the tolerance of the true path; the machine must say
that it can run polar paths. The speed of the driven tool is limited by the machine's own
limit for driven tools, not by the main spindle.

A program can mix technologies: the post gets `onTechnology` whenever the program goes from
milling to turning or back, and `onDrivenStart`, `onDrivenSpeed` and `onDrivenEnd` around a
driven-tool operation (see [Writing a post](cam-posts.md)).

## Simulation and checks

**Material removal, milling.** The simulation runs in the 3D view; there is no separate
window. The stock is a grid of vertical columns (dexels) that can hold undercuts. The cutter
runs along the path with its real profile, the swept ground is shown under it, and a bar at
the bottom has pause, step, speed and a slider. The path is colored by feed class (rapid,
entry, reduced, normal, link) and can show the points that are one program line each. The
remaining material is compared with the finished part. The run reports rapid moves that go
through material and feed moves where the neck or shank of the tool touches material. The
tool axis may be tilted, so 3+2 operations are simulated with their tilted tool.

**Turning.** `machining.turn.simulate` and the turning view cut the stock as a solid of
revolution, operation by operation, with the real shape of each insert, blade, drill or thread
tool. It reports the profile after every operation, the volume removed, rest and overcut
against the finished contour, and collisions of cutter and holder with the material and with
the workholding (grip, jaws, chuck body). A collision is reported and the run goes on.

<!-- screenshot: the milling simulation mid-run with the feed-class colors and the bottom bar -->
<!-- screenshot: the turning view: half section, stock, holder and a reported collision -->

**Read-back of the written program.** After a post has written the G-code, SolidCraft reads
the text back and holds it against the tool paths it was made from: coordinates, feeds,
arcs, canned cycles, spindle state, tool changes and, for turning, feed kind, thread lead and
rotary angles. `machining.post` refuses a program that does not match. This catches rounding,
a post that writes wrong coordinates and lost moves. It does not prove that a controller
understands the code (see [Status and limits](#status-and-limits)).

**Other checks.** Every path passes safety rules before it leaves an operation, the workholding is a locked zone, and roughing on a machine with
a short lookahead can be thinned: runs of short level moves are replaced by fewer lines and
arcs within a tolerance, and the post result lists what changed.

## Posts: from tool path to G-code

The CAM core is control-neutral: it plans tool paths and describes a program (tools, moves,
spindle, coolant, orientations, cycles) and knows no G-codes. A **post** translates the
program into the text of one control. Posts are small JavaScript files that run in a sandbox
with hard limits. They are read again every time code is written, so editing a post needs no
rebuild.

Shipped posts (`assets/machining/posts/`):

| File | For |
|---|---|
| `linuxcnc.js`, `grbl.js`, `mach3.js` | LinuxCNC, GRBL, Mach3 and Mach4 |
| `haas.js`, `haas-classic.js`, `haas-lathe.js` | Haas mill (NGC and older) and lathe (NGC) |
| `sinumerik-840d.js`, `sinumerik-iso-turn.js` | Sinumerik 840D mill (Siemens language or ISO dialect), Sinumerik lathe in ISO dialect |

A post declares properties (options with defaults) that the user can override per call. How to
write one: [Writing a post](cam-posts.md). The reference for the API is
[`crates/machining-js/README.md`](../crates/machining-js/README.md).

## Driving it from the command line, scripts and agents

Everything above is a `machining.*` command. Find them with `find_commands` over MCP, or list
them in the command registry. A script is a JSON list of commands (see [scripts](scripts.md)):

```json
{"commands": [
  {"command": "machining.setup", "params": {"name": "Setup 1"}},
  {"command": "machining.tool.define", "params": {"number": 1, "kind": "flat_endmill", "diameter": 10, "flute_length": 25}},
  {"command": "machining.op.contour", "params": {"setup": "Setup 1", "name": "Outside", "tool": 1,
     "outer": [[0, 0], [40, 0], [40, 30], [0, 30]], "side": "outside", "bottom": -6, "stepdown": 3}},
  {"command": "machining.toolpaths", "params": {"setup": "Setup 1"}},
  {"command": "machining.post", "params": {"setup": "Setup 1", "post": "linuxcnc"}}
]}
```

```sh
solidcraft-cli run cam.json --in part.sc --results
```

`machining.toolpaths` returns the paths, lengths and times of each operation (with `sim: true`
the ordered moves for a simulation). `machining.post` returns the code and the read-back result.
`machining.posts.list` lists the post files. The agent interface is described in [mcp](mcp.md).

## Status and limits

This is experimental software, developed by one person, and the CAM part has not been
used in production.

**Not checked on real machines.** The posts for Sinumerik 840D, the Sinumerik ISO lathe, and
the TCP option of the Haas and LinuxCNC posts are **not checked against a manual or a
machine**. Their code choices are documented assumptions in the post files. A first run must
be done in the air with the spindle off. No post of this fork should be trusted blindly: read
the code before you run it. The read-back checks the geometry the post wrote, not that the
control accepts it.

**Known limits**

- The holder in the turning simulation is an assumption (a rectangle behind the insert, 50 mm
  by default, from the shank width); the tool data has no real head geometry.
- Parting off does not separate the part in the simulation.
- The milling simulation checks cutter, neck and shank. It does not model the tool holder, the
  spindle or the machine structure.
- The comparison of the milling result with the part is a height comparison (what a 3-axis
  setup cuts); undercuts of the part are not compared.
- A tilted milling operation is not simulated in a setup that turns.
- A tilt between two operations is not checked for collisions.
- The path of a tilted operation is the 3-axis path in the tilted plane. With TCP on, a
  control reads coordinates in the part's frame; the two agree only where the frames do.
- Rotary axes of the head type are only partly supported; test such a machine with the simulation
  and in the air.
- The shipped posts write one technology each. A post that writes mixed milling and turning
  programs is possible (`onTechnology`), but none ships.
- The read-back knows a fixed set of codes. A post option that writes other words (for example
  radius arcs, tool names or cycle calls of a Siemens control) may be refused by it.
- Roughing strategies are still being tuned; check the simulation of every roughing path.
- Simultaneous 5-axis paths and a B-axis tool spindle are not available.

## Planned

Nothing here exists yet.

- A simulation that runs on the real program (the written code) instead of the planned path.
- A digital twin of the machine: kinematics, travel limits and collisions of the machine
  structure.
- Simultaneous 5-axis paths.
- A B-axis tool spindle for mill-turn machines.
- Sharing files and libraries between computers through a cloud account.
