<p align="center">
  <img src="assets/icons/app/linux/exports/hicolor/256x256/apps/io.tangencylabs.solidcraft.png" width="96" height="96" alt="SolidCraft" />
</p>

<h1 align="center">SolidCraft</h1>

<p align="center">
  <strong>Open-source parametric 3D CAD with CAM (milling, turning, rotary axes). A fork of SolidCraft.</strong>
</p>

<p align="center">
  <a href="docs/cam.md">CAM</a> ·
  <a href="docs/cam-posts.md">Writing a post</a> ·
  <a href="docs/building.md">Build from source</a> ·
  <a href="https://github.com/HenningEW/solidcraft/discussions">Discussions</a> ·
  <a href="https://github.com/tangency-labs/solidcraft">Upstream SolidCraft</a>
</p>

<p align="center">
  <a href="#licence"><img src="https://img.shields.io/badge/licence-MIT%20OR%20Apache--2.0-67ac09" alt="Licence: MIT OR Apache-2.0" /></a>
</p>

> **This is a fork of SolidCraft that adds CAM (milling, turning, rotary axes).**
> Upstream: <https://github.com/tangency-labs/solidcraft>. This fork is not the official project;
> everything outside the CAM work is upstream's. The CAM part is experimental, see [Status and limits](docs/cam.md#status-and-limits).

![SolidCraft modelling a Raspberry Pi 4 case from an empty design, then one height change in Parameters that rebuilds everything](docs/screenshots/demo.gif)

## Download

This fork does not ship installers for every platform. What exists:

- **Linux (x86_64):** the tarball on this fork's [Releases](https://github.com/HenningEW/solidcraft/releases) page (build 4, milling only; turning and the rotary axis work come with the next build). Unpack it and run `bin/solidcraft`.
- **Windows, macOS, web:** no CAM build yet. Build from source with `cargo run --release -p solidcraft`, see [docs/building.md](docs/building.md).

The installers and the web app of the original project (without the CAM work of this fork) are on [solidcraft.io/download](https://solidcraft.io/download).

## Features

- **Part modelling:** constrained sketches, extrude, revolve, sweep, loft, fillet, shell, holes, threads and patterns on an editable timeline, driven by parameters.
- **Surfaces:** lofts, boundaries, patches, blends, trim, stitch and thicken, plus freeform Forms.
- **Sheet metal:** flanges, hems, tabs, unfold and refold, flat patterns to DXF.
- **Plastic parts:** bosses, lips and snap fits.
- **Weldments:** frame members from a profile library, gussets, end caps, copes and welds.
- **Assemblies:** joints, gears and cams, motion studies, interference checks, exploded views and a bill of materials.
- **Drawings:** views, sections, dimensions, balloons and title blocks, out to PDF, SVG, PNG or DXF.
- **Files:** STEP, IGES, 3MF, STL, OBJ, SprutCAM OSD, glTF and OpenUSD in and out; FreeCAD and Rhino files in; URDF out for robotics.
- **3D printing:** Send to Slicer in one click.
- **Rendering:** product images with materials, studio lights and HDR environments.
- **AI agents:** a built-in MCP server and an Agent chat panel for the agent or model you choose.
- **Plugins:** add commands, importers and themes, sandboxed in WebAssembly.
- **Scripting:** every action is a command you can script from the CLI or Python.

## CAM in this fork

- **Milling:** 2D contour, pocket, roughing (2D and 3D with rest material), face, chamfer, drilling, tapping and thread milling.
- **Turning:** facing, roughing, finishing, grooving, parting off, drilling and threading, with constant surface speed and feed per revolution.
- **Rotary axes:** 3+2 per operation, with freely described rotary axes (direction, offset, limits, table or head).
- **Milling on a lathe:** driven tools on the end face or a side plane, with polar output for machines that can run it.
- **Libraries:** machines, tools (with cutting data per material) and workpiece materials, kept outside the design.
- **Simulation:** material removal in the 3D view, collision checks for milling and turning.
- **Posts:** control-neutral core, JavaScript post processors you can edit without a rebuild; the written program is read back and checked against the tool paths.
- **Same as everything else:** every CAM action is a `machining.*` command for the CLI, scripts and MCP agents.

Read [docs/cam.md](docs/cam.md) for the overview and its limits, and [docs/cam-posts.md](docs/cam-posts.md) to write a post.

## For developers

- **Build:** install Rust and run `cargo run --release -p solidcraft`. More in [docs/building.md](docs/building.md).
- **Docs:** CAM is described in [docs/cam.md](docs/cam.md) and [docs/cam-posts.md](docs/cam-posts.md). The upstream user and developer guide is at [docs.solidcraft.io](https://docs.solidcraft.io/) (it does not cover the CAM work); every command is listed in [docs/features.md](docs/features.md).
- **Agents and MCP:** [docs/mcp.md](docs/mcp.md). Plugins: [docs/plugin-runtime.md](docs/plugin-runtime.md).
- **Contributing:** see [CONTRIBUTING.md](CONTRIBUTING.md). CAM questions, machines and posts: [Discussions](https://github.com/HenningEW/solidcraft/discussions) and [issues](https://github.com/HenningEW/solidcraft/issues) of this fork; everything else belongs to the [upstream issues](https://github.com/tangency-labs/solidcraft/issues).

## Sponsors

[![CI powered by Blacksmith](docs/sponsors/blacksmith-ci-powered.png)](https://www.blacksmith.sh)

SolidCraft's CI runs on [Blacksmith](https://www.blacksmith.sh), which sponsors its CI minutes.

## Disclaimer

Provided as is, without warranty, liability or indemnity: read [DISCLAIMER.md](DISCLAIMER.md).

## Licence

MIT OR Apache-2.0, at your option ([LICENSE-MIT](LICENSE-MIT), [LICENSE-APACHE](LICENSE-APACHE)).
The SolidCraft name, logo and icon artwork are licensed separately under [LICENSE-BRAND](LICENSE-BRAND);
[ATTRIBUTION.md](ATTRIBUTION.md) lists the licence of every asset file.

SolidCraft is independent and not affiliated with, sponsored by or endorsed by any other CAD vendor.
Other product names are trademarks of their respective owners, named only to describe compatibility
(see [NOTICE](NOTICE)).
