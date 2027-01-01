---
title: "How Ozton fits together"
description: "Follow one change from your robot project to a simulation, a V5 build and a replay."
---

## What lives in a project

A robot project is a Cargo package. Keep it separate from the Ozton checkout so you can version your wiring, routes and calibration together.

| Path | What to change there |
| --- | --- |
| `src/main.rs` | Device ownership, driver input and the list of compiled routes |
| `Cargo.toml` | Project name, Git dependency, features, game and V5 settings |
| `robot.ozton` | Binary assembly with embedded geometry, physical components, wiring, connections, tags and calibration |
| `behaviors/*.json` | One graph per profile with layout keyed by node ID. `_routes.json` assigns profiles in execution order |
| `tests/simulation/setup.json` | Optional starting poses, preloads and fidelity |
| `tests/simulation/*.toml` | Optional acceptance criteria, one routine per file |
| `.ozton/runs/` | Local recordings. Back these up before cleaning local data |
| `sd/` | Simulated SD card |

```toml
[package.metadata.ozton]
game = "override"
# Optional paths relative to Cargo.toml
robot = "robot.ozton"
runs = ".ozton/runs"

[package.metadata.v5]
slot = 1
upload-strategy = "differential"
```

Hub saves each physical component in the `OZTON_robot` extension of a GLB file. The assembly owns rigid groups, moving joints belong to the moving components and flexible parts reference anchor points. Onshape import clusters fixed parts into rigid bodies. A band, cable or joint can connect components in different branches of the assembly.

Commit the document and `Cargo.lock`. Keep `*.ozton -text diff=ozton` in `.gitattributes` and configure `git config --local diff.ozton.textconv "ozton robot describe"` to review physical edits without the mesh buffers. Resolve concurrent binary edits in Hub. Git cannot merge those edits as text.

## Find recordings

Single simulations live under `.ozton/runs/simulation/<commit>/route-<name>/`. Sweeps add a `batch-<job>/` folder with one `<trial>-<seed>.log` per retained result. The revision gains a `-dirty` suffix for a modified checkout. Field sessions are grouped by their first source and the build recorded at startup. Missing revisions use `unknown`. SD logs retain their on-card names.

Use the MCP `runs` tool to filter by source, commit prefix, route, job or seed. It returns the newest 25 matching paths by default and reads directory metadata only. Ask for `include_batches` to include sweeps, then inspect a selected log.

## Two builds from one program

**Start practice** compiles for the desktop. A host implementation of the V5 SDK connects device calls to simulated motors, sensors and the field. Cargo puts simulation outputs under `.ozton/sim-target`. A drive command can therefore produce wheel slip in the model even when the controller asks for straight travel.

**Firmware → Build** targets `thumbv7a-vex-v5` and stages an artifact. [Upload](/docs/deploy/) is a separate action. Host success alone cannot confirm the V5 linker configuration or physical wiring.

## One recording, several observations

![V5, simulator and phone records flow through OZLOG into live and recorded Field views.](/diagrams/architecture.svg)

OZLOG v5 gives records a common schema across USB, SD files, simulation and companion streams. Keep each source’s identity and clock in mind. A firmware estimate, a simulated body pose and an observed AprilTag pose can describe the same robot at different times.

To investigate a turn, [open the recording](/docs/recording/), find the first steering command and compare each source over the same interval. If a source has a gap, use the next interval with observations from both sources.

For the Rust packages behind each step, see the [API map](/docs/api/).
