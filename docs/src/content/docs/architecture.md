---
title: "How Ozton fits together"
description: "Follow one change from your robot project to a simulation, a V5 build and a replay."
---

## What lives in a project

A robot project is a Cargo package. Keep it separate from the Ozton checkout so you can version your wiring, routes and calibration together.

| Path | What to change there |
| --- | --- |
| `src/main.rs` | Device ownership, driver input and the list of compiled routes |
| `Cargo.toml` | SDK dependency and feature presets |
| `rust-toolchain.toml` and `.cargo/config.toml` | Toolchain and V5 build settings supplied by the starter |
| `cad/robot.ozcad/` | Imported assembly, meshes and Hub configuration. Keep the bundle together. |
| `robot.yaml` | Surveyed geometry and named devices for a non-CAD project |
| `ozton.json` | Project settings and references saved by Hub |
| `behaviors.json` | Simulation behavior profiles, when present |
| `runs/` | Recordings to revisit or share |
| `sd/` | Persistent simulated SD card, created on simulation launch |

A blank project can use manual wiring alone. The 28002A starter uses CAD. If a sensor moves on that model, update the assembly or mount, save the project and rebuild. Copying the old offset into Rust would leave two places to maintain.

## Two builds from one program

**Start practice** compiles for the desktop. A host implementation of the V5 SDK connects device calls to simulated motors, sensors and the field. Cargo puts simulation outputs under `.ozton/sim-target`. A drive command can therefore produce wheel slip in the model even when the controller asks for straight travel.

**Firmware → Build** targets `thumbv7a-vex-v5` and stages an artifact. [Upload](/docs/deploy/) is a separate action. Host success alone cannot confirm the V5 linker configuration or physical wiring.

## One recording, several observations

![V5, simulator and phone records flow through OZLOG into live and recorded Field views.](/diagrams/architecture.svg)

OZLOG v5 gives records a common schema across USB, SD files, simulation and companion streams. Keep each source’s identity and clock in mind. A firmware estimate, a simulated body pose and an observed AprilTag pose can describe the same robot at different times.

To investigate a turn, [open the recording](/docs/recording/), find the first steering command and compare each source over the same interval. If a source has a gap, use the next interval with observations from both sources.

For the Rust packages behind each step, see the [API map](/docs/api/).
