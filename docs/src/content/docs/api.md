---
title: "API and crate map"
description: "Find the Rust type behind a task, check feature gates and generate API pages for the revision you actually build."
---

## Generate searchable Rustdoc

From the Ozton checkout root, build the firmware API with logging and the season types enabled.

```sh
cargo doc --locked --manifest-path robot/Cargo.toml --workspace \
  --no-deps --features ozton/logging,ozton/override
```

Open `target/doc/ozton/index.html`. Use the Rustdoc search field to find a method such as `turn_by`. The public [prelude](https://github.com/gmhs-robotics/ozton/blob/main/robot/ozton/src/prelude.rs) lists what `use ozton::prelude::*` brings into scope. Import `ozton::vexide::prelude::*` for V5 device types.

## Robot application reference

| Task | Entry points | Guide |
| --- | --- | --- |
| Initialize a program | `#[ozton::main]`, `InitResult`, `Runtime` | [First robot](/docs/getting-started/) |
| Use a named hardware model | `Hardware` and generated fields from a path argument | [YAML](/docs/robot-yaml/) or [CAD](/docs/sim-components/) |
| Convert measurements | `qty!`, `position_xy!`, `position_xyh!`, `position_xyzh!` | [Coordinates](/docs/coordinates/) |
| Map driver controls | `Drivetrain`, `Differential`, `Mecanum`, `Arcade`, `Tank` | [Drivetrains](/docs/drivetrain/) |
| Read sensors and estimate pose | `Tracking`, `Mounted`, `LocalizationBuilder` | [Localization](/docs/localization/) |
| Describe geometry | `Surface`, `SurfaceMap`, `MotionMap` | [Surface maps](/docs/surface-maps/) |
| Execute a command | `Basic`, `Motion`, `MotionOps`, `ControlResult` | [Motion](/docs/motion/) |
| Select autonomous callbacks | `Route`, `RunContext`, `Ui` | [Routes](/docs/routes/) |
| Capture data | `ozton::diagnostics` and logging features | [Recording](/docs/recording/) |

`Hardware` is generated in the application, so its fields depend on your saved model. `PathBuilder` and `Waypoint` are host-side prelude exports. The `override` feature enables season-specific types and route mirroring. The default feature set leaves firmware recording off.

## Desktop and simulation libraries

- [ozton-robot](https://github.com/gmhs-robotics/ozton/tree/main/crates/ozton-robot) reads hardware descriptions. [ozton-robot-model](https://github.com/gmhs-robotics/ozton/tree/main/crates/ozton-robot-model) owns CAD bundles, part catalogs and the compiled model.
- [ozton-game](https://github.com/gmhs-robotics/ozton/tree/main/crates/ozton-game) defines fields and game rules. [ozton-simulator](https://github.com/gmhs-robotics/ozton/tree/main/simulation/ozton-simulator) models bodies, contacts and devices. [ozton-simulation-runner](https://github.com/gmhs-robotics/ozton/tree/main/simulation/ozton-simulation-runner) builds host applications and schedules jobs.
- [OZLOG schema](https://github.com/gmhs-robotics/ozton/blob/main/crates/ozton-log/schema/ozlog.fbs) defines the records. [ozton-analysis](https://github.com/gmhs-robotics/ozton/tree/main/hub/ozton-analysis) decodes and queries them. [ozton-scene](https://github.com/gmhs-robotics/ozton/tree/main/hub/ozton-scene) resolves scene and replay data.
- [Workspace commands](https://github.com/gmhs-robotics/ozton/blob/main/hub/ozton-workspace/src/commands.rs) back Hub and [MCP](/docs/testing/). The [companion contract](https://github.com/gmhs-robotics/ozton/blob/main/hub/ozton-hub/companion/v1/README.md) describes the separate iPhone connection.
