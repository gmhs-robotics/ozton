# API map

Start with the `ozton` facade crate. It re-exports the framework modules, macros, and unit types, so you rarely need to depend on internal crates directly.

Use `use ozton::prelude::*;` alongside `use vexide::prelude::*;` to bring common drivetrain, tracking, localization, motion, field, and runtime APIs into scope.

## Framework crates (`robot/`)

| Crate / module | Key types & purpose |
| --- | --- |
| `ozton::drivetrain` | `Drive`, `LateralDrive`, `Drivetrain`, `Differential`, `Mecanum`, `SharedMotors`, `Footprint`, `BrakeMode`, `WheelGearing` |
| `ozton::tracking` | `Tracking`, `TrackingSource`, `DifferentialTracking`, `TrackingWheel`, `MountedWheel`, `InertialSensorTracking`, `DistanceTracker`, `MountFrame` |
| `ozton::localization` | `Localization`, `LocalizationBuilder`, `LocalizationEstimate`, `VelocityConfig`, `LocalizationError` |
| `ozton::field` | `Field`, `FieldBoundary`, `SurfaceMap`, `MotionMap`, `Surface`, `Wall`, `Alliance`, `Side`, `Setup`, `FieldTransform` |
| `ozton::motion` | `Basic`, `Boomerang`, `PurePursuit`, `Ramsete`, `LtvLqr`, `Holonomic`, `Arcade`, `Tank`, `Curvature`, `HeadingHold`, `AntiTip`, `AssistedDriver`, `settle`, `try_distance_reset` |
| `ozton::math` / `ozton::control` | `Pose`, `DVec2`, `Pid`, `Direction`, `deadzone`, `button_edge`, `qty!`, `position_xyzh!`, `PathBuilder`, `Waypoint` (host) |
| `ozton::autonomous` | `ControlError`, `ControlResult` shared by robot callbacks |
| `ozton::runtime` | `Runtime`, `Route`, `RunContext`, `InitResult`, `MotorHealth`, `MotorWarning`, `run`, `run_with_metadata` |
| `ozton::ui` | `Ui` Brain touchscreen menu and route selector |
| `ozton::diagnostics` | Canonical binary wire/SD/USB log formats and `PROFILE` stage timing |
| `ozton::main` | `#[ozton::main]` entrypoint macro wrapping vexide startup and build metadata |

## Ozton SDK crates (`hub/`)

| Crate | Binary / API | Purpose |
| --- | --- | --- |
| `hub/ozton-hub` | `ozton-hub` | Native 3D desktop IDE (`eframe` + `wgpu`) for robot setup, live USB telemetry, 3D field replay, diagnostics, tuning, and deploy |
| `hub/ozton-cli` | `ozton-cli` | Headless CLI, JSON-line `serve`, live IPC, and stdio MCP server (`ozton-cli mcp`) |
| `hub/ozton-analysis` | `ozton_analysis` | Log reader, analysis summaries, calibration/coast/drivetrain fitting, project and staged build management |
| `hub/ozton-robot` | `ozton_robot` | Lean `robot.yaml` parser, validator, and SI unit types (`Length`, `Angle`, `Device`, `Geometry`) |
| `hub/ozton-v5` | `ozton_v5` | VEX V5 serial/CDC2 connection, radio switching, build, differential patching, slot control, and upload |
| `hub/ozton-sim-core` | `ozton_sim_core` | Rapier 3D physics world, mechanisms, sensors, contacts, and field/game layouts |
| `hub/ozton-sim-onshape` | `ozton_sim_onshape` | Onshape REST/JSON importer, VEX recognizer, and mass/inertia derivation |
| `hub/ozton-sim-opt` | `ozton_sim_opt` | Real-log physics calibration, batch runner, and unified recording codec |
| `hub/ozton-sim` | `vex_sdk_mock` | Host C ABI bridge exporting VEX V5 SDK symbols for running robot binaries in simulation |

## Companion app & design system

| Path | Contents |
| --- | --- |
| `ios/` | Native SwiftUI + Metal iOS app (`Ozton Hub.xcodeproj`), offline GPS scanner, robot AprilTag poses, and automatic Hub diagnostics |
| `design/` | Ozton Design Contract v2.1 (`mark.svg`, `lockup.svg`, `lockup-light.svg`, `tokens.json`, `ozton-design-v2.1.html`) |

## Direction helper

`ozton::Direction` represents a forward, neutral, or back command. Use `Direction::from_buttons(forward, back)` to decode opposing controller buttons and `.sign()` to scale a command by `1`, `0`, or `-1`.

## Generating rustdoc

For exact method signatures against your checked-out revision, run:

```sh
cargo doc -p ozton --no-deps --open
```

See [Surface maps](surface-maps.md) for field geometry presets and [Logging and profiling](recording.md) for telemetry decoding and build metadata.
