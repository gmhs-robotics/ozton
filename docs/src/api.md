# API map

Start with the `ozton` facade crate. It re-exports the framework modules, macros, and unit types, so you rarely need to depend on internal crates directly.

Use `use ozton::prelude::*;` alongside `use vexide::prelude::*;` to bring common drivetrain, tracking, localization, motion, field, and runtime APIs into scope.

## Framework crates (`packages/`)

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

## Ozton SDK crates (`sdk/`)

| Crate | Binary / API | Purpose |
| --- | --- | --- |
| `sdk/ozton-hub` | `ozton-hub` | Native 3D desktop IDE for robot setup, live USB telemetry, 3D field replay, diagnostics, tuning, and deploy |
| `sdk/ozton-cli` | `ozton-cli` | Headless CLI, JSON-line `serve`, live IPC, and stdio MCP server (`ozton-cli mcp`) |
| `sdk/ozton-analysis` | `ozton_analysis` | Log reader, analysis summaries, calibration/coast/drivetrain fitting, project and staged build management |
| `sdk/ozton-robot` | `ozton_robot` | Lean `robot.yaml` parser, validator, and SI unit types (`Length`, `Angle`, `Device`, `Geometry`) |
| `sdk/ozton-v5` | `ozton_v5` | VEX V5 serial/CDC2 connection, radio switching, build, differential patching, slot control, and upload |

## Direction helper

`ozton::Direction` represents a forward, neutral, or back command. Use `Direction::from_buttons(forward, back)` to decode opposing controller buttons and `.sign()` to scale a command by `1`, `0`, or `-1`.

## Generating rustdoc

For exact method signatures against your checked-out revision, run:

```sh
cargo doc -p ozton --no-deps --open
```

See [Surface maps](surface-maps.md) for field geometry presets and [Logging and profiling](recording.md) for telemetry decoding and build metadata.
