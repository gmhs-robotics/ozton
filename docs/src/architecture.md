# Philosophy and architecture

Ozton is built around a few strict engineering principles that keep competition robot code predictable, debuggable, and fast to iterate on.

## Core philosophy

1. **Single ownership of hardware.** Every motor and sensor belongs to one subsystem for the lifetime of the program. Driver control retains exclusive chassis output during Teleop; background mechanism tasks keep their own actuators safe across mode transitions.
2. **SI units everywhere.** New interfaces accept typed physical quantities (`Length`, `Angle`, `Velocity`, `Acceleration`) via `qty!` and `position_xyzh!` rather than unlabeled `f64`s. Internally, Ozton standardizes on meters, radians, and seconds.
3. **Explicit composition over hidden magic.** You explicitly wire your sensors into `Tracking`, pick your estimator via `LocalizationBuilder`, assemble a `Drivetrain`, and attach optional `DriveAssist` transforms. No hidden global state, no silent fallback to guessed dimensions.
4. **Same production path for calibration and competition.** Characterization and tuning run through the exact actuation, tracking, and logging pipeline you compete with.
5. **Host and firmware stay cleanly separated.** Heavy analysis, 3D field replay, path generation, calibration fitting, and binary staging live in `sdk/` on your laptop. Firmware in `packages/` stays lean, deterministic, and allocation-conscious.
6. **Zero-cost logging when disabled.** The default firmware build emits no logs. Enabling the `logging` Cargo feature activates structured binary telemetry to both SD card and USB with fixed-order typed records and CRC protection.

## Repository layout

```text
ozton/
├── packages/                  # VEX V5 framework workspace (target: thumbv7a-vex-v5)
│   ├── ozton/                 # Facade crate & prelude re-exports
│   ├── ozton-macros/          # #[ozton::main] entrypoint macro
│   ├── ozton-math/            # Geometry, SI units, PID/FF control, curves, paths, MCL math
│   ├── ozton-field/           # Field perimeter, surface maps, motion exclusions, transforms
│   ├── ozton-drivetrain/      # Drive/Drivetrain traits, Differential & Mecanum models, braking
│   ├── ozton-tracking/        # Encoders, tracking wheels, IMU, distance sensors, mounts
│   ├── ozton-localization/    # Estimators, LocalizationBuilder, feedback, DSR
│   ├── ozton-motion/          # Basic, Boomerang, PurePursuit, Ramsete, LtvLqr, DriveAssists
│   ├── ozton-runtime/         # Runtime, Route, RunContext, competition dispatch, motor health
│   ├── ozton-ui/              # Brain touchscreen route selector
│   └── ozton-diagnostics/     # Canonical binary wire/SD/USB log schema and profiler
└── sdk/                       # Host-only SDK workspace (desktop target)
    ├── Cargo.toml             # Shared workspace manifest & lints
    ├── ozton-hub/             # Native 3D desktop IDE (bin: ozton-hub)
    ├── ozton-cli/             # Headless CLI, JSON-line serve, IPC & MCP server (bin: ozton-cli)
    ├── ozton-analysis/        # Log reader, analysis, calibration/fitting, project & deploy core
    ├── ozton-robot/           # Lean robot.yaml hardware schema and validation
    └── ozton-v5/              # V5 serial/CDC2 connection, radio switching, build & differential upload
```

## Runtime data flow

Every control cycle follows the same explicit pipeline:

```text
  Smart devices (Motors, Rotation, IMU, Distance)
        │
        ▼
  Tracking::new((drive_encoders, tracking_wheel, imu, range_sensor))
        │  timestamped sensor observations
        ▼
  LocalizationBuilder  ──►  SurfaceMap (walls / goals)
        │  pose estimate + uncertainty
        ▼
  Drivetrain::new(model, tracking, localization)
        │
        ├──► Motion controllers (Basic, Boomerang, Ramsete, PurePursuit, LtvLqr)
        │       └──► Autonomous Routes
        │
        └──► DriveAssists (HeadingHold, AntiTip, Arcade, Tank, Curvature)
                └──► Driver control loop
```

When `logging` is enabled, each stage emits compact binary frames through `ozton-diagnostics` to both the Brain SD card (`1.log`, `2.log`, …) and the USB stream. **Ozton Hub** decodes the exact same binary schema for both live USB viewing and post-run 3D replay.

## Crate responsibilities

| Crate | Purpose |
| --- | --- |
| `ozton` | Single dependency you add to your robot project; re-exports the whole framework via `ozton::prelude::*`. |
| `ozton-macros` | Provides `#[ozton::main]`, wrapping vexide startup and capturing build metadata. |
| `ozton-math` | Shared geometry (`Pose`, `DVec2`), SI units (`qty!`), PID/feedforward, splines, path parameterization, and filter math. |
| `ozton-field` | Nominal field geometry (`Field::PORTABLE`, `Field::METAL`), `SurfaceMap`, `MotionMap`, and alliance/side `FieldTransform`. |
| `ozton-drivetrain` | `Drive`, `LateralDrive`, `Drivetrain`, `Differential`, `Mecanum`, `SharedMotors`, braking modes, and `Footprint`. |
| `ozton-tracking` | `Tracking`, `DifferentialTracking`, `TrackingWheel`, `InertialSensorTracking`, `DistanceTracker`, and `MountFrame`. |
| `ozton-localization` | `Localization`, `LocalizationBuilder`, pose estimates, velocity config, and wall/range feedback. |
| `ozton-motion` | Point/pose/path motion controllers (`Basic`, `Boomerang`, `PurePursuit`, `Ramsete`, `LtvLqr`, `Holonomic`), settling, `try_distance_reset`, and `DriveAssist`s. |
| `ozton-runtime` | `Runtime`, `Route`, `RunContext`, competition lifecycle, `MotorHealth`, and background scheduling. |
| `ozton-ui` | Lightweight touchscreen UI and route selector for the V5 Brain. |
| `ozton-diagnostics` | Binary frame encoder/decoder shared between firmware and Ozton Hub, plus `PROFILE` stage timing. |
| `ozton-hub` | Native 3D desktop IDE (`ozton-hub`) for robot setup, live/replay Field view, diagnostics, tuning, and deploy. |
| `ozton-cli` | Headless CLI (`ozton-cli`), JSON-line `serve`, live IPC, and local stdio MCP adapter. |
| `ozton-analysis` | Shared host core for binary log decoding, CSV, calibration/coast/drivetrain fitting, projects, and staged builds. |
| `ozton-robot` | YAML schema (`robot.yaml`) for robot footprint, smart ports, motor gearsets, and sensor mounts. |
| `ozton-v5` | Host-side VEX V5 serial/CDC2 connection, radio channel switching, build, compression, differential patch, slot control, and upload. |
