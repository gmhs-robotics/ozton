# API map

Start with the ozton facade crate. It re-exports the workspace modules, macros and unit types, so you rarely need to depend on each internal crate directly.

Use `use ozton::prelude::*;` to bring common drivetrain, tracking, localization, motion, and competition APIs into scope alongside `use vexide::prelude::*;`.

## Hardware and control

- [drivetrain](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton-drivetrain/src/lib.rs): Drive, Drivetrain, differential and other drive models, wheel output and footprint.
- [assist](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton-assist/src/lib.rs): Optional drive transforms, heading hold, anti-tip, balancing, and curvature input control.
- [tracking](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton-tracking/src/lib.rs): Tracking, TrackingSource, encoders, IMU and distance devices.
- [localization](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton-localization/src/lib.rs): estimator types, feedback, field maps and LocalizationBuilder.
- [control](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton-math/src/control/mod.rs): PID, feedforward and mechanism control helpers.

`ozton::Direction` represents a forward, neutral, or back command. Use
`Direction::from_buttons(forward, back)` to decode opposing buttons and
`sign()` to scale a command by `1`, `0`, or `-1`.

## Motion and competition

- [motion](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton-motion/src/lib.rs): Capability traits, Basic, Boomerang and typed trajectory followers.
- [autonomous](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton/src/autonomous/mod.rs): shared ControlError and ControlResult for robot callbacks.
- [runtime](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton-runtime/src/lib.rs): Runtime, OztonCompete, TaskSlot, localization schedules and diagnostics.
- [ui](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton-ui/src/lib.rs): menu and route selector.

## Math and tools

- [math](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton-math/src/lib.rs): geometry, units, PID, path profiles, particle filters and observation types.
- [diagnostics](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton-diagnostics/src/lib.rs): log and profiler types.
- [examples](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton/examples): complete firmware programs.

Generate rustdoc against your own checked-out revision for exact method signatures. The source links above are useful for checking details but can change when the development branch advances.

See [Surface maps](surface-maps.md) for the Override Match and Skills presets and [Logging and profiling](recording.md) for build metadata and telemetry decoding.
