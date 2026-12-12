# The Ozton Book

Ozton is a competition robotics framework and desktop SDK for building VEX V5 robots in Rust on top of [vexide](https://vexide.dev/).

It combines two complementary halves in one repository:

1. **The Ozton Framework (`packages/`)** — `no_std`-friendly VEX V5 firmware crates providing drivetrain models, sensor tracking, localization (odometry, IMU, distance sensors, MCL, stationary DSR), motion controllers, profiled paths, field geometry, binary telemetry, a Brain selector UI, and a competition runtime.
2. **The Ozton SDK (`sdk/`)** — host-side engineering workspace:
   - **Ozton Hub** (`sdk/ozton-hub`) — native 3D desktop app (`ozton-hub`) for robot setup, live USB telemetry, 3D field replay, diagnostics, calibration/tuning, and one-click firmware deployment.
   - **Ozton CLI** (`sdk/ozton-cli`) — headless CLI, JSON-line server (`serve`), live IPC, and local stdio MCP server (`ozton-cli mcp`).
   - **Ozton Analysis** (`sdk/ozton-analysis`) — core log decoding, analysis, calibration/response fitting, project management, and build staging.
   - **Ozton Robot** (`sdk/ozton-robot`) — lean `robot.yaml` hardware schema for chassis footprint, smart ports, motor gearsets, and sensor mounts.
   - **Ozton V5** (`sdk/ozton-v5`) — V5 serial/CDC2 connection, wireless radio channel switching, ELF-to-BIN conversion, differential patching, upload, and slot control.

## Start fast

- Want to drive a robot in five minutes? Go straight to [Your first robot](getting-started.md).
- Want to understand how every crate fits together? Read [Philosophy and architecture](architecture.md).
- Ready to configure devices, view live telemetry, and deploy from your laptop? Jump to [Ozton Hub](sdk-hub.md).
- Tuning odometry, distance resets, or PID loops? See [Tracking and localization](localization.md), [Calibration](calibration.md), and [Logging and profiling](recording.md).

## What stays yours

Ozton owns reusable math, hardware conversions, estimation, motion execution, telemetry framing, and competition dispatch. Your robot repository owns its physical measurements, port assignments, mechanism logic, driver controls, and autonomous routines. You keep full access to vexide's native `Motor`, `Controller`, `DistanceSensor`, `InertialSensor`, and `RotationSensor` types.
