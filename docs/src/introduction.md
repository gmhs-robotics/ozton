<div class="ozton-hero">
  <img class="ozton-lockup-dark" src="assets/lockup.svg" alt="Ozton" width="220">
  <img class="ozton-lockup-light" src="assets/lockup-light.svg" alt="Ozton" width="220">
</div>

# The Ozton Book

Ozton is a event robotics framework, native desktop engineering workspace, 3D simulator, and offline iOS companion for building VEX V5 robots in Rust on top of [vexide](https://vexide.dev/).

One repository organizes every piece cleanly:

| Area | Path | What it provides |
| --- | --- | --- |
| **Robot framework** | `robot/` | `no_std`-friendly VEX V5 crates for drivetrains, sensor tracking, localization (odometry, IMU, distance sensors, MCL, DSR), motion controllers, profiled paths, field geometry, binary telemetry, Brain selector UI, and mode dispatch. |
| **Ozton Hub & SDK** | `hub/` | Native 3D desktop IDE (`ozton-hub`), headless CLI/IPC/MCP (`ozton-cli`), log analysis & calibration (`ozton-analysis`), shared `robot.yaml` schema (`ozton-robot`), and V5 deployment (`ozton-v5`). |
| **3D Simulator** | `hub/ozton-sim*` | Rapier 3D mechanical physics (`ozton-sim-core`), Onshape CAD importer (`ozton-sim-onshape`), parameter optimizer (`ozton-sim-opt`), and `vex-sdk-mock` host bridge (`ozton-sim`). |
| **Ozton Hub (iOS)** | `ios/` | SwiftUI + Metal companion for offline VEX GPS wall-strip scanning, stationary tripod robot references, private pairing, and automatic diagnostics in the Hub journal. |
| **Design contract** | `design/` | Ozton Design Contract v2.1 vector masters (`mark.svg`, `lockup.svg`), machine-readable `tokens.json`, and interactive spec HTML. |

## Start fast

- **Build your first robot** → [Your first robot](getting-started.md) and [Coordinates and units](coordinates.md).
- **Understand crate boundaries** → [Philosophy and architecture](architecture.md) and [API map](api.md).
- **Launch the desktop Hub** → [Ozton Hub (desktop)](sdk-hub.md).
- **Scan GPS strips on iPhone** → [Ozton Hub (iOS)](sdk-ios.md).
- **Simulate from CAD** → [3D simulator and Onshape](sdk-sim.md).
- **Tune odometry & PIDs** → [Tracking and localization](localization.md), [Calibration](calibration.md), and [Logging and profiling](recording.md).
- **Match brand icons & tokens** → [Design system (v2.1)](design-system.md).

## What stays yours

Ozton owns reusable math, hardware conversions, pose estimation, motion execution, telemetry framing, and mode dispatch. Your robot repository owns its physical measurements, port assignments, mechanism logic, driver controls, and autonomous routines. You keep full access to vexide's native `Motor`, `Controller`, `DistanceSensor`, `InertialSensor`, and `RotationSensor` types.
