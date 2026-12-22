<p align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="design/lockup.svg">
    <source media="(prefers-color-scheme: light)" srcset="design/lockup-light.svg">
    <img alt="Ozton" src="design/lockup.svg" width="292">
  </picture>
</p>

<p align="center">
  <strong>Event robotics framework, native 3D desktop Hub, 3D simulator, and offline Metal iOS companion for VEX V5 in Rust.</strong>
</p>

<p align="center">
  <a href="https://ozton.eli.best">Documentation</a> ·
  <a href="docs/src/getting-started.md">First Robot</a> ·
  <a href="docs/src/sdk-hub.md">Ozton Hub</a> ·
  <a href="docs/src/sdk-ios.md">iOS App</a> ·
  <a href="docs/src/sdk-sim.md">Simulator</a> ·
  <a href="docs/src/sim-components.md">Robot components</a> ·
  <a href="docs/src/design-system.md">Design System</a>
</p>

---

Ozton unifies robot-facing VEX V5 firmware, desktop telemetry/tuning, CAD-driven 3D simulation, and an offline iOS GPS wall-strip scanner in one repository built on [vexide](https://vexide.dev/).

## Repository layout

| Path | Role | Tech |
| --- | --- | --- |
| [`robot/`](robot/) | Robot-facing VEX V5 framework crates (`ozton` facade, drivetrain, tracking, localization, motion, field, diagnostics, UI, runtime) | Rust (`no_std`-friendly, `thumbv7a-vex-v5`) |
| [`hub/ozton-hub/`](hub/ozton-hub/) | **Ozton Hub** desktop app: robot setup, live USB telemetry, 3D field replay, diagnostics, tuning, deploy, and private companion listener | Rust (`eframe` + `wgpu`) |
| [`hub/ozton-cli/`](hub/ozton-cli/) | Headless CLI, JSON-line `serve`, live IPC, and local stdio MCP server (`ozton-cli mcp`) | Rust |
| [`hub/ozton-analysis/`](hub/ozton-analysis/), [`hub/ozton-robot/`](hub/ozton-robot/), [`hub/ozton-v5/`](hub/ozton-v5/) | Binary log decoding & calibration, shared `robot.yaml` schema, and native V5 build/differential upload/slot control | Rust |
| [`hub/ozton-sim*`](hub/) | Rapier 3D physics simulator (`ozton-sim-core`), Onshape CAD importer (`ozton-sim-onshape`), parameter optimizer (`ozton-sim-opt`), and `vex-sdk-mock` bridge (`ozton-sim`) | Rust |
| [`ios/`](ios/) | **Ozton Hub (iOS)**: offline Metal VEX GPS wall-strip scanner, stationary tripod robot reference, private Hub pairing, and JSONL diagnostics | SwiftUI + Metal (Xcode) |
| [`design/`](design/) | **Ozton Design Contract v2.1**: brand SVG masters (`mark.svg`, `lockup.svg`, `lockup-light.svg`), `tokens.json`, and interactive spec HTML | SVG / JSON / HTML |
| [`examples/`](examples/) | Standalone example projects ([28002A practice guide](docs/src/sdk-sim.md#driver-practice); `robot/ozton/examples/first_robot.rs` firmware) | Rust |
| [`docs/`](docs/) | Public mdBook (`docs/src/`, `docs/theme/`) and internal cross-machine runbook ([`docs/agent-workflow.md`](docs/agent-workflow.md)) | mdBook |

## Quick start

### 1. VEX V5 robot firmware

Create a vexide project using the pinned nightly in [`rust-toolchain.toml`](rust-toolchain.toml) (`vexide 0.9.0-beta.1`), then add Ozton:

```toml
[dependencies]
ozton = { git = "https://github.com/gmhs-robotics/ozton", branch = "main" }
```

Pin a tested commit for robot firmware.

```rust
use ozton::prelude::*;

// drivetrain is an assembled, localized differential drive inside an enabled autonomous route.
let motion = Basic::new()
    .with_limits(
        MotionLimits::new()
            .with_wheel_speed(qty!(1.2 m/s))
            .with_angular_acceleration(qty!(12 rad/s^2)),
    )
    .with_settling(
        SettlingConfig::new()
            .with_position_tolerance(qty!(0.75 in))
            .with_heading_tolerance(qty!(2 deg)),
    );

motion
    .move_to_pose(&mut drivetrain, position_xyh!(0 in, 24 in, 0 deg))
    .await?;
```

See [Your first robot](docs/src/getting-started.md) and [`robot/ozton/examples/first_robot.rs`](robot/ozton/examples/first_robot.rs).

### 2. Ozton Hub (desktop) & CLI

Run from a Git checkout on Linux or macOS with Nix and flakes enabled.

```sh
git clone https://github.com/gmhs-robotics/ozton.git
cd ozton
nix run .#hub
```

To connect a phone, follow [Pair an iPhone](docs/src/sdk-hub.md#pair-an-iphone).

Build the headless CLI once for fast log inspection, calibration, or agent MCP access:

```sh
nix develop .#hub -c cargo build --release --manifest-path hub/Cargo.toml -p ozton-cli
./hub/target/release/ozton-cli inspect 1.log
```

Enable the `logging` feature in firmware to write compact binary logs (`1.log`, `2.log`, …) to an SD card or live USB stream. See [Ozton Hub](docs/src/sdk-hub.md) and [Logging and profiling](docs/src/recording.md).

### 3. Ozton Hub (iOS)

On macOS with Xcode 27.2+:

```sh
open "ios/Ozton Hub.xcodeproj"
```

Select the **Ozton Hub** scheme and run on an iPhone simulator (UI/protocol/Metal fixture tests) or physical iPhone (live camera intrinsics and GPS wall-strip scanning). See [Ozton Hub (iOS)](docs/src/sdk-ios.md) and [`ios/README.md`](ios/README.md).

## Documentation map

| Topic | Guide |
| --- | --- |
| Start here | [Introduction](docs/src/introduction.md) · [Architecture](docs/src/architecture.md) · [Your first robot](docs/src/getting-started.md) · [Coordinates & units](docs/src/coordinates.md) |
| Robot framework | [Drivetrains & assists](docs/src/drivetrain.md) · [Tracking & localization](docs/src/localization.md) · [Surface maps](docs/src/surface-maps.md) · [Motion commands](docs/src/motion.md) · [Routes](docs/src/routes.md) · [Programmed autonomous](docs/src/programmed.md) · [Mechanisms](docs/src/mechanisms.md) |
| Hub, iOS & Simulator | [Ozton Hub](docs/src/sdk-hub.md) · [Ozton Hub (iOS)](docs/src/sdk-ios.md) · [3D Simulator](docs/src/sdk-sim.md) · [`robot.yaml`](docs/src/sdk-description.md) · [Building & deploying](docs/src/sdk-deploy.md) |
| Testing & design | [Calibration](docs/src/calibration.md) · [Logging & profiling](docs/src/recording.md) · [Design system](docs/src/design-system.md) · [API map](docs/src/api.md) · [Development](docs/src/development.md) |

Build the book locally with `mdbook build docs` or preview with `mdbook serve docs --open` (or `sh docs/install-mdbook.sh && docs/.bin/mdbook build docs` on Linux x86_64).

## Status and licensing

CI verifies the Rust host/V5 builds, `ozton-hub`, `ozton-cli`, and documentation builds. Physical robot accuracy, live iPhone camera intrinsics/tripod lock, and V5 USB deployment still require validation on real hardware.

Licensed under [MIT](LICENSE-MIT.md) or [Apache 2.0](LICENSE-APACHE.md).
