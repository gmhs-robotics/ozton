<h1 align="center">
  <picture>
    <source media="(prefers-color-scheme: dark)" srcset="docs/public/assets/lockup.svg">
    <source media="(prefers-color-scheme: light)" srcset="docs/public/assets/lockup-light.svg">
    <img alt="Ozton" src="docs/public/assets/lockup.svg" width="260">
  </picture>
</h1>

<p align="center">
  <a href="https://ozton.eli.best"><img alt="Documentation" src="https://img.shields.io/badge/Docs-ozton.eli.best-F5C518?style=flat-square&labelColor=1B1D22"></a>
  <a href="https://github.com/gmhs-robotics/ozton/actions"><img alt="CI" src="https://img.shields.io/github/actions/workflow/status/gmhs-robotics/ozton/rust.yml?style=flat-square&label=CI&labelColor=1B1D22"></a>
  <a href="https://vexide.dev/"><img alt="Built on vexide" src="https://img.shields.io/badge/built%20on-vexide%200.9-53CCE9?style=flat-square&labelColor=1B1D22"></a>
  <a href="LICENSE-MIT.md"><img alt="License" src="https://img.shields.io/badge/license-MIT%20%2F%20Apache--2.0-8B8D95?style=flat-square&labelColor=1B1D22"></a>
</p>

<p align="center">
  Open-source Rust framework for VEX V5, native 3D desktop Hub, CAD-driven simulator, and iPhone companion.
</p>

In **Robot → Wiring**, assign the Smart Ports. **Robot → Drivetrain** detects a differential drive from the CAD assembly. Save the project and use `#[ozton::main("cad/robot.ozcad")]`. The [28002A example](examples/drivetrain-28002a/src/main.rs) starts its drive with these values.

```rust
let tracking = Tracking::new(hw.tracking).await?;
let localization = LocalizationBuilder::new()
    .with_velocity_estimator(hw.velocity)
    .build(&tracking)?;
let drivetrain = Drivetrain::new(hw.model, tracking, localization);
```

Without CAD, start with [first_robot.rs](examples/first_robot.rs).

```rust
use std::time::Duration;

use ozton::{prelude::*, vexide::prelude::*};

const ARCADE: Arcade = Arcade::new();

struct Robot {
    drivetrain: Drivetrain<Differential>,
    controller: Controller,
}

impl Robot {
    async fn forward(&mut self, _ctx: RunContext) -> ControlResult {
        let input = ArcadeInput {
            forward: 0.25,
            turn: 0.0,
        };
        ARCADE
            .hold(input, Duration::from_millis(500))
            .run(&mut self.drivetrain)
            .await?;
        Ok(())
    }

    async fn driver(&mut self, _ctx: RunContext) -> ControlResult {
        ARCADE
            .drive(|| {
                self.controller.state().map(|input| ArcadeInput {
                    forward: input.left_stick.y(),
                    turn: input.right_stick.x(),
                })
            })
            .run(&mut self.drivetrain)
            .await?;
        Ok(())
    }
}

#[ozton::main]
async fn main(p: Peripherals) -> InitResult<Runtime<Robot>> {
    let model = Differential::new(
        [Motor::new(p.port_1, Gearset::Green, Direction::Reverse)],
        [Motor::new(p.port_2, Gearset::Green, Direction::Forward)],
    );
    let robot = Robot {
        drivetrain: Drivetrain::new(model, (), ()),
        controller: p.primary_controller,
    };
    let ui = Ui::builder(p.display).build();
    Ok(Runtime::new(robot)
        .with_ui(ui)
        .with_drivetrain(|r| &mut r.drivetrain)
        .driver(Robot::driver)
        .routes([Route::new("Forward", Robot::forward)]))
}
```

## What is Ozton?

Ozton is a monorepo built on [vexide](https://vexide.dev/) that brings everything a VEX V5 team needs under one roof—from compiling reliable Rust firmware to simulating your Onshape CAD in 3D and replaying real runs.

### Highlights

- **Typed robot framework (`robot/`):** Drivetrains, sensor tracking, localization, autonomous motion and route selection, and typed SI units (`qty!(24 in)`, `qty!(90 deg)`) so inches and metres never mix.
- **Native 3D desktop Hub (`hub/ozton-hub/`):** Configure `robot.yaml`, watch live USB telemetry, replay recordings on a 3D field, compare runs, and push fast differential uploads.
- **[Calibration](docs/src/content/docs/hub.mdx#calibrate-a-robot)** pairs simulator and physical OZLOG runs with optional iPhone robot-tag observations. Review the fitted models, save them with the project and rebuild firmware. Detected drivetrains apply the saved measurements automatically.
- **CAD-driven 3D simulator (`simulation/`):** Import an Onshape assembly URL, bind Smart Ports, and run your real firmware against Rapier 3D physics, gear ratios, omniwheel rollers, [cable-driven lifts and rubber bands](docs/src/content/docs/sim-components.mdx#route-a-cable-through-a-cascading-lift), and battery sag.
- **[Ozton for iPhone](docs/src/content/docs/ios.mdx)** scans VEX GPS strips and robot AprilTags offline. Pair with Hub to watch live 3D simulations, review MCP connections, control replays, cancel simulation jobs, print project tags and share live poses.
- **One shared log format:** Firmware and Hub use CRC-checked `OZLOG v5` recordings for Brain SD, Controller USB, simulator, and iPhone pose data. Select additive `log-*` channels at build time. With none selected, Ozton compiles out the recorder.

## Monorepo layout

| Path | Role |
| --- | --- |
| [`robot/`](robot/) | VEX V5 workspace with the public `ozton` firmware package |
| [`crates/`](crates/) | Shared math, game definitions, robot models, Onshape import, and telemetry |
| [`hub/ozton-hub/`](hub/ozton-hub/) | Native 3D desktop workspace (`GPUI` + `wgpu`) |
| [`hub/ozton-workspace/`](hub/ozton-workspace/) | Project, simulation and recording backend with local IPC |
| [`hub/ozton-mcp/`](hub/ozton-mcp/) | Streamable HTTP MCP server |
| [`simulation/`](simulation/) | Rapier 3D simulator, contact physics, batch runner, and `vex-sdk-mock` bridge |
| [`hub/ozton-analysis/`](hub/ozton-analysis/), [`crates/ozton-robot/`](crates/ozton-robot/), [`hub/ozton-v5/`](hub/ozton-v5/) | Log decoding, `robot.yaml` schema, and native V5 build/differential upload |
| [`ios/`](ios/) | SwiftUI + Metal iPhone companion (`Ozton Hub.xcodeproj`) |
| [`examples/`](examples/) | Standalone sample projects (including the 28002A CAD drivetrain) |
| [`docs/`](docs/) | Public documentation website (Astro) and [branding](docs/src/content/docs/branding.md) |

## Try the simulator

[Compare routes in one build](docs/src/content/docs/simulator.mdx#compare-routes-in-one-build) through Hub MCP and watch active simulation jobs on the paired iPhone.

Download Ozton Hub, clone the matching release tag and drive the six-motor 28002A drivetrain with a gamepad or the on-screen controller. The desktop download includes the demo executable. See the [driving quickstart](examples/drivetrain-28002a/README.md).

## Getting Started

1. **Read the docs:** Start at **[ozton.eli.best](https://ozton.eli.best)** or [Your first robot](docs/src/content/docs/getting-started.mdx). Agents can use the [Markdown index](https://ozton.eli.best/llms.txt) to fetch individual guides.
2. **Try the desktop Hub & simulator:** Download Ozton Hub from [GitHub Releases](https://github.com/gmhs-robotics/ozton/releases) and see the [installation guide](docs/releases.md). On NixOS, use the [Ozton flake module](docs/src/content/docs/hub.mdx#linux-with-nix-flakes) to install Hub with V5 and iPhone USB support. To launch Hub directly on Linux, run
   ```sh
   nix run github:gmhs-robotics/ozton
   ```
   To develop from a checkout, run `cargo run -p ozton-hub` from the repository root. See [development setup](CONTRIBUTING.md#development-setup) for native dependencies. For a sample simulation, open `examples/drivetrain-28002a/Cargo.toml`, pick **Field → + Source → Simulation**, and drive with a V5 Controller, gamepad, or the on-screen controller.
3. **Create a robot:** In Hub, choose **New**, enter a name, and select an empty folder. Hub writes a Cargo project with the pinned toolchain and `ozton` as its single dependency. Edit `src/main.rs` and use **Firmware → Build** to stage it. For an existing firmware project, add the Ozton dependency using a released tag:
   ```toml
   [dependencies]
   ozton = { git = "https://github.com/gmhs-robotics/ozton", tag = "v1.0.0" }
   ```
   In a local checkout before the first release, use `OZTON_FIRMWARE_PATH="$PWD/robot/ozton" cargo run -p ozton-hub` to scaffold against your checkout.
4. **Build the docs locally:**
   ```sh
   cd docs && bun install && bun run dev
   ```

New to Rust on VEX? Start with the first few chapters of [The Rust Book](https://doc.rust-lang.org/book/) and [vexide’s documentation](https://vexide.dev/docs/).

## Hardware & Status

See the [maintainer map](docs/architecture.md) for code ownership, dependencies, and local checks.

CI verifies the Rust framework, Hub, MCP, simulators, iOS simulator build, and documentation site. Physical V5 accuracy, live iPhone camera calibration, and USB deployment require validation on real hardware.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for local verification commands and guidelines.

## License

Dual-licensed under [MIT](LICENSE-MIT.md) or [Apache-2.0](LICENSE-APACHE.md).
