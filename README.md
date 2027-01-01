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

Open **Robot → Devices** with the port icon in the top bar. Assign Smart Ports under **Physical wiring**, then select **Add a device → Drivetrain**. Choose the left and right motors and any tracking sensors. Select **Done**, save the project and use `#[ozton::main]`. The [28002A example](examples/drivetrain-28002a/src/main.rs) starts its drive with these values.

```rust
let drive = hw.drivetrain;
let tracking = Tracking::new(drive.tracking).await?;
let localization = LocalizationBuilder::new()
    .with_velocity_estimator(drive.velocity)
    .build(&tracking)?;
let drivetrain = Drivetrain::new(drive.model, tracking, localization);
```

Open `Cargo.toml` in Ozton Hub. The repository owns one physical document, `robot.ozton`. Edit component properties in Robot, then use **Save Project**. Build in Hub or run `ozton build` from the trusted project folder. See the [project layout](docs/src/content/docs/architecture.md).

## What is Ozton?

Ozton is a monorepo built on [vexide](https://vexide.dev/) that brings everything a VEX V5 team needs under one roof—from compiling reliable Rust firmware to simulating your Onshape CAD in 3D and replaying real runs.

### Highlights

- **Typed robot framework (`robot/`):** Drivetrains, sensor tracking, localization, autonomous motion and route selection, and typed SI units (`qty!(24 in)`, `qty!(90 deg)`) so inches and metres never mix.
- **Native 3D desktop Hub (`hub/ozton-hub/`):** Configure CAD hardware, watch live USB telemetry, replay recordings on a 3D field, compare runs, and push fast differential uploads.
- **Calibration** aligns independent OZLOG sessions and uses measured robot and iPhone observations to compare them with simulation. Review the fitted models, save them with the project and rebuild firmware. Detected drivetrains apply the saved measurements automatically.
- **CAD-driven 3D simulator (`simulation/`):** Import an Onshape assembly URL, bind Smart Ports, and run your real firmware against Rapier 3D physics, gear ratios, omniwheel rollers, cable-driven lifts and rubber bands, and battery sag.
- **[Ozton for iPhone](ios/README.md)** scans VEX GPS strips and robot AprilTags offline. Pair with Hub to watch live 3D simulations, review MCP connections, control replays, cancel simulation jobs, print project tags and share live poses.
- **One shared log format:** Firmware and Hub use CRC-checked `OZLOG v6` recordings for Brain SD, Controller USB, simulator, and iPhone pose data. Select additive `log-*` channels at build time. With none selected, Ozton compiles out the recorder.

## Design philosophy

A route should run to completion. Users can stop it explicitly or set a timeout. Check clearance during route design and simulation review. Keep clearance checks out of route execution. During calibration, let the route run and record any collisions so the operator can see what happened and fix the route.

## Monorepo layout

| Path | Role |
| --- | --- |
| [`robot/`](robot/) | VEX V5 workspace with the public `ozton` firmware package |
| [`crates/`](crates/) | Shared math, game definitions, robot models, Onshape import, and telemetry |
| [`hub/ozton-hub/`](hub/ozton-hub/) | Native 3D desktop workspace (`GPUI` + `wgpu`) |
| [`hub/ozton-workspace/`](hub/ozton-workspace/) | Project, simulation and recording backend with local IPC |
| [`hub/ozton-mcp/`](hub/ozton-mcp/) | Streamable HTTP MCP server |
| [`simulation/`](simulation/) | Rapier 3D simulator, contact physics, batch runner, and `vex-sdk-mock` bridge |
| [`hub/ozton-analysis/`](hub/ozton-analysis/), [`crates/ozton-robot/`](crates/ozton-robot/), [`hub/ozton-v5/`](hub/ozton-v5/) | Log decoding, CAD hardware extraction, and native V5 build/differential upload |
| [`ios/`](ios/) | SwiftUI + Metal iPhone companion (`Ozton Hub.xcodeproj`) |
| [`examples/`](examples/) | Standalone sample projects (including the 28002A CAD drivetrain) |
| [`docs/`](docs/) | Public documentation website (Astro) and brand assets |

## Getting started

1. Install the [desktop build prerequisites](CONTRIBUTING.md#development-setup), then run `cargo run --locked -p ozton-hub` from this checkout. On NixOS, enter `nix develop` first.
2. Follow the [driving quickstart](examples/drivetrain-28002a/README.md) to run the six-motor starter in simulation and review the recording.
3. Choose **New project…** and an empty folder. Import your assembly, verify wiring and save before building.

Read the [guides](https://ozton.eli.best/docs/) or [Markdown index](https://ozton.eli.best/llms.txt). To build the docs locally, run `cd docs && bun install --frozen-lockfile && bun run dev`.

New to Rust on VEX? Start with the first few chapters of [The Rust Book](https://doc.rust-lang.org/book/) and [vexide’s documentation](https://vexide.dev/docs/).

## Hardware & Status

See [AGENTS.md](AGENTS.md) for workspace boundaries, invariants, and local checks.

CI verifies the Rust framework, Hub, MCP, simulators, iOS simulator build, and documentation site. Physical V5 accuracy, live iPhone camera calibration, and USB deployment require validation on real hardware.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for local verification commands and guidelines.

## License

Dual-licensed under [MIT](LICENSE-MIT.md) or [Apache-2.0](LICENSE-APACHE.md).
