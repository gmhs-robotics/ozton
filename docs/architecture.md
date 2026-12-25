# Ozton maintainer map

Start at the owner of the behavior. Put a new responsibility in a sibling module and keep the existing public import path when moving an implementation. The robot and Hub have separate Cargo workspaces. The simulator SDK has its own manifest and lockfile.

## Robot

| Change | Start in | Keep separate |
| --- | --- | --- |
| Wire a program or route | [First robot](../robot/ozton/examples/first_robot.rs), `robot/ozton-runtime/src/competition/` | Application hardware, gains and mechanism sequences belong in the robot project. |
| Change a driver input | `robot/ozton-motion/src/drive/` | Controllers construct commands, assists modify inputs, and steps send commands to the drive model. |
| Change chassis output or a sensor conversion | `robot/ozton-drivetrain/src/model/` or `robot/ozton-tracking/src/` | Convert hardware units once. Localization consumes timestamped observations. |
| Change pose updates or motion | `robot/ozton-localization/src/localization/` or `robot/ozton-motion/src/` | Pure algorithms live in `ozton-math`. Keep cancellation, braking, and fault handling on the production path. |
| Change telemetry | `robot/ozton-log/` and `robot/ozton-diagnostics/` | Edit the schema at its source. Check decoding in `hub/ozton-analysis/src/log/` and preserve existing recordings. |

## Hub and companion

- **Add a recording query.** Implement the calculation in `ozton-analysis` and wire it into [session dispatch](../hub/ozton-workspace/src/session.rs). Both the Hub’s live snapshot and CLI file input use that function. Add usage, MCP argument types, session scope, and read-only status to the [command inventory](../hub/ozton-cli/src/commands.rs). Exercise CLI, `serve`, and MCP discovery. Keep UI state in `ozton-hub` and local IPC in `ozton-workspace::instance`.
- **Change project loading.** `ozton-robot` owns `robot.yaml`. `ozton-sim-core/src/spec/bundle/` owns the CAD bundle format and migration. `ozton-analysis/src/project/` loads the project and recordings. `ozton-hub/src/desktop_project.rs` coordinates the switch between projects.
- **Change simulation.** Import CAD in `ozton-sim-onshape`, implement dynamics and sensors in `ozton-sim-core`, and run batches in `ozton-sim-opt`. `ozton-sim` maps firmware SDK calls onto that world. The desktop owns process control and display.
- **Change hardware or contact measurements.** Start with the [catalog guide](../hub/ozton-sim-core/catalog/README.md). The simulator and Onshape importer use the same compiled hardware records. Product measurements live in per-part TOML files. Rust owns device behavior and connection physics.
- **Change a event field.** `common/ozton-game` owns the portable perimeter and game definitions shared by firmware and Hub. Cargo measures the [Override GLBs](../assets/fields/override) at build time using [piece geometry](../common/ozton-game/build/piece_geometry.rs), [perimeter measurements](../common/ozton-game/build/cad.rs) and [fixture node names](../common/ozton-game/catalog/override). [Stack assembly](../common/ozton-game/src/catalog/stack.rs) uses those measurements for setup and loader releases. See the [field CAD guide](../hub/ozton-sim-core/catalog/README.md#field-parts-with-cad).
- **Implement a game.** The [field traits](../common/ozton-game/src/games/mod.rs) separate geometry and static limits (`GameField` and `GameRules`) from match setup and scoring (`Game`). Create one `Referee` per match. Observe each tick once and adjudicate a fresh score whenever needed. Register a season once in [GAMES](../common/ozton-game/src/simulation/games/project.rs). Each entry holds a static trait object implementing `Season`. Keep canonical layout IDs unique and permanent. The first entry supplies the default for old projects. The `simulation` feature adds the referee, inspection, live controls and optional [behavior item descriptor](../common/ozton-game/src/simulation/games/controls.rs). The `scene` feature adds CAD placements, material bindings and live transforms. Hub provides widgets, graph execution and rendering.
- **Change recording data.** [ScoreRecord](../common/ozton-game/src/simulation/field/record.rs) carries a version, game and field IDs, match totals, referee evidence and a game-owned JSON `state`. Give new state fields compatible defaults. Keep piece kind and variant codes stable within each game. The stream header identifies the game even without scores. Older score frames are converted inside `ozton-game`.
- **Change contact physics.** [ozton-physics](../common/ozton-physics) compiles the shared material and contact catalogs and provides collider helpers. [Field surface assignments](../common/ozton-game/catalog/surfaces) belong to `ozton-game`. The robot solver and [hardware catalog](../hub/ozton-sim-core/catalog) live in `ozton-sim-core`.
- **Change field rendering.** `ozton-scene` uses the shared geometry and [versioned vision map](../assets/field-map/README.md). Regenerate the typed Swift constants with the command in the map README. Desktop scene construction lives in `ozton-hub/src/scene/` and GPU work in `render3d/`. Check both consumers after any format change.
- **Change companion observations.** Start with `companion/v1/` and `ios/OztonHub/App/`. `RobotReferenceGate` decides which observations to accept. `RobotTagMountStorage` persists mounts. Use the Xcode simulator for tests and a phone for camera validation.
- **Change deployment.** `ozton-analysis/src/deploy/` stages and verifies builds. `ozton-v5` owns device transport. A build or test must never initiate an upload.

## Local checks

Run from the repository root in the project development shell. Narrow the loop with `-p PACKAGE` while editing.

```sh
cargo check --workspace --all-targets --locked
cargo check --workspace --all-targets --locked --features ozton/logging
cargo check --locked -p ozton --examples --target thumbv7a-vex-v5
cargo test --workspace --locked
bash hub/check-boundaries.sh
cargo check --manifest-path hub/Cargo.toml --workspace --all-targets --locked
cargo test --manifest-path hub/Cargo.toml --workspace --locked
cargo test --manifest-path hub/ozton-sim/Cargo.toml --locked --lib
cargo test --manifest-path hub/Cargo.toml --locked -p ozton-cli --test standalone -- --ignored
bun run --cwd docs build
```

Use the [agent workflow](agent-workflow.md) for platform checks and [Hub command guide](../hub/ozton-hub/AGENTS.md) for recording analysis.
