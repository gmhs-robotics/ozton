# Ozton maintainer map

See the [unification plan](unification-plan.md) for proposed changes, migration dependencies and acceptance tests.

Start at the owner of the behavior. The root Cargo workspace covers `hub/`, `crates/`, `tools/xtask/`, and the host libraries in `simulation/`. The `robot/` workspace owns V5 firmware and pulls in shared crates by path. The standalone simulator SDK is the Cargo patch used to run robot binaries on the host.

## Robot

| Change | Start in | Keep separate |
| --- | --- | --- |
| Wire a program or route | [First robot](../examples/first_robot.rs), `robot/ozton-runtime/src/competition/` | Application hardware, gains and mechanism sequences belong in the robot project. |
| Change automatic drivetrain setup | `crates/ozton-robot/src/ozcad/` and `hub/ozton-hub/src/workspaces/robot/sim_config/drivetrain.rs` | Hub previews the same differential assembly that `robot/ozton-macros` and host path generators read. Keep overrides in the CAD bundle and measured corrections in the project profile. |
| Change a driver input | `robot/ozton-motion/src/drive/` | Controllers bind inputs to motions. The executor in `motion/executor.rs` schedules ticks, applies scoped assists and sends commands. Runtime owns mode transitions and chassis stops. |
| Change chassis output or a sensor conversion | `robot/ozton-drivetrain/src/model/` or `robot/ozton-tracking/src/` | Convert hardware units once. Localization consumes timestamped observations. |
| Change pose updates or motion | `robot/ozton-localization/src/localization/` or `robot/ozton-motion/src/` | Pure algorithms live in `ozton-math`. Keep cancellation, braking, and fault handling on the production path. |
| Change telemetry | `crates/ozton-log/` and `robot/ozton-diagnostics/` | Edit the schema at its source. Check decoding in `hub/ozton-analysis/src/log/` and preserve existing recordings. |

## Onshape

[onshape-api](../crates/onshape-api/README.md) owns Onshape REST operations, authentication, and CAD response models. [The Hub and MCP import workflow](../hub/ozton-workspace/src/onshape.rs) loads credentials and pins the workspace to the assembly microversion before fetching geometry. [ozton-onshape-import](../crates/ozton-onshape-import) interprets the fetched CAD, matches robot connectors, and builds the robot bundle. The Hub’s Robot workspace and the `robot_import_onshape` MCP tool use this workflow. The importer depends on the robot model and the Onshape client.

## Hub and companion

- **Add a recording query.** Implement the calculation in `ozton-analysis` and wire it into [session dispatch](../hub/ozton-workspace/src/session.rs). Use the same operation for saved files and approved live snapshots. Declare the argument schema, session scope and read-only status in the [operation inventory](../hub/ozton-workspace/src/commands.rs). Exercise MCP discovery and execution. Keep UI state in `ozton-hub` and local IPC in `ozton-workspace::instance`.
- **Change project loading.** `ozton-robot` owns `robot.yaml`. [ozton-robot-model](../crates/ozton-robot-model) owns the CAD bundle, its migrations, hardware models, and compilation into a robot specification. `ozton-analysis/src/project/` loads the project and recordings. `ozton-hub/src/desktop_project.rs` coordinates the switch between projects.
- **Change the simulated world.** [ozton-simulator](../simulation/ozton-simulator) steps the robot and field, evaluates behavior profiles, and defines the live session protocol. The robot model supplies geometry and device behavior.
- **Change simulated VEX SDK calls.** [vex-sdk-mock](../simulation/vex-sdk-mock) is the standalone Cargo patch that lets firmware run on the host. It translates V5 SDK calls into simulator actions and sensor reads.
- **Change how simulations are built or run.** [ozton-simulation-runner](../simulation/ozton-simulation-runner) builds firmware for the host, launches headless sessions, runs batches, and summarizes outcomes. The Hub uses its build path for interactive sessions.
- **Change hardware or contact measurements.** Start with the [catalog guide](../crates/ozton-robot-model/catalog/README.md). The simulator and Onshape importer use the same compiled hardware records. Product measurements live in per-part TOML files. Rust owns device behavior and connection physics.
- **Change a simulation field.** `crates/ozton-game` owns the portable perimeter and game definitions shared by firmware and Hub. Cargo measures the [Override GLBs](../crates/ozton-game/fields/override) at build time using [piece geometry](../crates/ozton-game/build/piece_geometry.rs), [perimeter measurements](../crates/ozton-game/build/cad.rs) and [fixture node names](../crates/ozton-game/catalog/override). [Stack assembly](../crates/ozton-game/src/catalog/stack.rs) uses those measurements for setup and loader releases. See the [field CAD guide](../crates/ozton-robot-model/catalog/README.md#field-parts-with-cad).
- **Implement a game.** The [field traits](../crates/ozton-game/src/games/mod.rs) separate geometry and static limits (`GameField` and `GameRules`) from match setup and scoring (`Game`). Create one `Referee` per match. Observe each tick once and adjudicate a fresh score whenever needed. Register a season once in [GAMES](../crates/ozton-game/src/simulation/games/project.rs). Each entry holds a static trait object implementing `Season`. Keep canonical layout IDs unique and permanent. The first entry supplies the default for old projects. The `simulation` feature adds the referee, inspection, live controls and optional [behavior item descriptor](../crates/ozton-game/src/simulation/games/controls.rs). The `scene` feature adds CAD placements, material bindings and live transforms. Hub provides widgets, graph execution and rendering.
- **Change recording data.** [Simulation recording](../hub/ozton-analysis/src/recording.rs) owns the mapping from simulator messages to OZLOG records. Live capture and batch runs use the same [scene encoder](../hub/ozton-analysis/src/recording/scene.rs). The [route event reader](../hub/ozton-analysis/src/route.rs) interprets autonomous outcomes for analysis, Inspector and rollouts. [ScoreRecord](../crates/ozton-game/src/simulation/field/record.rs) carries a version, game and field IDs, match totals, referee evidence and a game-owned JSON `state`. Give new state fields compatible defaults. Keep piece kind and variant codes stable within each game. The stream header identifies the game even without scores. Older score frames are converted inside `ozton-game`.
- **Change contact physics.** [ozton-rigid-body](../crates/ozton-rigid-body) compiles the shared material and contact catalogs and provides collider helpers. [Field surface assignments](../crates/ozton-game/catalog/surfaces) belong to `ozton-game`. The solver lives in `ozton-simulator` and the [hardware catalog](../crates/ozton-robot-model/catalog) lives in `ozton-robot-model`.
- **Change field rendering.** `ozton-scene` uses the shared geometry and [versioned vision map](../crates/ozton-game/catalog/vision.md). Regenerate the typed Swift constants with the command in the map README. Desktop scene construction lives in `ozton-hub/src/scene/` and GPU work in `render3d/`. Check both consumers after any format change.
- **Change companion observations.** Start with [the companion protocol](../hub/ozton-hub/companion/v1/README.md) and `ios/OztonHub/App/`. `RobotReferenceGate` decides which observations to accept. `RobotTagMountStorage` persists mounts. Use the Xcode simulator for interface checks and a phone for camera validation.
- **Change deployment.** `ozton-analysis/src/project/starter.rs` scaffolds the robot application. `ozton-analysis/src/deploy/` stages firmware in Hub and verifies artifacts for Hub and MCP. `ozton-v5` owns binary conversion and device transport. A build or test must never initiate an upload.

## Distribution checks

The [SDK plan](../tools/xtask/sdk.toml) lists the shared crates, standalone workspaces and extra files shipped with each desktop package. Run `cargo xtask stage-sdk <destination>` from the checkout with a new destination directory. Packaging reads tracked files from Git. Nix passes an already filtered source tree to the same command.

## Local checks

Run from the repository root in the project development shell. Narrow the loop with `-p PACKAGE` while editing.

```sh
(cd robot && cargo check --workspace --all-targets --locked --features ozton/logging)
(cd robot && cargo check --locked -p ozton --examples --target thumbv7a-vex-v5)
cargo check --workspace --all-targets --locked
cargo test --workspace --lib --locked
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo check --manifest-path simulation/vex-sdk-mock/Cargo.toml --locked --all-targets
bun run --cwd docs build
```

Use the [Hub command guide](../hub/ozton-hub/AGENTS.md) for recording analysis.
