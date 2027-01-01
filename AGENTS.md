# Rust coding guidelines

* Prioritize code correctness and clarity. Speed and efficiency are secondary priorities unless otherwise specified.
* Do not write organizational or comments that summarize the code. Comments should only be written in order to explain "why" the code is written in some way in the case there is a reason that is tricky / non-obvious.
* Prefer implementing functionality in existing files unless it is a new logical component. Avoid creating many small files.
* Avoid using functions that panic like `unwrap()`, instead use mechanisms like `?` to propagate errors. (Workspace Clippy lints deny `unwrap_used`, `expect_used`, and `panic` outside tests.)
* Be careful with operations like indexing which may panic if the indexes are out of bounds.
* Never silently discard errors with `let _ =` on fallible operations. Always handle errors appropriately:
  - Propagate errors with `?` when the calling function should handle them
  - Log or surface errors when you need to ignore them intentionally so failures stay visible (for example, `detach_and_log_err(cx)` in GPUI)
  - Use explicit error handling with `match` or `if let Err(...)` when you need custom logic
  - Example: avoid `let _ = client.request(...).await?;` - use `client.request(...).await?;` instead
* When implementing async operations that may fail, ensure errors propagate to the UI layer so users get meaningful feedback.
* Avoid creative additions unless explicitly requested.
* Use full words for variable names (no abbreviations like "q" for "queue").
* Use variable shadowing to scope clones in async contexts for clarity, minimizing the lifetime of borrowed references.
  Example:
  ```rust
  executor.spawn({
      let task_ran = task_ran.clone();
      async move {
          *task_ran.borrow_mut() = true;
      }
  });
  ```

# Architecture

## Workspace boundaries

| Workspace / area | Owns |
| --- | --- |
| Root (`Cargo.toml`) — `crates/` | Shared host/firmware libraries: `ozton-math` (SI units, control math), `ozton-log` (`OZLOG v6` codec), `ozton-game` (portable perimeter, season traits, CAD-measured game pieces, GPS vision map), `ozton-rigid-body` (materials, contacts, colliders), `ozton-robot` (physical wiring and explicit device resolution), `ozton-robot-model` (CAD bundle, hardware TOML catalog, compiled robot spec), `onshape-api` & `ozton-onshape-import`. |
| Root (`Cargo.toml`) — `simulation/` | `ozton-simulator` (Rapier 3D physics, component simulation, behavior profiles, live session protocol) and `ozton-simulation-runner` (host firmware builds, headless runner, shared batch/job pool). |
| Root (`Cargo.toml`) — `hub/` | `ozton-analysis` (`OZLOG` decode, recording, telemetry queries, firmware staging/verification), `ozton-v5` (V5 binary/transport), `ozton-workspace` (shared project/sim/capture/recording backend + IPC), `ozton-mcp` (Streamable HTTP MCP frontend), `ozton-scene` (headless field/CAD scene, finishes, replay), `ozton-graphics` (pacing/upscaling), `ozton-hub` (GPUI + `wgpu` desktop app, companion listener). |
| Root (`Cargo.toml`) — `tools/xtask/` | Codegen and packaging (`themes`, `stage-sdk`). |
| `robot/Cargo.toml` | VEX V5 (`vexide`) firmware crates pulled together by `ozton`: `ozton-drivetrain`, `ozton-tracking`, `ozton-localization`, `ozton-motion`, `ozton-runtime`, `ozton-ui`, `ozton-diagnostics`, `ozton-macros`. |
| `simulation/vex-sdk-mock/` | Standalone Cargo patch translating V5 SDK calls into host simulator actions and sensors. |
| `ios/Ozton Hub.xcodeproj` | SwiftUI + Metal iPhone companion (GPS/AprilTag vision, 60 Hz Metal live rendering, remote monitoring/approvals). |
| `docs/` | Astro documentation site and brand SVGs (`docs/public/assets/`). |

## Core invariants

### One format, one code path
* `OZLOG v6` (`crates/ozton-log/FORMAT.md`) is the single format for live telemetry, SD/USB `.log` recordings, simulator captures, and iPhone pose streams. Files and live streams are transports wrapping `OZLOG`, not separate formats.
* When replacing or unifying an implementation, retire the old path in the same change. Do not keep parallel streaming stacks, duplicate physics/playback worker threads, or compatibility branches alive side by side.
* Route shared commands, settings, and event models through one backend (`ozton-workspace`) across desktop Hub, its embedded HTTP MCP listener, USB, Replay, and Simulation. Agent access requires an open Hub and a revocable per-client key. Use `recent_activity` before launching new simulations. Field sessions own one robot and one operator-selected field. Source capabilities govern admission and controls. Choose the field before sources and lock it during live use. In an open project, recording starts automatically with the first ready source, interleaves native OZLOG frames into one file per session and honors manual pause. Preview stays in memory. Keep one project-wide save action.

### Define hardware and physical data once
* Keep robot-specific ports, dimensions, tuned gains, and match routines in robot application repos, never in Ozton library defaults.
* Hub opens the Cargo package. Store game and optional relative robot/runs paths in `package.metadata.ozton`, upload settings in `package.metadata.v5` and application features in Cargo. `robot.ozton` is the required physical assembly. Use `#[ozton::main]` with generated Hardware. Behavior graphs and simulation tests stay separate. Preserve recordings under `.ozton/runs/`.
* Put static part, material, and contact data in build-time TOML catalogs (`crates/ozton-robot-model/catalog/`, `crates/ozton-rigid-body/catalog/`, `crates/ozton-game/catalog/`) keyed by stable string IDs rather than scattered constants or hardcoded enums.
* Match real VEX catalog parts in CAD import; leave custom parts to user configuration instead of adding importer workarounds.

### Real physics, no shortcuts
* Reuse the Rapier physics engine for simulation, replay mechanism reconstruction, cables/strings, rubber bands, chains, loaders, and field pieces. Derive behavior from CAD geometry, joints, contacts, and catalog measurements; never encode robot-specific outcomes in the simulator.
* Get performance from simplified-but-accurate colliders and Rapier sleeping—never manually freeze pieces or run fake settle passes.
* Robot assemblies collide with themselves; every physical component has intersectable geometry.
* Isolate game-specific fields, scoring, and fixtures inside `ozton-game` behind traits built on `portable.rs`. Keep the competition clock/timer outside `ozton-game`.

### Firmware, motion, and coordinates
* Use SI units (`uom` / `qty!`). Field and robot coordinates are right / forward / up (`+X` right, `+Y` forward, `+Z` up); zero heading faces `+Y`, positive yaw turns left (CCW); `position_xyzh!`. glTF viewport coordinates map to `(right, up, -forward)`.
* Preserve `vexide`'s single-owner model. Only devices explicitly created in Hub become top-level `hw.*` fields, initialized before `.compete().await`. A named drivetrain owns its selected left/right motors and tracking sources. Never infer membership from CAD or expose raw ports.
* Motion API: passive `Drivetrain { model, tracking, localization }`, `const`-constructible controllers, assists independent of the controller, executed via `controller.action.run(&mut drivetrain).await?`. Use `drivetrain.at(offset)` for a borrowed robot-local reference on field targets. Keep localization at the drive origin.
* Routes live only in compiled Rust (`Route::new`). Direct motion commands never search or replan. Use `MotionMap` for design-time and simulation clearance checks. Do not add runtime clearance guards. Cancel routes only on explicit user stops or user-configured timeouts. Record contacts for calibration and correct the route from the evidence.
* Default firmware compiles out logging; additive `log-*` / `logging` / `logging-all` features enable recording. Preserve safety invariants, competition disable behavior and hardware fault propagation. Calibration uses production actuation, localization, motion, and safety code.

### Hub UI, scope, and iOS companion
* Keep the Robot workspace contextual (feature tree above selection-specific properties; hide controls irrelevant to the selection) and separate project settings from robot settings. Reuse the main viewport/camera instead of spawning extra cameras or popups.
* What is rendered must reflect physical/recorded truth: never fabricate poses across sample gaps. Show the static field layout when a source has no game-piece track. Use source data for dynamic pieces and fixtures. Keep robot estimates separate from measured events, contact judgments, scoring and calibration.
* Do not turn Ozton into a general CAD editor; only author what CAD cannot express (wiring, bands, strings, manual AprilTag placement, behaviors). AprilTag placement is manual only—do not add an automatic packing solver.
* iOS live views over HTTPS use 60 Hz Metal pose streaming over cached display meshes. JPEG rendering serves local HTTP live views, inspection/picking stills, and oversized-mesh fallback.

### MCP, simulation jobs, and hardware safety
* MCP only inspects, executes, and tests compiled code—never edits/authors code or invents routes.
* Never trigger physical V5 firmware uploads or start/stop/actuate a real robot through MCP, analysis, tuning, or tests. Build and upload are independent; never assume the latest staged build is intended; only build trusted projects.
* Run simulation sweeps through the shared job runner (`sim_job_submit` / `sim_job_status` / `sim_job_cancel`) with paired seeds and explicit goals/behaviors rather than spawning uncoordinated Cargo or simulator pools.
* Keep camera observations independent of robot localization and simulation controls.

## Change propagation

When you modify a source on the left, update or regenerate everything on the right in the same change:

| If you change… | Also update / run… |
| --- | --- |
| `crates/ozton-log/FORMAT.md` | Keep the Rust codec and Swift implementation in sync and verify decoding in `ozton-analysis` and `ios/`. |
| `hub/ozton-hub/themes/` | Run `cargo xtask themes` (CI checks `--check`) to regenerate SwiftUI palettes. |
| `crates/ozton-game/catalog/game.toml` `[vision]` | Bump `revision` for geometry changes; run `cargo run --locked -p ozton-scene --no-default-features --example field_swift -- --write` (CI checks `--check`). |
| Workspace crate membership | Set `<crate>.opt-level = 0` under `[profile.dev.package]` in every workspace that builds it (`Cargo.toml`, `robot/Cargo.toml`); update `tools/xtask/sdk.toml` if shipped with the desktop SDK. |
| Catalog TOML or field GLBs | Rebuild the owning crate (`ozton-robot-model`, `ozton-rigid-body`, or `ozton-game`); Cargo build scripts regenerate constants automatically. |
| Workspace / MCP operations | Implement once in `ozton-analysis` / `ozton-workspace`, declare schema and read-only scope in `hub/ozton-workspace/src/commands.rs`, and wire dispatch in `hub/ozton-workspace/src/session.rs`. |
| Companion wire contract or iOS client | Keep `hub/ozton-hub/companion/v1/README.md` and `ios/OztonHub/` in lockstep (additive fields only on v1). |
| Brand SVGs (`docs/public/assets/lockup*.svg`, `mark.svg`) | Update `hub/ozton-hub/src/ui/icons.rs`, `nix/ozton-hub.nix`, and `.github/workflows/robot-hub.yml` if paths change. |
| Any invariant, API, path, or command documented here | Update or delete the affected line in `AGENTS.md` (and any contradicting crate README or `CONTRIBUTING.md`) in the same change. |

## Detailed contracts

Read these only when working in their domain:

* **OZLOG wire schema:** `crates/ozton-log/FORMAT.md`
* **Hardware, material, and field CAD catalogs:** `crates/ozton-robot-model/catalog/README.md`
* **VEX GPS field vision map:** `crates/ozton-game/catalog/vision.md`
* **Companion HTTP/Metal streaming protocol v1:** `hub/ozton-hub/companion/v1/README.md`
* **iOS companion architecture and tripod/vision rules:** `ios/README.md`

# Timers in tests

* In GPUI tests, prefer GPUI executor timers over `smol::Timer::after(...)` when you need timeouts, delays, or to drive `run_until_parked()`:
  - Use `cx.background_executor().timer(duration).await` (or `cx.background_executor.timer(duration).await` in `TestAppContext`) so the work is scheduled on GPUI's dispatcher.
  - Avoid `smol::Timer::after(...)` for test timeouts when you rely on `run_until_parked()`, because it may not be tracked by GPUI's scheduler and can lead to "nothing left to run" when pumping.

# GPUI

GPUI is a UI framework which also provides primitives for state and concurrency management.

## Context

Context types allow interaction with global state, windows, entities, and system services. They are typically passed to functions as the argument named `cx`. When a function takes callbacks they come after the `cx` parameter.

* `App` is the root context type, providing access to global state and read and update of entities.
* `Context<T>` is provided when updating an `Entity<T>`. This context dereferences into `App`, so functions which take `&App` can also take `&Context<T>`.
* `AsyncApp` and `AsyncWindowContext` are provided by `cx.spawn` and `cx.spawn_in`. These can be held across await points.

## `Window`

`Window` provides access to the state of an application window. It is passed to functions as an argument named `window` and comes before `cx` when present. It is used for managing focus, dispatching actions, directly drawing, getting user input state, etc.

## Entities

An `Entity<T>` is a handle to state of type `T`. With `thing: Entity<T>`:

* `thing.entity_id()` returns `EntityId`
* `thing.downgrade()` returns `WeakEntity<T>`
* `thing.read(cx: &App)` returns `&T`.
* `thing.read_with(cx, |thing: &T, cx: &App| ...)` returns the closure's return value.
* `thing.update(cx, |thing: &mut T, cx: &mut Context<T>| ...)` allows the closure to mutate the state, and provides a `Context<T>` for interacting with the entity. It returns the closure's return value.
* `thing.update_in(cx, |thing: &mut T, window: &mut Window, cx: &mut Context<T>| ...)` takes a `AsyncWindowContext` or `VisualTestContext`. It's the same as `update` while also providing the `Window`.

Within the closures, the inner `cx` provided to the closure must be used instead of the outer `cx` to avoid issues with multiple borrows.

Trying to update an entity while it's already being updated must be avoided as this will cause a panic.

`WeakEntity<T>` is a weak handle. It has `read_with`, `update`, and `update_in` methods that work the same, but always return an `anyhow::Result` so that they can fail if the entity no longer exists. This can be useful to avoid memory leaks - if entities have mutually recursive handles to each other they will never be dropped.

## Concurrency

All use of entities and UI rendering occurs on a single foreground thread.

`cx.spawn(async move |cx| ...)` runs an async closure on the foreground thread. Within the closure, `cx` is `&mut AsyncApp`.

When the outer cx is a `Context<T>`, the use of `spawn` instead looks like `cx.spawn(async move |this, cx| ...)`, where `this: WeakEntity<T>` and `cx: &mut AsyncApp`.

To do work on other threads, `cx.background_spawn(async move { ... })` is used. Often this background task is awaited on by a foreground task which uses the results to update state.

Both `cx.spawn` and `cx.background_spawn` return a `Task<R>`, which is a future that can be awaited upon. If this task is dropped, then its work is cancelled. To prevent this one of the following must be done:

* Awaiting the task in some other async context.
* Detaching the task via `task.detach()` or `task.detach_and_log_err(cx)`, allowing it to run indefinitely.
* Storing the task in a field, if the work should be halted when the struct is dropped.

A task which doesn't do anything but provide a value can be created with `Task::ready(value)`.

## Elements

The `Render` trait is used to render some state into an element tree that is laid out using flexbox layout. An `Entity<T>` where `T` implements `Render` is sometimes called a "view".

Example:

```rust
struct TextWithBorder(SharedString);

impl Render for TextWithBorder {
    fn render(&mut self, _window: &mut Window, _cx: &mut Context<Self>) -> impl IntoElement {
        div().border_1().child(self.0.clone())
    }
}
```

Since `impl IntoElement for SharedString` exists, it can be used as an argument to `child`. `SharedString` is used to avoid copying strings, and is either an `&'static str` or `Arc<str>`.

UI components that are constructed just to be turned into elements can instead implement the `RenderOnce` trait, which is similar to `Render`, but its `render` method takes ownership of `self` and receives `&mut App` instead of `&mut Context<Self>`. Types that implement this trait can use `#[derive(IntoElement)]` to use them directly as children.

The style methods on elements are similar to those used by Tailwind CSS.

If some attributes or children of an element tree are conditional, `.when(condition, |this| ...)` can be used to run the closure only when `condition` is true. Similarly, `.when_some(option, |this, value| ...)` runs the closure when the `Option` has a value.

## Input events

Input event handlers can be registered on an element via methods like `.on_click(|event, window, cx: &mut App| ...)`.

Often event handlers will want to update the entity that's in the current `Context<T>`. The `cx.listener` method provides this - its use looks like `.on_click(cx.listener(|this: &mut T, event, window, cx: &mut Context<T>| ...)`.

## Actions

Actions are dispatched via user keyboard interaction or in code via `window.dispatch_action(SomeAction.boxed_clone(), cx)` or `focus_handle.dispatch_action(&SomeAction, window, cx)`.

Actions with no data are defined with the `actions!(some_namespace, [SomeAction, AnotherAction])` macro call. Otherwise the `Action` derive macro is used. Doc comments on actions are displayed to the user.

Action handlers can be registered on an element via the event handler `.on_action(|action, window, cx| ...)`. Like other event handlers, this is often used with `cx.listener`.

## Notify

When a view's state has changed in a way that may affect its rendering, it should call `cx.notify()`. This will cause the view to be rerendered. It will also cause any observe callbacks registered for the entity with `cx.observe` to be called.

## Entity events

While updating an entity (`cx: Context<T>`), it can emit an event using `cx.emit(event)`. Entities register which events they can emit by declaring `impl EventEmitter<EventType> for EntityType {}`.

Other entities can then register a callback to handle these events by doing `cx.subscribe(other_entity, |this, other_entity, event, cx| ...)`. This will return a `Subscription` which deregisters the callback when dropped. Typically `cx.subscribe` happens when creating a new entity and the subscriptions are stored in a `_subscriptions: Vec<Subscription>` field.

# Build guidelines

Run checks from the repository root (in the Nix dev shell on NixOS) so all workspaces share one `target/`. Narrow the loop with `-p PACKAGE` while iterating, then verify the affected workspace(s):

```sh
# Desktop Hub, simulator, shared crates
cargo check --workspace --all-targets --locked
cargo test --workspace --lib --locked
cargo clippy --workspace --all-targets --locked -- -D warnings

# Standalone simulator V5 SDK patch
cargo check --manifest-path simulation/vex-sdk-mock/Cargo.toml --all-targets --locked

# V5 firmware workspace (include logging when touching telemetry)
cargo check --manifest-path robot/Cargo.toml --workspace --all-targets --locked --features ozton/logging
cargo clippy --manifest-path robot/Cargo.toml --workspace --all-targets --locked --features ozton/logging -- -D warnings
cargo run --locked -p ozton-hub --bin ozton -- build examples/drivetrain-28002a

# Generated palettes / vision map drift checks
cargo xtask themes --check
cargo run --locked -p ozton-scene --no-default-features --example field_swift -- --check
```

For `ios/` (macOS with Xcode):

```sh
xcodebuild -project "ios/Ozton Hub.xcodeproj" -scheme "Ozton Hub" \
  -configuration Debug -destination 'generic/platform=iOS Simulator' build
```

# Commit & pull request hygiene

* Use conventional commit messages (`feat:`, `fix:`, `docs:`, `refactor:`, `chore:`).
* State explicitly in PR descriptions and handoffs when physical V5 hardware, real iPhone camera, or field testing has not been run.

# Rules Hygiene

This root `AGENTS.md` is the single agent instruction file for Ozton and is read by every session. Keep it accurate, short, and high-signal.

## Keep it permeable (no stale docs)
When a change alters an invariant, workspace boundary, generated artifact, command, or file path referenced in `AGENTS.md`, **update or delete the stale entry in the same change**. Never layer a new rule on top of a contradicted one.

## High bar for new rules
Editing, fixing, or deleting stale rules is always welcome. Adding a *new* rule outside the direct scope of a code change must meet **all three** criteria:
1. **Non-obvious** — someone familiar with the codebase would still get it wrong without the rule.
2. **Repeatedly encountered** — it came up more than once (multiple hits in one session counts).
3. **Specific enough to act on** — a concrete instruction, not a vague principle.

## What NOT to put in `AGENTS.md`
Avoid internal module layouts, per-file tours, or duplicated schemas/catalogs. These go stale fast and the agent can gather them by reading the code or the linked contract files. Keep rules as **invariants, boundaries, and change-propagation links**, not file-by-file maps.

## No drive-by additions
Speculative rules outside your change belong in your handoff notes, not inline edits:
1. Agent notes a recurring pattern in the handoff or PR description.
2. Maintainer validates the pattern.
3. A dedicated edit adds or updates the rule with clear scope.
