# Ozton unification plan

Planning baseline — Ozton `ecd42ccc` and Override `c1b026c`. All checkboxes describe proposed work. The [maintainer map](architecture.md) describes the current code. Keep this plan out of the published API guides until the corresponding changes ship.

## What a completed workflow looks like

1. Open **Field → Live**. Add the Brain through its USB connection or linked controller. Add a paired iPhone observing the same robot. After Scan & Lock GPS, the phone publishes AprilTag observations. The inspector can show the robot's estimate beside the independent observation.
2. Start a reference simulation in that session. Choose **Blue Tower** from the compiled program and choose a starting pose separately. Its simulated robot appears as a separate entity. Pausing the simulator leaves physical capture running.
3. Record the selected inputs to one OZLOG `.log`. Scrub backward while recording, then choose **Go live**. Open the file through **Recorded** without a project, phone or simulator connected. At a given timestamp, the same observations and reconstruction settings produce the same scene and inspector results, subject to availability of the referenced assets.
4. Change an intake port in Hub and rebuild Override without editing Rust. Run the same authored path with any compatible controller via `controller.follow(path).run(dt).await?`. Test the compiled routine from Hub or MCP with the same setup and seed.

## Delivery order

Each numbered item below is a reviewable change with its own acceptance check. Land the tests for the old behavior first, then migrate callers to the shared implementation. Remove a duplicate path when its consumers have moved and the checks pass.

| Phase | Depends on | Deliverable |
| --- | --- | --- |
| 0. Baselines | Current checkout | Repeatable comparisons and compatibility fixtures |
| 1. Execution | 0 | Identical build selection, run setup, timing, game decisions and outcomes |
| 2. Robot interface | 0, use phase 1 for integration tests | Typed device groups and named paths in Override |
| 3. OZLOG and sessions | 0, consume phase 1 events | One reader, multiple clock domains, one capture file |
| 4. Scene resolution | 3, game state from 1 | One timestamped scene with traceable evidence |
| 5. Field | 3 and 4 | One workspace with mixed inputs and independent views |
| 6. Network and retirement | 3 and 4, exercise against 5 | RTS carrying OZLOG, renderer parity and legacy cleanup |

Start with phase 0 and the launch workflow in 1.1–1.3. The robot interface and reader work can proceed independently after their baselines. Prove the multi-input data path with a headless capture and replay before changing the desktop workflow. Keep the existing phone client working throughout the migration.

## Ownership decisions

| Owner | Responsibility |
| --- | --- |
| Robot application | Rust callbacks, motion choices, mechanism behavior, field setup choices and tuning |
| `ozton-robot`, `ozton-robot-model`, `ozton-macros` | Portable hardware ownership description, CAD resolution and generated Rust types respectively |
| `ozton-motion` and `ozton-runtime` | Action execution and validation, competition lifecycle and cancellation |
| Generic competition module | Effective state, phase transitions, duration arithmetic and clock snapshots |
| `ozton-game` | Field layouts, game rules, format durations, legal actions, scoring and historical awards |
| `ozton-simulator` and simulation runner | Physics and simulated time, executable discovery, immutable launches and test orchestration |
| `ozton-log` | Observation schema, bounded framing, integrity and compatibility |
| `ozton-analysis` | Ingestion, clocks, indices, synchronized queries, route history and calibration inputs |
| `ozton-workspace` | Shared operations, source lifetimes, session orchestration, capture and access checks |
| `ozton-scene` | Reconstruction, evidence selection, transforms and scene snapshots |
| Hub, graphics and iOS | Interaction, presentation, platform rendering and asset caches |
| `ozton-mcp` | Approved operations for discovery, execution, test configuration and inspection |

Keep the dependency direction toward the data. A decoder has no dependency on a renderer. Analysis can run without GPUI or a GPU. Firmware can use the schema and competition types without host dependencies. Keep adapters where hardware, transport or platform behavior genuinely differs.

## Phase 0 — Establish the evidence

- [ ] **0.1 Record reproducible baselines.** Inventory current callers of the Field source enum, scene sampling, session readers, route selectors, competition flags, build commands and companion encoders. Record exact revisions, project settings, dirty input hashes, device or GPU, build profiles and feature flags. Preserve the existing single project build configuration, Devices pairing, USB capture preference and project-wide Save action.
- [ ] **0.2 Build a small fixture set.** Use synthetic or approved sanitized data. Include a V5 stream, a phone stream that also starts at local stream zero, a simulator run, a recording without CAD, sparse joints, mixed legacy route events, a damaged tail, a disconnect and a phone re-lock. Retain a representative large file locally for performance checks. Establish expected times, stream identities, outcomes and scene samples independently of the new implementation.
- [ ] **0.3 Establish comparison runs.** Use Override's six placements and one registered callback as a fixture. Reproduce Blue Tower on `override_match`, blue/right, seed 17, no jitter, 30 s horizon. The earlier migration completed at 20.777 s without a grading verdict. Rebaseline if the project changes. Compare motor, drive, pose, localization and lifecycle records, then report scoring separately. Measure reader startup, memory, simulation throughput and live latency. Capture phone bandwidth, frame cadence, dropped frames and cache traffic on a fixed workload.

## Phase 1 — One definition of a run

### 1.1 Select the firmware artifact once

- [ ] Reconcile [V5 builds](../hub/ozton-v5/src/build.rs) with [Hub staging](../hub/ozton-analysis/src/deploy/build.rs). Put Cargo target resolution, message parsing and ELF selection in the existing V5 build module. Match package, binary, target kind, requested target and profile. Deduplicate identical paths. Report missing or ambiguous candidates with actionable names.
- [ ] Preserve pinned toolchains, cancellation, feature discovery, logging choices, diagnostics, conversion, hashes and atomic staging. Keep the public `build_project` entry point as a delegating adapter if external callers need it. Keep simulation host compilation distinct from V5 cross-compilation. The inline project settings remain the only build instructions.
- **Pass when** reversed message order, cached builds, multiple binaries, dependencies, cancellation and build failures yield the same selection or error. A failure cannot stage or upload a previous binary as the new one. Verify without uploading.

### 1.2 Separate executable routines from placements

- [ ] Keep `Route::new` in Rust as the only routine definition. Promote the [compiled catalog query](../simulation/ozton-simulation-runner/src/batch/jobs/catalog.rs) for interactive and headless use. Return executable labels, supported setup, alliance and side. Reuse the trusted build. Key the cache by artifact identity, invalidate on project/build changes and discard stale asynchronous results.
- [ ] Replace [Hub's placement-derived routine list](../hub/ozton-hub/src/sim/mod.rs) and implicit event-based routine switching. Select routine, format, field, placement or explicit pose, setup, alliance and side independently. Resolve these into one validated launch request. Show unsupported combinations and failed builds inline. Driver practice works without a route. Preserve physical Brain selection.
- [ ] Keep `sim_routes` for discovery of compiled targets and `sim_job_submit` for execution. Discovery builds and executes trusted project code, so keep the existing approval checks. Hub, headless jobs and authorized companion requests use the same resolver. MCP never edits robot source, generates routines or interprets Rust. Simulation behaviors describe the test environment. Audit existing behavior and goal keys before migrating saved selections. Resolve legacy names only when unambiguous.
- **Pass when** renaming a placement never changes a callback. All six fixture placements remain available where compatible, with exactly one executable routine. Verify the actual launched callback, field and start in both modes, including a pose override, a missing binary and a project switch during discovery.

### 1.3 Freeze simulation jobs and report effective inputs

- [ ] At job preparation, capture the executable identity, CAD and physical model, game, goals, behaviors, launch selection, timing, seed list and allowed parameter overrides. Pass each worker an immutable snapshot or content-addressed references. Remove mutable project reads from [rollout](../simulation/ozton-simulation-runner/src/batch/rollout.rs) and its child launch. Reject a changed dependency before starting a mismatched trial.
- [ ] Resolve physical overrides once through the component that owns the property. Report requested and effective values and their provenance. Reject infeasible or ineffective mass/inertia changes before execution. Keep collision and material behavior derived from the model.
- **Pass when** saving the project between two seeds in a single-worker batch cannot change the second trial. Verify each accepted override affects its intended physical property, cancellation releases resources and results retain their exact inputs.

### 1.4 Separate the clock from game rules

- [ ] Extract the pure logic in [match timing](../simulation/ozton-simulator/src/competition.rs) into a lightweight competition module. Use a shared crate if required by the host and firmware dependency graph. Define selected mode, enabled state, effective mode, scheduled phase, connection, elapsed time and optional remaining time. Disabled always inhibits actuation. Preserve selected autonomous while disabled. Unknown time stays unknown.
- [ ] The game supplies format durations, scoring rules and award transitions. Simulation advances its own clock. Physical competition input stays authoritative through vexide. A replay reads recorded transitions. Use the same state snapshot in judging, mock telemetry, Hub, controls and logging. Freeze previously awarded autonomous points according to game rules.
- [ ] Move game-specific decisions out of physics judging. Physics reports contacts, motion and other facts. Game logic evaluates those facts. A shared action evaluator returns a legal plan or a reason for rejection. Apply it to loader buttons, hit tests, menus, shortcuts, remote requests and dispatch. Revalidate atomically at dispatch to account for pending requests and changing stock.
- **Pass when** a table of all flag combinations, zero-length phases, disconnects, disabled handoffs and complete matches agrees across every consumer. Exercise pending drops, closed periods, station changes, depleted stock and cancellation. Verify no duplicate action can consume stock twice.

### 1.5 Give each execution one outcome

- [ ] At the runtime activation owner, record a run identity and start, then one terminal transition on success, error or cancellation, including a dropped future. Preserve synchronous cancellation and braking. Keep blocking file I/O out of cleanup. Route correctness must work with logging disabled.
- [ ] Combine [analysis](../hub/ozton-analysis/src/route.rs) and [Inspector](../hub/ozton-hub/src/workspaces/inspector/trace_model.rs) interpretation in one lifecycle decoder. Accept structured events and legacy autonomous text. Preserve original evidence, match repeated labels by run identity or ordered occurrence, and deduplicate mixed representations. A truncated recording can have an unknown ending.
- [ ] Use start and terminal timestamps for execution deadlines. Keep the post-run observation interval for settling and scoring separate. Inspector, batch summaries, calibration and MCP consume the same history. Keep completion, goal success and an ungraded result distinct.
- **Pass when** identical callbacks grade identically at different capture horizons. Cover repeated runs, quoted labels, faults, disabled entry, direct driver handoff, missing terminal events and mixed old/new records.

## Phase 2 — Hardware and paths that read like robot code

### 2.1 Resolve ownership before generating Rust

- [ ] Introduce a single hardware description in `ozton-robot` that represents each physical device once. Store a stable component ID, a Rust identifier, an optional display label, the actual device configuration and one owning group. Resolve nested ownership by ID. CAD groups can also contain bodies and joints and may overlap. Keep those visual groups separate from exclusive device ownership.
- [ ] Extend [Hub Wiring](../hub/ozton-hub/src/workspaces/robot/sim_config.rs) with named groups and a preview of generated field paths, claimed ports and unclaimed peripherals. Use the existing feature tree for navigation. Persist through Save Project. Suggest identifiers once. Renaming a label, changing a port or reimporting a matched component must preserve its Rust name. Ask for an explicit mapping when a reimport is ambiguous.
- [ ] Feed CAD and standalone YAML through the same ownership validator. Retain differential-only Auto detection, required Differential mode, Manual mode and raw `#[ozton::main]`. Apply existing mount, gear, footprint and calibration resolution once. Reject duplicate ports, multiple owners, cycles, missing components, reserved names and field/type collisions before code generation.
- [ ] For legacy projects, keep existing field paths until a project adopts grouped names. Show the migration diff in Hub. Generate either the old surface or the grouped surface from one validated device list. Never expose two owning aliases. Keep any shared drive encoder handles internal to the drive.

- **Pass when** Hub's unsaved preview, the reopened project and the macro agree on every field path, device type and port. Invalid ownership fails with the affected group paths and port. Existing Auto, Manual and standalone fixtures compile without edits.

### 2.2 Generate move-only groups and migrate Override

Proposed application code, with the current CAD attribute unchanged.

```rust
let mut scoring = Scoring::new(hw.scoring);
scoring.initialize_stowed_start();

let drive = hw.drivetrain;
let tracking = Tracking::new(drive.tracking).await?;
let localization = Localization::builder()
    .with_field(&OverrideField::MATCH_PORTABLE)
    .with_velocity_estimator(drive.velocity.with_acceleration_axes([false, true]))
    .with_estimator(mcl)
    .build(&tracking)?;
let drivetrain = Drivetrain::new(drive.model, tracking, localization);
```

- [ ] Generate ordinary typed structs in [ozton-macros](../robot/ozton-macros/src/devices.rs). Scoring moves `intake`, `pivot` and `lift` into their owners. Preserve the concrete vexide devices and mounted wrappers. Expose only unclaimed, available raw ports in `hw.peripherals`. Keep display, controllers and diagnostics metadata accessible. No runtime device lookup or public clone of a claimed port.
- [ ] In a separate Override commit, assign the scoring identifiers in Hub, migrate constructors, and remove numbered accesses from production wiring. Preserve the startup order, IMU calibration, stow reference, localization policy and mode stops. Update the CAD example and keep a working no-CAD example.
- **Pass when** compile tests reject using a moved device or claiming a drive port twice. Rewire a fixture, change its display label, reimport CAD and build unchanged Rust. Compare generated types from equivalent YAML and CAD ownership descriptions. Build V5 with logging off and on.

### 2.3 Give each authored path one name

- [ ] Introduce a read-only path descriptor holding the validated static samples, generation limits, track-width requirements and any direction constraints. Generate one value per authored path in the host build. Keep field survey, waypoints and route-specific constraints in Override. Use the existing host profiling and clearance checks.
- [ ] Move the compatibility checks in [prepare_path](../robot/ozton-motion/src/seeking/mod.rs) into shared action preparation. Validate before applying output. Preflight every statically known segment of a chain before the first movement. Validate deferred segments when their target becomes available, before actuation. Preserve timing, cancellation, assists, braking, junction checks and support for existing prepared paths. No runtime search or replanning.
- [ ] Migrate Override's tower, match and skills paths. `OPENING_CURVE` is already a `PurePursuit` controller. Retain its tuning and the controller/action execution model. Delete parallel sample/limit indexing once all callers move.

```rust
OPENING_CURVE.follow(paths::OPENING).run(dt).await?;
STACK_CURVE.follow(paths::APPROACH).run(dt).await?;
```

- **Pass when** corrupt samples, incompatible width or limits and invalid direction fail before motor output. Exercise compatible controllers against one descriptor. Compare the actual route with phase 0, including route cancellation and mechanism events. Check V5 memory usage and avoid copying path tables per action.

## Phase 3 — OZLOG from every input

### 3.1 Write down the wire contract and make fixtures executable

- [ ] Start from [OZLOG v5](../crates/ozton-log/schema/ozlog.fbs). Inventory observations in USB diagnostics, SD files, simulator IPC, phone uploads and outbound companion updates. Map each to an existing record or document exactly what is missing. Keep raw device facts, derived observations, commands and optional video distinguishable. Only observation data goes through the telemetry decoder.
- [ ] Specify stream declarations, units, coordinate frames, robot/model and field identities, calibration validity intervals, connection epochs, clock anchors, sequence gaps and provenance. Use existing typed payloads or extensible events where compatible. Test old readers before claiming wire compatibility. If a required change is incompatible, negotiate a version and retain the v5 reader. Keep current frame limits, checksums and chunk boundaries intact.
- [ ] Give each incoming stream the identity `(input, connection epoch, local stream ID)`. Allocate unique file-local stream IDs and retain a reversible mapping to the originals. Preserve payload values, original timestamps and untimed declarations. Never concatenate independently numbered streams blindly. Test two stream-zero inputs, a reconnect reusing an ID, and unknown record kinds.

- **Pass when** the Rust and Swift readers agree on shared fixtures, remapped streams retain their original identity, and both unknown optional records and unsupported required versions have tested handling.

### 3.2 Collapse full-file and incremental loading

- [ ] In [ozton-analysis](../hub/ozton-analysis/src/log/reader.rs), route file reads, progress reads and live packets through one builder. Its operations are to accept input, expose a consistent snapshot and finish a closed input. Share clock inference, ordering, indexes, duplicate handling and damage accounting. Do not mark an incomplete packet as trailing damage until end of input.
- [ ] Transport adapters own USB escaping, IPC boundaries, file compression and network batches. Decode each frame once. Use bounded queues and shared immutable snapshots. Preserve cancellation and partial progress. Full-file imports may skip intermediate snapshots.
- **Pass when** every tested chunk split and complete read of the same input yields the same ordered records, clock offsets, indices and integrity counters. Exercise corrupted data followed by valid frames, late anchors, truncated input, cancellation and large files. Compare time to first view and peak memory with phase 0.

### 3.3 Synchronize sources without losing evidence

- [ ] Extend [SynchronizedSession](../hub/ozton-analysis/src/synchronized.rs) and [ClockMap](../hub/ozton-analysis/src/synchronized/clock.rs) to attach active and finite inputs. Use one clock implementation for both readers. Replace the special global stream-zero assumption in [clock inference](../hub/ozton-analysis/src/log/clock.rs) and [incremental ingestion](../hub/ozton-analysis/src/log/incremental.rs) with explicit per-input context. Interpret legacy stream zero within its original input.
- [ ] Preserve original time and calculate session time separately. Report uncertainty. Use declared clock relationships, paired events or explicit user anchors. Segment maps across discontinuities, simulator pause/speed changes and re-locks. Keep unsynchronized inputs independently inspectable. Block quantitative comparisons when timing or field alignment is insufficient.
- [ ] Distinguish an input from the entity it observes. Bind the Brain and phone to one physical robot only with compatible identity and calibration. A simulator gets a separate entity even for identical CAD. Keep estimate, external observation, simulated truth and any explicit fusion independently queryable. Reject accidental feedback from simulated truth into firmware.
- **Pass when** a late phone attachment, clock drift, reset, disconnection, changed field, new calibration and paused simulation all retain correct provenance. Results are deterministic for the same observations, alignment revision and query time.

### 3.4 Record and reopen a session

- [ ] Connect the existing [simulator observation conversion](../hub/ozton-analysis/src/recording/scene.rs), USB adapter and phone receiver to the builder. This lets the mixed capture test run before the simulator's wire migration in phase 6. Accept one canonical copy of each observation during cutover.
- [ ] Give `ozton-workspace` one session owner for input lifetimes, subscriptions and recording. Record selected observations, stream mappings, associations, calibration references, timing anchors and model/asset hashes into one `.log`. Include initial context for mid-session capture and subsequent changes. Never rewrite an input recording. Preserve existing raw-file and synchronized-manifest import.
- [ ] Separate reliable capture from bounded view subscriptions. Bound in-memory history, use the capture file for older recorded intervals and show the available range when capture is off. Discard superseded preview frames only on the preview path. Surface producer gaps, disk failure and queue overflow explicitly. Keep physical control independent of disk and network speed.
- [ ] Run [session queries](../hub/ozton-workspace/src/session.rs), calibration and Inspector against one snapshot interface. Use original observations for measurement fits. Record identified, explicitly selected derived inputs separately. Never treat a reconstructed value as measured ground truth.
- **Pass when** a headless Brain + phone + simulation capture reopens as one session with the same stream identities, selections, event times and numerical observations. Repeat with a slow subscriber, disconnect, failed write, capture stop and truncated tail. Verify no session exposes a different project's data.

## Phase 4 — Resolve one scene

### 4.1 Resolve evidence at a timestamp

- [ ] Extend [replay sampling](../hub/ozton-scene/src/replay.rs) and [reconstruction](../hub/ozton-scene/src/reconstruction.rs) behind one query. Supply an immutable session snapshot, time, entity selection, primary pose, reconstruction policy and versioned model/field references. Return resolved values plus origin, contributing records, age, uncertainty where known and reasons for unavailable values.
- [ ] Define three policies. **Observed** uses available recorded values with their original labels, including firmware estimates. **Reconstructed** adds valid interpolation and CAD kinematics. **Predicted** permits bounded extrapolation with explicit uncertainty. Default to Reconstructed. Derive freshness limits from stream cadence and validated model behavior. Leave prediction unavailable when those bounds are unknown.
- [ ] Use synchronized body and chassis samples for relative transforms. Resolve mechanism bodies from joints, then encoders and known transmission relationships where needed. Keep missing game pieces unknown. Show an optional labeled reference pose independently of evidence. Never fill across run boundaries, resets, incompatible CAD revisions or invalid camera calibration. Preserve the field frame and unit conventions through a single conversion to render coordinates.
- [ ] Cache static geometry separately from resolved state. Key results by observation revision, timestamp, association, model, alignment and policy. Invalidate affected intervals on late data. Use bounded checkpoints for history-dependent prediction so arbitrary seeks and sequential playback agree.
- **Pass when** replay, live follow and random seeks agree for dense simulation, sparse telemetry and partial phone observations. Remove one channel at a time and verify each fallback and explanation. Loading without matching CAD still allows inspection of available observations.

### 4.2 Migrate every scene consumer

- [ ] Feed desktop, companion JPEG, Metal export and offline inspection from the same resolved entities, transforms, game fixtures and overlays. Move moving-fixture state out of renderer fallbacks. Keep camera, mesh caching, materials and level of detail local. The game supplies dynamic fixture state. The scene module applies it once.
- [ ] Replace the desktop live viewport shortcut only after matching its latency with a latest-snapshot query. A display cache may skip frames but must use the same resolution rules as replay.
- **Pass when** equal session revisions and time yield matching entity IDs, poses, mechanism transforms, moving goals, pieces, visibility and evidence labels. Compare numeric scene data first, then inspect rendered views on desktop and Metal. Test missing meshes and independent camera movement.

## Phase 5 — One Field workspace

### 5.1 Move source ownership out of tabs

- [ ] Replace the single [tab source](../hub/ozton-hub/src/workspaces/field/tab.rs) with a session reference. Keep the existing view, tab group and window identities. Use the following ownership model and update the [viewer design guide](src/content/docs/design-system.md) with the implementation.

| Identity | Owns |
| --- | --- |
| Session | Inputs, entity associations, alignment revisions, recording, shared timeline and available history |
| Input | Adapter, exclusive device or process lease, connection epoch, clock and capabilities |
| Entity | Stable identity of a physical robot, simulated robot, field or tracked object |
| View | Session reference, camera, selection, visible layers, primary pose and follow/seek cursor |
| Group and window | Ordered views, layout, focus and restoration |

- [ ] Move pairing and connection setup through existing Devices operations. Keep upload destination independent from view focus. Preserve the USB capture preference, port conflicts and explicit recording state. An attempt to open an exclusively owned device offers another view of its session or another device. Do not start physical writes on window restore.
- [ ] Make capabilities target-specific. Display freeze and seek move a view cursor. Simulator pause, step, speed and reset target one simulator. Recording belongs to the session. Mutating actions while inspecting history must identify the current live target and require returning to its live state. A replay can never command a physical robot.
- **Pass when** split, detach, duplicate, focus changes and closing a view preserve acquisition. Closing the last active view offers to keep running, stop and close, or cancel. Stop finalizes captures and releases only the affected inputs. A disconnected phone can retry without ending USB capture.

### 5.2 Build the shared Field experience

- [ ] Offer **Live** and **Recorded** at entry. Live creates an empty attachable session. Recorded opens a file into the same workspace. Existing open-file and Replay commands still work. **Add source** attaches a Brain, paired phone, simulation or file. Adding a simulator creates a separate world and entity. Adding a file leaves the original read-only. Keep opening an independent session available.
- [ ] Show input health, entity assignment, alignment, capture state and available time range. Offer suggested compatible associations and require an explicit link across independent clocks. Support per-source visibility, ghost overlays and observed-vs-estimated differences. A separate raw camera preview remains optional. A recorded pose stream alone cannot recover video.
- [ ] Use one timeline, inspector, chart selection, events and diagnostics implementation. Show per-input lanes, gaps, stale data, evidence origin, uncertainty and **Go live**. When comparing runs, preserve each run's field objects, clock and scoreboard. Disable spatial overlays if fields cannot be registered. Display missing channels as unavailable.
- [ ] Replace source-kind checks in Field controls, shortcuts, command picker, menus and Inspector with capability queries and the same dispatch path. Keep view-local state out of analysis. Support comparing sources with different durations without stretching the shorter run implicitly.
- **Pass when** the opening workflow works in a running Hub, including a physical-only session, a phone-only session, two files and a simulated reference alongside a live robot. Verify keyboard focus, resizing, overflow and inspector visibility at the desktop design breakpoints. Check that a hidden view skips rendering while capture continues.

## Phase 6 — RTS carries OZLOG

### 6.1 Migrate observation transports independently

- [ ] Move simulation observations onto the common writer at production time. Retain local control IPC for launch, acknowledgments, input and cancellation. Remove the separate telemetry meaning of [LiveScene](../simulation/ozton-simulator/src/protocol/live_scene.rs) after comparing live views, archives and simulator throughput.
- [ ] Keep the existing [phone OZLOG upload](../hub/ozton-hub/src/companion/pose_wire.rs). Route accepted observations into session ingestion once. Preserve pinned HTTPS pairing, per-device approvals, revocation, selected resolution and mounts configured in **Robot → Tracking**. In tripod mode, retain the lock epoch and invalidate it on movement, camera change or rescan. In moving-camera mode, require the matching GPS fix and tag observation from the same exposure. Test vertical side and rear tags and rejected stale samples.
- [ ] Make RTS a negotiated delivery layer. It owns connection setup, authentication, subscriptions, compression, framing, resumption and backpressure. A telemetry subscription carries OZLOG records. A render subscription carries a compact subset of OZLOG records derived from the already resolved scene, labeled with entity, scene revision, time and provenance. Never feed that derived preview back into measurement analysis.
- [ ] Keep mesh assets outside the high-frequency stream. Negotiate content hashes, send missing assets once and support a cache miss after reconnect. Send a complete initial scene and independently recoverable updates. If updates depend on a base, identify the base and request a fresh snapshot after loss. Bound decompression, partial reassembly and subscriber queues. Keep video/JPEG as rendered media with timestamp references.
- **Pass when** a generic OZLOG reader can consume the observation payload after transport decoding. Exercise late join, reconnect, revocation, loss, slow subscribers, zero cached assets, fully cached assets and a model change. Compare bandwidth, CPU, end-to-end latency, frame cadence and archival integrity with phase 0. Preserve the existing 60 Hz delivery target and local Metal orbit. Report loopback and physical-phone performance separately.

### 6.2 Retire duplicates safely

- [ ] Ship readers before writers. Negotiate new capabilities between Hub and iPhone. During transition, adapt old clients at the edge from the same scene. Keep legacy recording readers and a tested old-client compatibility path until the supported version policy permits removal. Preserve optional JPEG viewing.
- [ ] Move consumers one at a time. Compare old and new results on identical fixtures without double recording, issuing an action twice or duplicating hardware ownership. Roll back a failing consumer to its previous adapter. Keep original files and a reversible project migration. A reader must reject an unsupported version clearly before attempting to modify a file.
- [ ] Delete superseded clock, indexing, event, route discovery, scene and protocol implementations once parity is demonstrated. Search for remaining source-specific decisions in shared presentation code. Document intentional exceptions such as device setup, transport framing and simulator controls.
- [ ] Update the maintainer map, public guides, examples, design system, MCP tool descriptions and iOS compatibility notes. Record the exact tested Ozton/Override pair, supported clients, outstanding hardware checks and known differences.
- **Pass when** the final acceptance workflow below succeeds, supported previous files and clients pass the compatibility matrix, and the team can recover an original project and recording after a failed migration.

## Verification and handoff

For each change, record the affected fixtures, commands, results, revision and any missing environment. Run relevant tests with the pinned toolchain and reuse the workspace target directory. Use the current CI workflows as the source for platform setup.

| Surface | Local checks |
| --- | --- |
| Host and Hub | `cargo fmt --all --check`, `cargo check --workspace --all-targets --locked`, `cargo clippy --workspace --all-targets --locked -- -D warnings`, `cargo test --workspace --lib --locked` |
| Standalone mock SDK | `cargo check --manifest-path simulation/vex-sdk-mock/Cargo.toml --all-targets --locked` and the affected simulation jobs |
| Robot | From `robot/` run workspace formatting, locked all-target checks and library tests with default features and again with `--features ozton/logging`. Run Clippy with logging, facade feature checks and V5 examples. |
| Override | From the sibling checkout build `cargo build --release --target thumbv7a-vex-v5 --locked`, then repeat with `--features logging`. Keep library regression tests in Ozton. |
| Desktop and mobile | Exercise the running desktop and inspect the result. Run the generated field-data consistency check, iOS build and tests on a Mac, then check camera lock, Metal, reconnection and physical USB capture on devices. Document skipped GPU or device cases. |
| Documentation | Validate examples and local links. Run `bun run --cwd docs build` when changing published guides. |

**Final acceptance.** Run the opening workflow on the same revisions used for the compatibility checks. Compare recorded and live observations at matching timestamps with identical clock maps and reconstruction policy. Require identical source and outcome identities. Establish numerical tolerances from representation precision or measured uncertainty before comparison. Document any preview decimation. Check the final session with the same analysis request through Hub and headless MCP. Confirm that loss of a viewer never changes robot output, competition timing, game decisions or recorded evidence.

Commit Ozton and Override changes separately and reference the required Ozton revision from the migration commit. Keep deployment and publishing separate from implementation and verification.
