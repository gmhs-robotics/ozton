# Ozton and Override

## Before investigating

- For work on an existing subsystem, regression, build, or host setup, search Basic Memory before broad source inspection, remote diagnostics, or delegation. Use `bm_search` in `ozton` for project findings and `fleet` for host setup, then `bm_read` the relevant note or section. Verify its revision and assumptions against Git or the current environment.
- Pass delegates the relevant note paths, verified revision and findings, and checks still open. Use the [memory workflow](docs/agent-workflow.md#reuse-prior-findings) for lookup, fallback, and recording verified results.

## Production-quality engineering (mandatory for Ozton and Override)

- Every change must be designed as a production-quality, maintainable solution. Do not commit temporary fixes, symptom-masking workarounds, ad hoc control loops, magic constants, or calibration-only substitutes for algorithms that belong in the reusable library.
- Diagnose root causes using logs, source inspection, hardware specifications, and reproducible tests. Prefer established, appropriate algorithms and idiomatic Rust. Fix defects at the owning abstraction rather than patching individual callers. Keep robot-specific configuration in Override and general algorithms in Ozton; avoid unnecessary abstractions or broad rewrites.
- Check the relevant repository code and established libraries before writing new infrastructure. Keep the change focused on the requested outcome. If the fix requires a broader rewrite, a new feature, or an unrelated migration, explain the scope change and confirm it first.
- Reproduce simulator regressions with the reported run or replay when available. Derive behavior from CAD geometry, joints, contacts, and measured material or hardware data. Keep physical properties with the component or material that owns them. Avoid robot-specific outcomes encoded in the simulator. For performance regressions, profile the affected path and compare like-for-like runs.
- Calibration must exercise the same production actuation, localization, motion-control, and safety implementations used on the robot, except for deliberate, explicitly identified characterization tests. Characterize and document hardware-specific tuning; do not present provisional gains as validated.
- Preserve genuine safety invariants, mode-change cancellation, field containment, and hardware fault handling. Do not suppress errors or relax safeguards merely to make a test pass.
- Review changes for correctness, API consistency, latency, resource usage, and edge cases. The old automated suite has been intentionally removed pending replacement; run the relevant builds, lint and formatting checks. Check CI and disclose any missing physical validation. Never claim production readiness when required verification is unavailable.
- If a root cause or necessary hardware evidence is missing, report the blocker and what evidence is needed rather than shipping a guessed workaround. Temporary diagnostic instrumentation must be clearly identified and must not replace the production solution.

## Working in these repositories

- Split files approaching 200 lines into sibling modules when they contain distinct responsibilities. Keep shared algorithms and hardware conversions in one implementation.
- Commit every change with a conventional commit message. Ozton and Override are separate Git repositories.
- In Ozton, run `cargo check --workspace --all-targets --locked`. Check the `logging` feature as well when changing telemetry.
- Reuse build artifacts and applicable prior verification. Coordinate expensive checks across agents and worktrees to avoid redundant Cargo jobs and duplicate target directories.
- In Override, compile the `thumbv7a-vex-v5` release target. Override has no automated tests. Library tests belong in Ozton.
- The checked-in Rust toolchain and Nix flakes supply the V5 toolchain. Run `nix run .#upload` from the Override checkout to build and upload to slot 1. Append `-- --logging` for diagnostics, `-- --cold` to refresh the differential upload base, or both flags together.

## Firmware and telemetry

Initialize devices before `.compete().await`. At Override startup, keep the mechanism stowed and the chassis still while references are established, the IMU calibrates, and the distance sensors become ready. Give each device one owner.

The default firmware performs no logging. The `logging` feature emits USB diagnostics and automatically creates a new numbered `.log` file when the Brain has an SD card. The recording writer flushes in batches roughly once a second and retries after card errors. Inspect copied logs with the MCP `inspect` tool or open them in the Hub’s Field workspace. See `hub/ozton-hub/AGENTS.md` for MCP and recording analysis. PROFILE rows contain inclusive per-stage timing summaries. Wheel and IMU logs help verify tuning and geometry, while clearance, polarity, loaded stability, and contact thresholds require a robot.

## Drivetrain and tracking

- Use `Drive::drive_vector` for normalized drive output. `Arcade` and `Tank` produce single-tick driver commands. `LateralDrive` marks drives that support lateral motion.
- Put the footprint on `Differential` and wheel gearing, diameter, and track width in `DifferentialTracking`. Create shared groups with `shared_motors!` and supply ratios in motor order. `DifferentialTracking::inferred` accepts measured free wheel speed.
- Initialize mounted sensors with `Tracking::new((drive_encoders, tracking_wheel, imu, range_sensor)).await`. Choose how observations contribute to pose with `LocalizationBuilder`, then assemble both with `Drivetrain::new`. Attach assists with `Arcade::new().with_assist(...)` and retain the driver across ticks. Keep robot-specific assists in Override.
- Use SI quantities in new interfaces. Robot-mount coordinates are right, forward, up from the chassis origin. Field poses use right and forward. Zero heading faces forward and positive heading turns left. Use `position_xyzh!` for compile-time unit-bearing mounts.
- Estimators share timestamped observations. Missing motion axes contribute zero predicted travel, and accepted wall observations can correct those axes. The filters weight corrections by measurement or particle uncertainty. Explicit DSR uses coherent fresh observations while stationary. Start with `SurfaceMap::new()`; optionally use `Field::PORTABLE.surface_map()` or `Field::METAL.surface_map()` for nominal perimeter geometry. Per-sensor height masks are compiled at localization startup. Model fixed goal housings as height bands. Treat movable scoring objects as transient observations. The application chooses the estimator and localization schedule; MCL only runs while the selected estimator is MCL and corrections are enabled. Register the surveyed start to align IMU heading with field coordinates.

## Routes and mechanisms

- Register callbacks with `Runtime::new(robot).with_ui(ui).driver(Robot::driver).routes([Route::new("Label", Robot::method)])`. Each async operation receives `RunContext`. See `examples/first_robot.rs` for wiring and stop handling. Keep match routines in the application.
- Keep application wiring close to the device or subsystem it configures. Register ordinary async route callbacks by label and function, and keep shared mode dispatch, cancellation, and error reporting in the runtime. Add logging at the operation that produces the data. Avoid making each route repeat wrappers or setup for these concerns.
- Configure optional motion exclusions by adding the same `Surface` type to an independent `MotionMap`, never to optical localization. Do not add a game-specific autonomous-line exclusion until the application supplies its actual geometry. Routes are authored ahead of time. Direct motion commands never search or replan; host-side authored geometry validation is separate. Hardware and event faults must propagate.
- Register the surveyed start with `drivetrain.localization.set_pose(pose)?`. Pass a bare or assisted drive to a controller capability for point and pose commands or to the stationary distance reset. Build profiled paths on the host from native `Waypoint` values and embed validated samples.
- Override's mechanisms own their local limits. Manual lift motion follows the measured lift height with the pivot. Independent `LiftPose` targets expose a wait handle. Background scoring and its actuator references remain owned by `Scoring` through mode changes. Keep the scoring sequence inside the scoring subsystem. The driver callback retains exclusive chassis output.
- Put reusable algorithms in `ozton-math`, input and mechanism control laws in `ozton-math`, sensors and encoders in `ozton-tracking`, and pose estimation and field maps in `ozton-localization`. Keep drivetrain models in `ozton-drivetrain`, driver control, assists, and motion execution in `ozton-motion`, and application-owned routes and mechanism coordination in the application, mode dispatch in `ozton-runtime`, selector widgets in `ozton-ui`, and serial/SD formats in `ozton-diagnostics`.

For published guides, use the [Markdown index](https://ozton.eli.best/llms.txt) to fetch the relevant page, such as [Hub](https://ozton.eli.best/docs/hub.md). For changes in this checkout, read the Astro sources in `docs/src/content/docs/`. Keep examples and the README aligned with API changes. Run `bun run --cwd docs build` before publishing. The production documentation project is `ozton-docs` on Vercel.
Branding or interface changes start with the [Ozton branding guide](docs/src/content/docs/branding.md). Follow its links to the assets and design requirements for the affected surface.

## Ozton Hub

- Route shared commands through one implementation. Share settings and backend behavior across desktop and headless entry points, and use the same event model for USB, Replay, and Simulation. Save project edits through one project-wide save action. Keep context menus specific to the clicked target and put actions that can run without a target in the command picker.
- Design around the operator's task. Make device connection, robot mode, and starting pose easy to find. Reuse existing controls, menu styles, icons, and shortcuts. Keep diagnostic details available in inspectors and keep routine displays focused on what the operator needs.
- Exercise the affected workflow in the running app when available. Use the reported recording, device, or reproduction steps and confirm the build revision. For visual changes, inspect the rendered UI. Report which revision was verified and which checks still need a platform or device.

See the [maintainer map](docs/architecture.md) for task-specific entry points and dependency checks.

## Cross-machine agent workflow

- See [docs/agent-workflow.md](docs/agent-workflow.md) for T3 host roles, Basic Memory vs. Git boundaries, worktree/integration rules, and the blocker protocol.
- One writer works on clean `main`; parallel writers use task-scoped worktrees from the same base SHA with explicit file ownership and hand a fetchable commit, checks run, and unverified items to the lead.
- Integration lands as a new commit on `main` (no force-push). Sync each platform's checkout to that exact SHA before building Ozton Hub. Preserve local edits and Xcode signing. Report the landed SHA, checks, and any missing physical hardware validation.
