# Ozton Robot Hub — agent interface

Use agents for explanations, documentation lookups, simulation and telemetry analysis.

This directory contains the host-only engineering environment. The desktop and headless tools are members of the host-only SDK Cargo workspace.

## Desktop verification

Run `cargo test --locked -p ozton-hub --lib` for the single headless Hub suite in `tests/hub.rs`. It uses GPUI's test application, temporary projects and loopback networking. Keep independent library and firmware checks in their owning crates. Native clipboard integration, window behavior, GPU presentation and V5 hardware still require platform checks.

## First actions

From the Ozton root:

```sh
cargo run --release --locked -p ozton-cli -- capabilities
cargo run --release --locked -p ozton-cli -- inspect /absolute/path/to/run.log
```

Agents should build once (`cargo build --release --locked -p ozton-cli`) then invoke `target/release/ozton-cli` directly. The default target must be a desktop host, not thumbv7a-vex-v5. If the root Cargo config sets a VEX target, run in this crate directory or add an explicit host target. No X11, GPU, simulator, or Brain connection is needed for the CLI.

All analysis commands use JSON stdout, schema_version=1, with errors on stderr and a nonzero process exit. The CLI-only export command emits JSONL or human-readable text. `capabilities` lists command signatures. `serve` accepts one JSON request per stdin line, e.g. `{"id":1,"args":["inspect","/path/run.log"]}`. `mcp` exposes recording analysis and simulation over local JSON-RPC stdio. Configure the agent with the absolute binary path and args `["mcp"]`. Call `workspace_state` for the active Hub project and recording. Use `sim_run`, `compare_poses`, and `fuse_poses` for headless simulation and localization analysis.

## Simulation behavior profiles

Use `behaviors_read(directory)` to load the version 1 project library. `behaviors_save(directory, document_json)` validates and replaces the full document. Preserve unrelated profiles and assignments. `behaviors_assign(directory, route, names_json)` sets just that route's ordered list. Encode the document and names as JSON strings. CLI equivalents use hyphens. See `examples/drivetrain-28002a/behaviors.json` and the simulator guide for node examples and port order.

Profiles share both enabled phases. Use `{"type":"during","phase":"driver"}` or `autonomous` as a signal. A Stack uses `{"type":"stack","item":{"pin":"red","cup":true,"color_up":true,"pin_below":true}}` with zero inputs or the preceding Stack ID. Connect the last Stack to the second input of an action and use `count: 0` for one pass. The first input is the trigger and the optional third input is the curve. Project runs accept only the project's game layouts, currently `empty` (perimeter only), `override_match`, or `override_skills`.

For a timed skills run, use `sim_run` or `sim_batch` with `field=override_skills`, `duration_s=63` and `mode=coding_skills` or `driver_skills`. Inventory defaults to `regulation`. Use `inventory=stress` for explicitly unlimited supply tests. Report seed, mode, first failure, release and capture counts, and replay path. A release alone says nothing about intake retention.

## Typical agent workflow

1. Inspect a log. Verify build provenance, sessions, clock offset, mode intervals, registration and recorded outcome. Preserve source line numbers. Do not infer actual contact or score from estimated pose.
2. Discover channels with `channels LOG 0`; exact channel names include stream identity. Use `events LOG 0 0 200`, `query LOG 0 KIND START END OFFSET LIMIT`, or `series LOG 0 CHANNEL START END OFFSET LIMIT`. Time is seconds relative to the session; raw timestamps remain in fields.
3. Select the appropriate enabled interval, exclude collisions, stale samples, interrupted commands and estimator resets, and verify units. Compare repeated runs; no global claim from a single experiment.
4. Report parameters, units, sample counts, error/holdout metrics, evidence and limitations. Preserve unmeasured values as missing. Do not convert request values to measured voltage or RPM without checking the logged semantics.

## Robot projects

```sh
ozton-cli init ./robots/mybot MyBot
ozton-cli validate ./robots/mybot
ozton-cli import ./robots/mybot /path/to/run.log
ozton-cli runs ./robots/mybot
```

The project directory contains the Rust application, optional `ozton.json` Hub settings, the robot description, and project-owned CAD. The Hub opens projects with `cad/robot.ozcad/` and its referenced GLB, or with the blank template's `cad/empty.gltf`. A project with an empty scene can describe its hardware in `robot.yaml`. Edit hardware through **Robot → Modifications**. Import the Onshape assembly URL under **Simulation** for articulated physics, explicit gear relations, and manual overrides. Use **Model & field → Replay joints** to bind recorded joints to stable Onshape occurrence IDs in the imported model. Assign Smart Ports directly to recognized CAD components, then restart the simulation after wiring changes. The application owns its routines and mechanism logic.

Launch the desktop with `cargo run --release --locked -p ozton-hub`. Open project geometry from the launcher. Open binary recordings from Field, or pass recording paths after `--`. The GUI and CLI use the shared log reader and analysis types. Keep camera pose as a comparison observation, independent of robot localization and simulation controls. The opt-in companion listener supports pinned HTTPS on private Wi-Fi and USB tethering, plus private Tailscale connections. The versioned contract and fixtures are in `companion/v1`.

## Devices workspace and multi-iPhone sync

Use the unified **Devices** workspace to manage V5 Brains (connection, serial ports, and Smart Ports), V5 Serial Controllers and desktop HID gamepads (`gilrs`) routed to open Field simulations, and paired iPhone companion devices. Ozton Hub officially supports pairing up to 8 iPhones simultaneously to a single pinned HTTPS listener and combining 2 or more iPhones into one fused field pose stream (`companion/fusion.rs`) via inverse-variance confidence/RMSE weighting and circular heading averaging. Combined arrays can be viewed live in Field or recorded synchronously and fused offline into a single `.log` recording using `ozton_analysis::pose_comparison::fuse_to_recording`.

## Firmware deployment
Use Firmware to configure project builds, stage artifacts, select the upload slot, and run or erase programs on the Brain. Use Devices to inspect the Brain and its USB or controller link. Save the project to store logging, Cargo features, upload slot, and cold uploads in `ozton.json`. App Settings → Firmware Defaults supplies defaults when a project opens without its own choices. Cargo.toml owns the binary, release profile, dependencies, and V5 metadata.

A Rust application folder is the project. Use project-info to inspect Cargo metadata and optional ozton.json; builds are ignored local artifacts in .ozton/builds. Build and upload are independent. Use build DIRECTORY event|logging, builds DIRECTORY and verify-build DIRECTORY ID. Never assume the latest build is the user's intended build. Physical upload is a direct user action: the Hub UI has a one-click Upload button for the selected staged artifact and slot, while the CLI requires explicit authorization, exact artifact ID and slot, with --confirm. Never trigger physical upload through MCP, analysis, or tuning actions; do not start, stop or otherwise manipulate the robot through those actions. Build scripts execute arbitrary project code, so only build trusted projects.
