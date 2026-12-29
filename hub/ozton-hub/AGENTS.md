# Ozton Robot Hub — agent interface

Use agents for explanations, documentation lookups, simulation and telemetry analysis.

This directory contains the host-only engineering environment. The desktop and headless tools are members of the host-only SDK Cargo workspace.

## Desktop verification

Run `cargo check --locked -p ozton-hub --all-targets` from the repository root. Native clipboard integration, window behavior, GPU presentation and V5 hardware still require platform checks.

## First actions

Use the Streamable HTTP MCP endpoint in Settings → Agent & MCP (default `http://127.0.0.1:8721/mcp`). The headless host is `ozton --mcp`. Discover operations with `tools/list`. Call `workspace_state` first and wait for user approval in Hub. Omit directory or log to use that workspace. When Hub is closed, pass explicit project or recording paths. Use `inspect` for saved logs without a project.

## Simulation jobs

1. Keep one approved MCP session. Call `workspace_state`, then `sim_routes` on the trusted project to see the compiled labels and valid setup, alliance and side combinations. Discovery runs the host program disabled on an empty field. An approval timeout means reconnect and request access. Never bypass denial, start a private process pool or script Brain taps.
2. Register code variants together with distinct `Route::new` labels. Use `#[cfg(not(target_os = "vexos"))]` on experimental registrations. Submit one `sim_job_submit` with shared seeds. A route name selects a registered autonomous callback in the host runtime. Supply the surveyed `start_pose` if CAD lacks that start. Verify field layout and behavior assignments separately.
3. Save the returned `job_id`. Poll `sim_job_status` with that ID every few seconds. Omit it to recover the list after reconnecting. Use `sim_job_cancel` to stop a job. A cancelled job can take time to reap its workers. Recheck until terminal. The phone can watch the open project under **Simulation jobs**.
4. Screen short, paired trials before spending time on complete routes. Hold geometry, build, field, settings and seeds fixed within each comparison. Vary start pose and object orientation deliberately. Confirm the finalists on fresh seeds, including full withdrawals, release, turn clearance and power cutoff. Repeated deterministic starts count as one trajectory. Record the project and SDK revisions, parameters, seed, field, first failure and replay.
5. Use explicit project goals or behavior assertions for success. Unverified completion, release counts, encoder travel and motor current alone cannot prove a pickup. Check both pieces against the recorded scene through the whole carry. Flag binding and chassis support. Use `save_logs: "all"` for ungraded trials that need visual evidence.

Example for eight registered callbacks in Override, using the practice lane marks. Set up the pieces according to the project field sheet before interpreting physical results.

```json
{
  "kind": "batch",
  "label": "Eight pickup routes",
  "field": "override_match",
  "mode": "auton",
  "duration_s": 30,
  "start_pose": [0.8971, 0.8971, 0],
  "routes": [
    "Pick H Wall", "Pick G Wall", "Pick F Wall", "Pick E Wall",
    "Pick D Wall", "Pick C Wall", "Pick B Wall", "Pick A Wall"
  ],
  "seeds": [17, 23],
  "jitter_mm": 5,
  "heading_jitter_deg": 0.34,
  "save_logs": "all"
}
```

See the [simulation job reference](../../docs/src/content/docs/simulator.mdx#compare-routes-in-one-build) for alternate starts, sweeps and limits. `sim_run` and `sim_batch` wait for the legacy report and retain the project's existing CAD start and touch behavior. Prefer explicit job routes to choose callbacks.

## Simulation behavior profiles

Use `behaviors_read(directory)` to load the version 1 project library. `behaviors_save(directory, document_json)` validates and replaces the full document. Preserve unrelated profiles and assignments. `behaviors_assign(directory, route, names_json)` sets just that route's ordered list. Encode the document and names as JSON strings. See `examples/drivetrain-28002a/behaviors.json` and the simulator guide for node examples and port order.

Profiles share both enabled phases. Use `{"type":"during","phase":"driver"}` or `autonomous` as a signal. A Stack uses `{"type":"stack","item":{"pin":"red","cup":true,"color_up":true,"pin_below":true}}` with zero inputs or the preceding Stack ID. Connect the last Stack to the second input of an action and use `count: 0` for one pass. The first input is the trigger and the optional third input is the curve. Project runs accept only the project's game layouts, currently `empty` (perimeter only), `override_match`, or `override_skills`.

For a timed skills run, use `sim_run` or `sim_batch` with `field=override_skills`, `duration_s=63` and `mode=coding_skills` or `driver_skills`. Profile authors are responsible for programming releases that comply with the game rules. Report seed, mode, first failure, release and capture counts, and replay path. A release alone says nothing about intake retention.

## Typical agent workflow

1. Inspect a log. Verify build provenance, sessions, clock offset, mode intervals, registration and recorded outcome. Preserve source line numbers. Do not infer actual contact or score from estimated pose.
2. Discover channels with `channels LOG 0`; exact channel names include stream identity. Use `events LOG 0 0 200`, `query LOG 0 KIND START END OFFSET LIMIT`, or `series LOG 0 CHANNEL START END OFFSET LIMIT`. Time is seconds relative to the session; raw timestamps remain in fields.
3. Select the appropriate enabled interval, exclude collisions, stale samples, interrupted commands and estimator resets, and verify units. Compare repeated runs; no global claim from a single experiment.
4. Report parameters, units, sample counts, error/holdout metrics, evidence and limitations. Preserve unmeasured values as missing. Do not convert request values to measured voltage or RPM without checking the logged semantics.

## Robot projects

Use `init`, `validate`, `import` and `runs` through MCP.

The project directory contains the Rust application, optional `ozton.json` Hub settings, the robot description, and project-owned CAD. The Hub opens projects with `cad/robot.ozcad/` and its referenced GLB, or with the blank template's `cad/empty.gltf`. A project with an empty scene can describe its hardware in `robot.yaml`. Edit hardware through **Robot → Modifications**. Import the Onshape assembly URL in the Robot workspace’s **Robot** tab to bring in CAD, recognized devices, and assembly mates. Use **Model & field → Replay joints** to bind recorded joints to stable Onshape occurrence IDs in the imported model. Assign Smart Ports directly to recognized CAD components, then restart the simulation after wiring changes. The application owns its routines and mechanism logic.

Launch the desktop with `cargo run --release --locked -p ozton-hub`. Open project geometry from the launcher. Open binary recordings from Field, or pass recording paths after `--`. The GUI and MCP use the shared log reader and analysis types. Keep camera pose as a comparison observation, independent of robot localization and simulation controls. The opt-in companion listener supports pinned HTTPS on private Wi-Fi and USB tethering, plus private Tailscale connections. The versioned contract is in `companion/v1`.

## Devices workspace and multi-iPhone sync

Use the unified **Devices** workspace to manage V5 Brains (connection, serial ports, and Smart Ports), V5 Serial Controllers and desktop HID gamepads (`gilrs`) routed to open Field simulations, and paired iPhone companion devices. Ozton Hub officially supports pairing up to 8 iPhones simultaneously to a single pinned HTTPS listener and combining 2 or more iPhones into one fused field pose stream (`companion/fusion.rs`) via inverse-variance confidence/RMSE weighting and circular heading averaging. Combined arrays can be viewed live in Field or recorded synchronously and fused offline into a single `.log` recording using `ozton_analysis::pose_comparison::fuse_to_recording`.

## Firmware deployment
Use Firmware to configure project builds, stage artifacts, select the upload slot, and run or erase programs on the Brain. Use Devices to inspect the Brain and its USB or controller link. Save the project to store logging, Cargo features, upload slot, and cold uploads in `ozton.json`. App Settings → Firmware Defaults supplies defaults when a project opens without its own choices. Cargo.toml owns the binary, release profile, dependencies, and V5 metadata.

A Rust application folder is the project. Use project_info to inspect Cargo metadata and optional ozton.json; builds are ignored local artifacts in .ozton/builds. Build and upload are independent. Use `builds` and `verify_build` to inspect staged artifacts. Never assume the latest build is the user's intended build. Physical upload is a direct user action: the Hub UI has a one-click Upload button for the selected staged artifact and slot. Never trigger physical upload through MCP, analysis, or tuning actions; do not start, stop or otherwise manipulate the robot through those actions. Build scripts execute arbitrary project code, so only build trusted projects.
