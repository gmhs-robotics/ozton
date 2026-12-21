# Ozton Robot Hub

## Desktop application

From the repository root:

```sh
nix run .#hub
```

Use the launcher to open a project or go directly to **Field sessions**. Field tabs support independent USB captures, replays, simulations, and camera feeds. Turn on **Tile** and pin the sessions you want to see together. Standard field meshes ship inside the Hub, and projects can supply their own assets.

See the [Hub guide](../../docs/src/sdk-hub.md) for workspace controls and private companion setup. See the [verification notes](companion/verification.md) for a loopback camera smoke test. The headless `ozton-cli` uses the same Rust analysis and binary log reader.

## Agent CLI

```sh
nix develop .#hub
cargo build --release --locked --manifest-path hub/Cargo.toml -p ozton-cli
./hub/target/release/ozton-cli capabilities
./hub/target/release/ozton-cli inspect /path/to/52.log
./hub/target/release/ozton-cli channels /path/to/52.log 0
./hub/target/release/ozton-cli events /path/to/52.log 0 0 200
./hub/target/release/ozton-cli compare /path/to/52.log /path/to/60.log
```

Use the CLI or `ozton-cli serve` for versioned newline-delimited JSON. Use `ozton-cli mcp` for the local stdio MCP adapter. In your agent's MCP configuration, point command to the absolute path of the compiled ozton-cli binary, args ["mcp"]. No display server is needed.

## Robot setup

```sh
./hub/target/release/ozton-cli init ~/robots/override Override
./hub/target/release/ozton-cli validate ~/robots/override/robot.json
./hub/target/release/ozton-cli import ~/robots/override /path/to/52.log
./hub/target/release/ozton-cli runs ~/robots/override
nix run .#hub
```

The manifest records geometry, pivot offset, range mounts, drive gearing and ports, extensible tracking, controller and mechanism settings, and CAD references. The Robot workspace opens on the configured chassis and sensor directions. Use **Field** to show the event field around the robot. The Field workspace uses the same match summary as the CLI.

## Calibration and tuning

- `calibrate CSV [EXPERIMENT]`: existing reference calibration for wheel diameters, track width, pod offsets, range bias/sigma, and Ks/Kv/Ka.
- `tracking-error`: time-aligned reference/measurement error.
- `step`: observed rise time, overshoot, settling.
- `fit-response`: delayed first-order ARX with a chronological holdout and conservative candidate SIMC PI gains where justified.
- `fit-feedforward`: fit applied voltage against measured speed and acceleration.
- `query`, `series`, `decode`: paginated records/series for agent analysis.

See [AGENTS.md](AGENTS.md) for the exact workflow, limitations and command discovery. Do not use computed coefficients as automatically safe robot settings. All analysis and decoding live in the Hub; use `ozton-cli export LOG jsonl|text` for export.


## Launch without Nix

From the repository root on a desktop with the pinned Rust nightly and native graphics dependencies (`eframe` + `wgpu`):

```sh
cargo run --release --locked --manifest-path hub/Cargo.toml -p ozton-hub
```

The SDK workspace targets desktop hosts. Select the host target explicitly if your local Cargo configuration targets the V5.

## Features

- Versioned binary recordings with typed fields, microsecond timestamps, checksum recovery, and truncated-tail detection.
- Perspective orbit (right mouse drag), middle mouse or Shift-right-drag panning, pointer-centered wheel zoom, overhead orthographic camera and robot following.
- Tiled field, perimeter, nominal Override goals/loaders, configurable practice obstacles and chassis dimensions. Green registered-start footprint; no field-relative cube or trail is fabricated before registration.
- Separately colored estimated, dead-reckoned, predicted, candidate and PATH_TICK trajectories; optional future traces, current pose/heading, ghost footprints, measured velocity vector and two-standard-deviation covariance ellipse.
- Raw measured range rays at the estimated pose corresponding to acquisition time. Each sensor has a fixed color; no predicted hit, floor projection, or wall snapping. Invalid or stale measurements are omitted.
- MCL candidate correction indicator; DSR and SD gap timeline markers.
- Independent replay session selection, playback, pause, 0.25–8× speed, scrubbing, Home/End and Left/Right seeking. Hold Shift to seek in 0.25 s steps. Select an event or registration marker to jump to its timestamp.
- Discover and plot every finite numeric telemetry field, including motor ports, wheel travel, IMU, range residuals, localization trust, path/PID errors, wheel commands, SD queue, and profile stages where present. Four synchronized plots with min/max pixel bucketing and a 10 ms reference for per-sample profiling durations. Click plots to seek. Profile values are inclusive; do not sum nested stages.
- Brain-style status display (reconstructed, not captured LCD pixels), 21-port telemetry grid, battery, estimator state, measured ranges, profiling, graph presets, searchable event list with click-to-seek, and current-record inspector including BUILD provenance and untimed text. Click search, type, Enter to exit search; wheel scroll.

## Scene configuration

All coordinates use field-relative metres (+X right, +Y forward); zero heading points along +Y. Heading is treated as counterclockwise by default; set clockwise_heading if required by your log revision. Sensor bearings in scene config are counterclockwise relative to robot-forward, matching Ozton: -90 degrees is right and +90 degrees is left. The registration record overrides width/length when available. The example below is illustrative; exact surveyed mounts are selected automatically for the three recognized historical Override build hashes unless overridden by explicit sensors.

```json
{
  "width_m": 3.5664,
  "length_m": 3.5664,
  "robot_width_m": 0.38,
  "robot_length_m": 0.38,
  "robot_height_m": 0.35,
  "clockwise_heading": false,
  "override_goals": true,
  "sensors": {
    "0": { "right_m": 0.0, "forward_m": 0.15, "bearing_deg": 0.0, "height_m": 0.09 }
  },
  "obstacles": []
}
```

Use the LOCALIZATION_RANGE index, not physical port number. Disable override_goals for a custom practice layout; obstacles contain x_m, y_m, width_m, length_m and height_m. Without mounts the viewer intentionally shows no spatial range rays; range data remains available in plots. The historical Override preset matches right/left/front/rear indices 0/1/2/3, ports 21/2/10/3. Set auto_survey_mounts=false to disable it, and range_max_age_s to change the default 0.5 s display freshness limit.

## Interpretation and current limitations

- The displayed robot is its estimated pose, not independent ground truth. Missing pose samples are not simulated. Trails break across sample gaps longer than 0.5 s; the pose is held at the most recent sample.
- The field uses native CAD meshes. The robot is a pose-aligned cuboid with configurable width, length, and height. Moving scoring elements require recorded positions.
- The current firmware logs MCL mean/covariance and decisions, not individual particle positions. A true particle cloud, full intended route geometry, lookahead points, contact state, lift geometry or actual scoring events require appropriate recorded data. PATH_TICK is a measured trajectory, not the planned route.
- Untimed records are visible as metadata, not placed at fabricated timestamps. The raw t_ms values are retained. When at least two TRACKING_UPDATE pairs establish a consistent tracking/logger clock offset, snapshot-derived localization telemetry is aligned to the logger clock and sample_ms is converted using the same offset. Otherwise original timestamps are used. Rows and channels from unknown kinds are retained automatically.
- Use a known real run to verify coordinate orientation, sensor mounts, decoding, and performance before relying on replay for tuning.

## Vsim reference audit

The browser-save ZIP contains only a 1,789-byte JavaScript entry point and a 340,784-byte stylesheet. The HTML identifies Three.js r186; the entry point references dynamically loaded boot, state, store, GLTFLoader, and ModelLoader modules not present in the archive. The stylesheet contains replay transport, camera selection, event rail, speed controls, and autonomous editor/inspector selectors. It does not contain field or robot meshes, field textures, replay logic, or physics implementation. The independent replay UI uses the useful interaction concepts (camera modes, timeline, event navigation, inspector), not their proprietary implementation. A subsequent HAR and boot module supplied the 23 captured models; the user states redistribution is authorized. The 11 field-only native-ready GLBs are committed to models/; the robot models are excluded. The loader uses standard GLB only, no Vsim code, encryption, physics, or network requests.

## Detailed model pack

The checked-in `models/` directory contains 11 field and scoring-object GLBs and `SHA256SUMS`. The viewer bundles `field.glb` and `override.glb` for the field, goals, and fixtures.

In **Robot setup**, select a numbered device marker in the 3D preview to edit the smart port and surveyed mount. Save hardware changes to `robot.yaml`. Use **Model & field** to import a robot GLB and adjust its alignment. External GLBs are copied into the project’s `cad/` directory. With no selected project model, the preview uses the simulation model if available, then the configured chassis box. The **Simulation** tab manages Onshape imports and physics in `sim_robot.json`.

Use **AprilTag** to survey an optional flat tag36h11 on the robot. Enter the ID (200–255), black-square side, height above the field floor, center offset from the tracking origin, and orientation of the tag top. **Save project settings** records the tag and model configuration in `ozton.json`.

The CAD field includes the four VEX GPS code strips and tagCircle21h7 targets on the Override goals. Reference data comes from the [VEX Override field drawings and assembly guide](https://manuals.vex.com/v5/override/v2.2/appendix-a/), [VEX GPS strip installation guide](https://kb.vex.com/hc/en-us/articles/4402678201620-Mounting-the-GPS-Field-Code-Strips), and [Override Fusion part library](https://github.com/VEX-CAD/VEX-CAD-Fusion-360-Library/tree/main/Field%20Elements/Override). The targets are rendered for field reference. The desktop app does not simulate GPS or camera measurements.

Example scene configuration:

```json
{
  "asset_dir": "models",
  "robot_width_m": 0.38,
  "robot_length_m": 0.38,
  "robot_height_m": 0.35,
  "initial_objects": true
}
```

The robot is a solid cuboid aligned with the logged heading; its white arrow points forward. The native renderer supports static GLB node hierarchy, embedded geometry, base colors, triangle meshes, supplied normals or calculated face normals, and simple directional shading. The Override layout uses the captured nominal CAD tile transforms (598.058 mm pitch, upside-down local mesh), goal colors, tape orientation, loader positions and toggle mounts. The opaque perimeter GLB is restored. Toggle faces, transparent materials, full PBR, textures, moving scoring objects and all-season field assembly are not fully implemented. The default Match arrangement shows 37 pins (including 16 nested and 5 goal pins) and 36 cups. Skills removes the five goal pins; Empty hides loose objects. The field selector changes these reference layers without reloading meshes or altering localization. Actual object trajectories and off-field supplies are not shown. Verify alignment against surveyed field data.

## NixOS desktop development

Run the Hub inside the Nix shell for X11 and OpenGL runtime dependencies. Wayland desktops can use XWayland.

```sh
nix develop .#hub -c cargo run --release --locked --manifest-path hub/Cargo.toml -p ozton-hub
```

## Desktop visual design

The Field workspace centers the viewport with sessions and properties in the sidebar and the timeline below. The default accent is Override gold (`#f5c518`). Settings includes cyan, Push Back orange, High Stakes lime, and a light theme. The desktop embeds `assets/OverridePixel.ttf` and uses egui's default fonts for fallback glyphs. `wgpu` draws the 3D views.

## Rust project IDE and deployment

Open the Rust application directory (for example `override/` containing Cargo.toml), not a separate Hub-only project. Optional `ozton.json` stores the survey and editing metadata; legacy robot.json remains readable. Cargo.toml is the source of truth for the firmware package, binary and V5 slot/icon/compression/transfer strategy. The editor's controller and mechanism JSON still requires an explicit integration into application Rust; arbitrary existing Rust is not round-tripped or regenerated by the Hub.

In **Deploy**, choose the firmware profile and whether to use the project development shell. **Build** stages a checksum-verified firmware binary and its provenance in `.ozton/builds/<id>/`. The header **Upload** action builds and uploads without starting the program. **Run** also starts the selected Brain slot. The staged-build **Upload now** action transfers the selected artifact. USB capture must be stopped before the Hub can upload.

Agent commands:
```sh
ozton-cli project-info /path/to/override
ozton-cli build /path/to/override competition nix
ozton-cli builds /path/to/override
ozton-cli verify-build /path/to/override BUILD_ID
ozton-cli upload /path/to/override BUILD_ID 1 --confirm
```
Physical upload is deliberately not exposed as an MCP tool. The current project state is not a guarantee of the staged build's source state; confirm the build ID, logging mode and slot before deploying. Real hardware transfer and Nix builds must be verified before retiring Override's existing upload script.

## Toolchain
The root rust-toolchain.toml pins the compiler for firmware, Hub, and host code generation. The Hub invokes the pinned compiler for firmware builds, not the compiler inherited from the desktop process. An application's own pin must match Ozton's; incompatible pins are rejected. The Vexide release is locked to 0.9.0-beta.1. Nix reads the same root toolchain file; CI reads its channel rather than maintaining a second compiler pin.

## USB captures

In the **Field** workspace's Sessions list, choose **Add → USB robot**, then select a Brain or paired controller port. Firmware must expose telemetry via the `logging` feature. Each project capture writes a unique `usb-*.log` in `runs/`. Without a project, choose the capture path in the save dialog. **Review capture** opens the complete records available so far. **Stop & review** finalizes the capture before opening it. **Save copy…** is available after capture ends.

## Workspace terminal and diagnostics

Open **Terminal** from the bottom status bar, resize the docked panel, or pop it out into a floating panel. Build and upload automatically reveal the console. Cargo's actual completed/total unit counts drive compilation progress; preparation, staging and transfers without a known total remain indeterminate. Ctrl+` toggles the terminal. Filter and Clear view affect only the visible console, not the persistent log. The terminal can run non-interactive shell commands in the active project (no PTY or interactive stdin). Do not enter secrets: commands and output are recorded locally.

The desktop writes a per-launch JSONL diagnostic file in the Hub settings directory's `logs/` subfolder (override using `OZTON_HUB_LOG_DIR`). **Hub log…** saves a snapshot. It contains UI events, streamed build/upload output, USB discovery and connection events, and periodic capture counters. Binary robot telemetry remains in the project's `runs/` directory. Nothing is transmitted automatically. Review output before sharing.

Adjust the saved UI scale in Settings → Appearance; the default is 125%. The 3D view uses the same effective pixel scale as the UI.

Controller USB captures tolerate temporary `USER_READ` packet timeouts, including while waiting for robot firmware to start. The Hub waits up to 900 ms per request, backs off from 100 ms to 2 s between missed replies, retains the same capture file, and records retry/recovery in the Hub diagnostic journal. Disconnect explicitly to stop recording; genuine serial errors still terminate the capture.
