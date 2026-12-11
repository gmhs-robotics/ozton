# Ozton Robot Hub

## Desktop application

From the repository root:

```sh
nix run .#hub
```

On first launch, choose **New project**, **Open project**, or **Open recording**. The application remembers recent projects, the last opened project, and the theme in its local preferences. File dialogs use the desktop portal on Linux. Recording imports validate and copy logs into the project library without overwriting existing files.

The top header exposes **BUILD**, **UPLOAD**, and **REPLAY**. **BUILD** compiles release firmware and stages an immutable artifact. **UPLOAD** immediately transfers the selected staged artifact to its configured Brain slot with no confirmation dialog; it never rebuilds or starts the program. Upload is disabled while Live USB capture is active. **REPLAY** starts playback of the active recording, or prompts for a recording when none is open. Use **F1** for Quick Actions, **Ctrl/Cmd+Shift+B** to build, or **F5** to replay a recording.

- Overview and recent projects.
- Robot setup: geometry preview, measured footprint, drivetrain, gearing, smart ports, range sensor mounts, tracking/controller/mechanism settings and CAD reference.
- Path planner: top-down CAD canvas with bounded pan and zoom, route and waypoint editing, plan files, and Rust export.
- Build & deploy: release profiles, live build output, staged artifacts, Brain slot selection, and one-click upload without a confirmation dialog.
- Live Robot: read-only binary telemetry over direct Brain or paired controller USB; automatically captures validated packets into a normal .log file in the project runs folder (or a chosen standalone file). Build the robot firmware with `logging`, pair the controller to the Brain, select its USB port, and connect. The field displays a fresh, registered pose.
- Run library: import multiple logs, search, open and refresh.
- 3D replay: resizable inspector/timeline, synchronized plots, event navigation, field layouts, right-drag orbit, middle-drag pan, pointer-centered scroll zoom.
- Diagnostics: recorded phases, route outcomes, sensor and localization health, profile maxima, exportable JSON.
- Calibration and tuning: native CSV selection, telemetry channel selectors, experiment interval and fit parameters, results and export.
- Settings: Vsim-inspired light/dark themes, game accent, local preferences and agent connection information.

Standard field meshes are embedded in the executable. Project-specific asset directories can override them. The replay shows recorded robot motion against the reference field layout.

The headless CLI and MCP remain available for agents. They use the same Rust analysis and project schema as the GUI, and require no graphics dependencies.


Standalone desktop engineering application for Ozton with an agent-first analysis core. The headless CLI and local MCP adapter share one Rust library with an optional desktop replay and geometry preview. No firmware, hardware or physics-simulator dependencies.


## Agent CLI (default)

```sh
nix develop .#hub
cd tools/log-replay
cargo build --release --bin ozton-hub
./target/release/ozton-hub capabilities
./target/release/ozton-hub inspect /path/to/52.log
./target/release/ozton-hub channels /path/to/52.log 0
./target/release/ozton-hub events /path/to/52.log 0 0 200
./target/release/ozton-hub compare /path/to/52.log /path/to/60.log
```

Use the CLI or `ozton-hub serve` for versioned newline-delimited JSON. Use `ozton-hub mcp` for the local stdio MCP adapter. In your agent's MCP configuration, point command to the absolute path of the compiled ozton-hub binary, args ["mcp"]. The adapter is source-reviewed but not client-tested. No display server is needed.

## Robot setup

```sh
./target/release/ozton-hub init ~/robots/override Override
./target/release/ozton-hub validate ~/robots/override/robot.json
./target/release/ozton-hub import ~/robots/override /path/to/52.log
./target/release/ozton-hub runs ~/robots/override
cargo run --release --features gui --bin ozton-replay

```

The manifest records geometry, pivot offset, range mounts, drive gearing and ports, extensible tracking, controller and mechanism settings, and future CAD references. Setup mode previews the configured chassis and sensor directions without fabricating a log. The Run tab uses the same match summary as the CLI. Field score and opponent motion cannot be reconstructed unless recorded.

## Calibration and tuning

- `calibrate CSV [EXPERIMENT]`: existing reference calibration for wheel diameters, track width, pod offsets, range bias/sigma, and Ks/Kv/Ka.
- `tracking-error`: time-aligned reference/measurement error.
- `step`: observed rise time, overshoot, settling.
- `fit-response`: delayed first-order ARX with a chronological holdout and conservative candidate SIMC PI gains where justified.
- `fit-feedforward`: fit applied voltage against measured speed and acceleration.
- `query`, `series`, `decode`: paginated records/series for agent analysis.

See [AGENTS.md](AGENTS.md) for the exact workflow, limitations and command discovery. Do not use computed coefficients as automatically safe robot settings. All analysis and decoding live in the Hub; use `ozton-hub export LOG jsonl|text` for export.


## Launch without Nix

From a desktop with Ozton's pinned Rust nightly and Macroquad's system graphics dependencies:

```sh
cd tools/log-replay
cargo run --release --features gui --bin ozton-replay

```

Run Cargo from this directory so firmware-target configuration is not selected; if a repository-level Cargo config still sets a VEX target, pass an explicit host target (e.g. x86_64-unknown-linux-gnu, aarch64-apple-darwin). The crate has its own workspace.

## Features

- Versioned binary recordings with typed fields, microsecond timestamps, checksum recovery, and truncated-tail detection.
- Perspective orbit (right mouse drag), middle mouse or Shift-right-drag panning, pointer-centered wheel zoom, overhead orthographic camera and robot following.
- Tiled field, perimeter, nominal Override goals/loaders, configurable practice obstacles and chassis dimensions. Green registered-start footprint; no field-relative cube or trail is fabricated before registration.
- Separately colored estimated, dead-reckoned, predicted, candidate and PATH_TICK trajectories; optional future traces, current pose/heading, ghost footprints, measured velocity vector and two-standard-deviation covariance ellipse.
- Raw measured range rays at the estimated pose corresponding to acquisition time. Each sensor has a fixed color; no predicted hit, floor projection, or wall snapping. Invalid or stale measurements are omitted.
- MCL candidate correction indicator; DSR and SD gap timeline markers.
- Playback, pause, reset, 0.25–4x speed, scrubbing, left/right 20 ms steps, Home/End, Page Up/Down to seek previous/next recorded event, timeline hover labels, independent session selection. T toggles overhead, F toggles following, R resets the camera, J seeks registration, G expands the graphs, and L cycles the field layout (Match / Skills / Empty).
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

The checked-in models/ directory contains 11 native-ready field and scoring-object GLBs and SHA256SUMS; no robot models. The viewer bundles field.glb and override.glb. Projects can supply compatible GLBs through their scene settings. No separate download is needed. The asset redistribution permission was confirmed by the user; no Vsim runtime code is required.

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

From the repository root:

```sh
nix develop .#hub -c cargo run --release --manifest-path tools/log-replay/Cargo.toml --features gui --bin ozton-replay
```

The `replay` shell includes desktop runtime libraries without building cargo-v5. The default shell also supplies the libraries for existing workflows. Miniquad dynamically opens X11 and GLX/EGL libraries, so the shell sets LD_LIBRARY_PATH and preserves the existing value. On NixOS the host OpenGL driver directory is preferred when present. Run the application inside one of these shells, including when launching an already-built binary. The default Miniquad backend is X11 (XWayland on Wayland desktops); native Wayland is not enabled by this change. No flake inputs were changed.

## Desktop visual design

The desktop shell keeps the original Vsim 2-inspired palette, Override Pixel typography, square panels, accent rails, and underlined tabs. The default accent is Override gold (`#f5c518`). Cyan, Push Back orange, High Stakes lime, and the light theme are available in Settings. The shared egui theme styles the workspace tabs, tooltips, task progress, and notifications. Macroquad draws the interactive 3D field.


The native desktop shell embeds the existing project-provided `assets/OverridePixel.ttf` at build time. Both proportional and monospace font families use it first, with egui's default fonts as glyph fallback. No new font binary or website source is distributed by this styling change. The project must retain permission to use its existing assets.

## Path planner

Open the **Path Planner** tab. Select a robot project to use its surveyed footprint and field dimensions. Use the left route tree, center field canvas, and right control inspector.

- Left-click empty field space to append the selected cubic or straight segment; right-click to append a line.
- Drag endpoints and cubic handles. Moving an endpoint also translates its attached handles.
- Middle-drag pans, scrolling zooms toward the pointer, and Fit field resets the view.
- Select an endpoint or handle in the inspector to enter precise X/Y values, convert or split a segment, and delete geometry.
- Save editable plans as JSON. Ctrl/Cmd+Z and Ctrl/Cmd+Shift+Z undo/redo; Ctrl/Cmd+S saves.
- Export Rust writes a host-build module, not runtime allocation on the V5. The plan remains independent of the firmware workspace.

### Integrating a plan with Ozton

Export `planned_paths.rs` into the application repository. Its numbered functions `path_1(limits)`, `path_2(limits)`, etc. use Ozton's real `PathBuilder`; pass the application's calibrated `ozton_math::path::Limits`. Add `ozton-math` as a build dependency if it is not already present.

In the application's existing build.rs, add a module and call it from the existing build function:

```rust
mod planned_paths;

// Within your existing build function, after creating actual calibrated limits:
let path = planned_paths::path_1(limits).expect("valid authored path");
let mut out = std::fs::File::create(
    std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap())
        .join("planned_samples.rs"),
)?;
planned_paths::write_path(&mut out, "PLANNED_PATH_1", &path)?;
```

Include the generated samples in firmware and use the existing Ozton motion controller:

```rust
include!(concat!(env!("OUT_DIR"), "/planned_samples.rs"));

// Within the autonomous route, using your configured drivetrain and controller:
let path = ozton::motion::prepare_path(
    &drivetrain, MOTION, PLANNED_PATH_1, PLANNED_PATH_1_LIMITS,
)?;
ozton::motion::PurePursuit::new().with_config(MOTION)
    .run(&mut drivetrain, &path).await?;
```

The generated geometry follows Ozton's +X-right, +Y-forward, CCW-heading convention. Heading is derived from the tangent. Independent turn commands, mechanism actions, reverse travel and per-segment velocity settings are not generated by this initial editor. The field footprint display is not an obstacle avoidance guarantee. The host builder applies actual speed, acceleration and wheel constraints; do not interpret the geometric preview as a timed trajectory.

Agent tools: `ozton-hub plan-inspect PLAN_JSON [ROBOT_JSON]` and `ozton-hub plan-rust PLAN_JSON`, or the matching MCP tools.

The field preview, replay, and 2D planner use the same CAD perimeter, tiles, and game geometry. The 2D planner starts fitted to the playing area and stops panning at the field edges while zoomed in.

## Rust project IDE and deployment

Open the Rust application directory (for example `override/` containing Cargo.toml), not a separate Hub-only project. Optional `ozton.json` stores the survey and editing metadata; legacy robot.json remains readable. Cargo.toml is the source of truth for the firmware package, binary and V5 slot/icon/compression/transfer strategy. The editor's controller and mechanism JSON still requires an explicit integration into application Rust; arbitrary existing Rust is not round-tripped or regenerated by the Hub.

In **Build & deploy**, choose competition or logging firmware, and build in the application's own Nix shell if appropriate. The Hub captures Cargo's executable artifact, extracts its ARM ELF loadable sections using the cargo-v5 binary conversion rules, and stages a checksum-verified firmware.bin plus provenance in the ignored .ozton/builds/<id>/ directory. Subsequent builds or edits do not overwrite that snapshot. Select a staged build and click **Upload now** to immediately transfer that immutable artifact to the selected Brain slot. Upload does not rebuild and opens no confirmation dialog. Upload passes --file to cargo-v5 with the saved metadata, uses the selected differential/full strategy and cold-base retry when required, and does not run Cargo build or automatically start the robot. Do not run the old upload script concurrently. Connect exactly one V5 device; multi-device interactive selection is not yet supported.

Agent commands:
```sh
ozton-hub project-info /path/to/override
ozton-hub build /path/to/override competition nix
ozton-hub builds /path/to/override
ozton-hub verify-build /path/to/override BUILD_ID
ozton-hub upload /path/to/override BUILD_ID 1 --confirm
```
Physical upload is deliberately not exposed as an MCP tool. The current project state is not a guarantee of the staged build's source state; confirm the build ID, logging mode and slot before deploying. Real hardware transfer and Nix builds must be verified before retiring Override's existing upload script.

## Toolchain
The root rust-toolchain.toml pins the compiler for firmware, Hub, and host code generation. The Hub invokes the pinned compiler for firmware builds, not the compiler inherited from the desktop process. An application's own pin must match Ozton's; incompatible pins are rejected. The Vexide release is locked to 0.9.0-beta.1. Nix reads the same root toolchain file; CI reads its channel rather than maintaining a second compiler pin.

## Production workflow

Launch the desktop app from the Ozton checkout with `nix run .#hub`. Open the sibling Rust application folder. The Hub validates and regenerates robot.ron-derived Rust before building; it creates a minimal build.rs when absent and preserves existing custom build scripts. Shared build support is in tools/robot-description/build_support.rs and path_support.rs. Build and upload remain separate. Differential transfer bases persist per project and slot in .ozton/transfer; immutable firmware snapshots remain in .ozton/builds. Use Calibration & tuning / Drive load or Pulse response instead of the old Override Python fitter. Drive load requires the recorded gearing and wheel size to match the current description; pulse fitting requires bidirectional excitation for a validated candidate. Physical transfer remains a separate hardware check.


### Autonomous iteration without an SD card

Build with logging (enabled by default for projects exposing the logging feature), select the staged build and click **Upload now**. The transfer starts immediately with no confirmation prompt. Open Telemetry → Live, select the direct Brain or paired controller USB port and connect before enabling autonomous. The Hub records validated frames automatically as soon as the USB capture opens. With a project open, the file is saved under `<project>/runs/usb-*.log` and appears in the Run library after capture ends; without a project, Connect asks where to save the `.log` file. Live shows the exact destination path and a **Copy path** action. **Stop & review** flushes and closes the file before opening it in replay; **Review capture** opens the flushed prefix without ending capture. After stopping, **Save copy…** copies the completed log to another folder. There is no separate Save step for the original capture. The field separates the intended reference (white) from measured trajectories; Motion shows cross-track and terminal errors, progress, wheel requests, measured velocity, and the path-speed comparison. USB capture is read-only; enable and stop the robot using normal VEX controls.

The Plan workspace can overlay recorded reference and measured motion. Builds using the shared host path writer also stage exact generated trajectory samples, including physical speed caps and nominal times, for preview before driving. They are read-only profiles of the selected artifact, not editable replacements for handwritten autonomous code. Select the corresponding staged artifact in Build & Deploy to switch profiles. Path editing still uses geometric controls and explicit Rust export; the generated profile is not silently substituted for source geometry.

## Workspace terminal and diagnostics

Open **Terminal** from the bottom status bar, resize the docked panel, or pop it out into a floating panel. Build and upload automatically reveal the console. Cargo's actual completed/total unit counts drive compilation progress; preparation, staging and transfers without a known total remain indeterminate. Ctrl+` toggles the terminal. Filter and Clear view affect only the visible console, not the persistent log. The terminal can run non-interactive shell commands in the active project (no PTY or interactive stdin). Do not enter secrets: commands and output are recorded locally.

The desktop writes a per-launch JSONL diagnostic file in the Hub settings directory's `logs/` subfolder (override using `OZTON_HUB_LOG_DIR`). **Hub log…** saves a snapshot. It contains UI events, streamed build/upload output, USB discovery and connection events, and periodic capture counters. Binary robot telemetry remains in the project's `runs/` directory. Nothing is transmitted automatically. Review output before sharing.

Adjust the saved UI scale in Settings → Appearance; the default is 125%. The 3D view uses the same effective pixel scale as the UI.

Controller USB captures tolerate temporary `USER_READ` packet timeouts, including while waiting for robot firmware to start. The Hub waits up to 900 ms per request, backs off from 100 ms to 2 s between missed replies, retains the same capture file, and records retry/recovery in the Hub diagnostic journal. Disconnect explicitly to stop recording; genuine serial errors still terminate the capture.
