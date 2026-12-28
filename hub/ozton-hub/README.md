# Ozton Robot Hub

## Desktop application

From the repository root:

```sh
cargo run --release --locked -p ozton-hub
```

Use the launcher to open a project or go directly to **Field sessions**. Field tabs support independent USB captures, replays, simulations, and camera feeds. Turn on **Tile** and pin the sessions you want to see together. Standard field meshes ship inside the Hub, and projects can supply their own assets.

Under **Settings → Controls**, use **Controller (UI)** for [gamepad navigation](../../docs/src/content/docs/hub.mdx#controller-navigation) and **Keyboard** for shortcuts. Bumpers cycle workspaces, Field tabs and settings sections. Robot driving controls remain specific to the selected robot.

See the [Hub guide](../../docs/src/content/docs/hub.mdx) for workspace controls and private companion setup. See the [verification notes](companion/verification.md) for a loopback camera smoke test.

## Simulation performance

In Field control, add behavior profiles to the selected route and drag them into update order. Use **Save Project** to keep the order. Profiles share the simulation clock.

Open **Simulation settings** for five physics presets, independent solver passes, speed and the SD card. Adjust physics during practice or before starting a timed run. **Custom** indicates an override. Low minimizes solver work. Standard enables chain tension. High and Ultra also enable individual link collisions. The CPU impact bar is a qualitative estimate.

Hub creates a persistent `sd/` folder in the project on simulation launch. Eject or change cards before starting. See the [simulation guide](../../docs/src/content/docs/simulator.mdx) for details.

## Agent access

Hub automatically serves Streamable HTTP at `http://127.0.0.1:8721/mcp` by default. Use `ozton --mcp` for headless hosting. See [Connect an agent](../../docs/src/content/docs/hub.mdx#connect-an-agent) for access, standalone mode and read-only settings.

## Robot projects

The manifest records geometry, pivot offset, range mounts, drive gearing and ports, extensible tracking, controller and mechanism settings, and CAD references. The Robot workspace opens on the configured chassis and sensor directions. Use **Field** to show the event field around the robot. The Field workspace uses the same match summary as MCP.

## Recording analysis

- `tracking-error`: time-aligned reference/measurement error.
- `step`: observed rise time, overshoot, settling.
- `query`, `series`, `decode`: paginated records/series for agent analysis.

See [AGENTS.md](AGENTS.md) for the exact workflow, limitations and command discovery.


## Building from source

From the repository root on Windows, macOS, or Linux with the pinned Rust toolchain and native graphics dependencies (`GPUI` + `wgpu`):

```sh
cargo run --release --locked -p ozton-hub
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

All coordinates use field-relative metres (+X right, +Y forward). Zero heading points along +Y, and positive angles turn left. Sensor bearings follow the same convention relative to robot forward. The registration record overrides width and length when available. Set the range-sensor mounts to the project survey.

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

Use the `LOCALIZATION_RANGE` index for the scene's sensor key. `override_goals` controls the standard goal layout. Obstacles use `x_m`, `y_m`, `width_m`, `length_m`, and `height_m`. Range values remain available in plots when mounts are missing. `range_max_age_s` sets the display freshness limit and defaults to 0.5 seconds.

## Interpretation and current limitations

- The displayed robot is its estimated pose, not independent ground truth. Missing pose samples are not simulated. Trails break across sample gaps longer than 0.5 s; the pose is held at the most recent sample.
- The field uses native CAD meshes. The robot is a pose-aligned cuboid with configurable width, length, and height. Moving scoring elements require recorded positions.
- The current firmware logs MCL mean/covariance and decisions, not individual particle positions. A true particle cloud, full intended route geometry, lookahead points, contact state, lift geometry or actual scoring events require appropriate recorded data. PATH_TICK is a measured trajectory, not the planned route.
- Untimed records are visible as metadata, not placed at fabricated timestamps. The raw t_ms values are retained. When at least two TRACKING_UPDATE pairs establish a consistent tracking/logger clock offset, snapshot-derived localization telemetry is aligned to the logger clock and sample_ms is converted using the same offset. Otherwise original timestamps are used. Rows and channels from unknown kinds are retained automatically.
- Use a known real run to verify coordinate orientation, sensor mounts, decoding, and performance before relying on replay for tuning.

## Vsim reference audit

The browser-save ZIP contains only a 1,789-byte JavaScript entry point and a 340,784-byte stylesheet. The HTML identifies Three.js r186; the entry point references dynamically loaded boot, state, store, GLTFLoader, and ModelLoader modules not present in the archive. The stylesheet contains replay transport, camera selection, event rail, speed controls, and autonomous editor/inspector selectors. It does not contain field or robot meshes, field textures, replay logic, or physics implementation. The independent replay UI uses the useful interaction concepts (camera modes, timeline, event navigation, inspector), not their proprietary implementation. A subsequent HAR and boot module supplied the 23 captured models; the user states redistribution is authorized. The field pack retains the original mesh attribution and only the parts used by Override.

## Scene assets

The shared scene library loads field geometry and layout from `common/ozton-game/fields/override/` and assigns CAD finishes from `hub/ozton-scene/catalog/vex.toml` and `common/ozton-game/catalog/finishes.toml`. Robot geometry stays in the project CAD bundle. See [ozton-scene](../ozton-scene/README.md) for the asset format.

Click a cube face, edge, or corner to align the view. Drag the cube to orbit. Double-click it or press Home over the viewport to frame the scene. Shift-drag to pan and scroll to zoom. Realtime raster graphics use automatic mesh detail, filtered shadows, material textures, screen-space reflections and ambient occlusion.

Use **Settings → Graphics** for antialiasing, shadows, reflections, full CAD, frame pacing, render statistics and FSR 1 upscaling. Linux and FreeBSD also offer VSync and discrete GPU selection. Choose Studio, Daylight, Sunset or the theme background in **Settings → Theme → World lighting**. [ozton-graphics](../ozton-graphics/) supplies pacing and upscaling.

Use **Export → Blender scene…** on a Field recording for a native, editable `.blend` file. Hub invokes Blender 4.5 or later from the system path, `OZTON_BLENDER` or the executable selected under **Recording**. Select automatic camera cuts or pick the whole field, overhead, follow, scoring or current viewport angle. The default Cycles setup uses AgX, adaptive sampling, denoising and a studio light rig. See [Recording](../../docs/src/content/docs/recording.mdx) for animation and delivery settings.

In **Robot setup**, select a numbered device marker in the 3D preview to edit the smart port and surveyed mount. The **Simulation** tab imports the Onshape model into `cad/robot.ozcad/` and assigns Smart Ports directly to recognized CAD components. Hub saves wiring, geometry, and simulation settings in the same `bundle.json`. Projects without CAD can use `robot.yaml`. Use **Model & field** to bind replay joints to Onshape occurrences.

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

Without robot CAD, the robot is a solid cuboid aligned with the logged heading. Its white arrow points forward. The native renderer supports static GLB node hierarchy, embedded geometry, base colors, triangle meshes, supplied normals or calculated face normals, and simple directional shading. The Override layout uses the captured nominal CAD tile transforms (598.058 mm pitch, upside-down local mesh), goal colors, tape orientation, loader positions and toggle mounts. The opaque perimeter GLB is restored. Toggle faces, transparent materials, full PBR, textures, moving scoring objects and all-season field assembly are not fully implemented. The default Match arrangement shows 37 pins (including 16 nested and 5 goal pins) and 36 cups. Skills removes the five goal pins; Empty hides loose objects. The field selector changes these reference layers without reloading meshes or altering localization. Actual object trajectories and off-field supplies are not shown. Verify alignment against surveyed field data.

## Desktop visual design

The [HTML design reference](../../docs/public/branding/ozton-hub.html) shows the launcher and Field workspace. GPUI renders the native app. Field places sources on the left, session tabs above the scene, the inspector on the right and the timeline below. Panels and the split viewport are resizable by dragging their borders (double-click to reset). The default accent is Override gold (`#f5c518`). Settings includes cyan, Push Back orange, High Stakes lime, and a light theme. The desktop uses native system fonts through GPUI. `wgpu` draws the 3D views.

## Rust project IDE and deployment

Open the Rust application directory containing `Cargo.toml`, such as `override/`. `ozton.json` stores Hub metadata, CAD references, and the tag survey. `robot.yaml` stores hardware configuration. `Cargo.toml` owns the firmware package, binary, and V5 deployment metadata. Robot behavior stays in application Rust.

Open **Behaviors** to create simulated teammate profiles for autonomous and driver runs. Press **Shift+A** on the canvas to add nodes, drag between sockets to connect them, and right-click an input to disconnect it. Assign a profile to a route and save it to the project’s `behaviors.json`. **Field → Simulation** shows assignments, stress tests, and run events.

Use the top-right **Build**, **Upload**, and **Run** buttons from any workspace. **Build** stages a checksum-verified firmware binary and its provenance in `.ozton/builds/<id>/`. **Upload** builds and uploads to the selected Brain slot without starting it. **Run** builds, uploads, and starts the selected Brain slot. In **Firmware**, choose the logging profile, manage staged builds, or click **Upload selected** to transfer a previously staged artifact. USB capture must be stopped before the Hub can upload.

Agents can inspect staged artifacts through `project_info`, `builds` and `verify_build`. Physical upload is deliberately not exposed as an MCP tool. The current project state is not a guarantee of the staged build's source state; confirm the build ID, logging mode and slot before deploying. Real hardware transfer should be verified before retiring Override's existing upload script.

## Toolchain
The root rust-toolchain.toml pins the compiler for firmware, Hub, and host code generation. When `rustup` is installed, the Hub invokes the pinned compiler for firmware builds; otherwise it uses `cargo` on `PATH`. An application's own pin must match Ozton's; incompatible pins are rejected. The Vexide release is locked to 0.9.0-beta.1. CI reads the same root toolchain file rather than maintaining a second compiler pin.

## USB captures

In the **Field** workspace's Sessions list, choose **Source → USB robot**, then select a Brain or paired controller port. Firmware must expose telemetry via the `logging` feature. Each project capture writes a unique `usb-*.log` in `runs/`. Without a project, choose the capture path in the save dialog. **Review capture** opens the complete records available so far. **Stop & review** finalizes the capture before opening it. **Save copy…** is available after capture ends.

## Workspace terminal and diagnostics

Open **Terminal** from the bottom status bar, drag its top edge (or the top edge of the status bar) up to resize it, expand it with the maximize toggle, or pop it out into a floating panel. Output is shown chronologically with color-coded errors and warnings, level filters, search, auto-scroll to tail, and command history (Up/Down arrows). Build and upload automatically reveal the console, and the status bar shows an error count badge when errors arrive while closed. Cargo's actual completed/total unit counts drive compilation progress; preparation, staging and transfers without a known total remain indeterminate. Ctrl+` toggles the terminal. Filter and Clear view affect only the visible console, not the persistent log. The terminal can run non-interactive shell commands in the active project (no PTY or interactive stdin). Do not enter secrets: commands and output are recorded locally.

Hub automatically stores desktop events and connected iPhone diagnostics in a per-launch JSONL file under the settings directory's `logs/` subfolder. Set `OZTON_HUB_LOG_DIR` to choose another location. **Copy diagnostics path** copies the current file's location. The project's `runs/` directory holds structured telemetry for replay.

Adjust **Interface scale** in **Settings → General**. Hub saves your choice from 80% to 200%. Reset returns it to 100%.

Controller USB captures tolerate temporary `USER_READ` packet timeouts, including while waiting for robot firmware to start. The Hub waits up to 900 ms per request, backs off from 100 ms to 2 s between missed replies, retains the same capture file, and records retry/recovery in the Hub diagnostic journal. Disconnect explicitly to stop recording; genuine serial errors still terminate the capture.
