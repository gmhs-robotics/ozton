# Ozton Log Replay

Read-only native desktop visualization of recorded VEX runs. No firmware crates, hardware handles, controller execution, physics simulation, or workspace changes. Macroquad renders an original 3D scene with ground-plane overlays. The supplied Vsim HTML and browser-save archive were reviewed as a UI reference; no Vsim source, styles, or fonts are included. An optional externally supplied model pack is supported.

## Launch

From a desktop with stable Rust and Macroquad's system graphics dependencies:

```sh
git switch feat/log-replay-3d
cd tools/log-replay
cargo run --release -- /absolute/path/to/60.log
cargo run --release -- /absolute/path/to/60.log /absolute/path/to/scene.json
```

Run Cargo from this directory so firmware-target configuration is not selected; if a repository-level Cargo config still sets a VEX target, pass an explicit host target (e.g. x86_64-unknown-linux-gnu, aarch64-apple-darwin). The crate has its own workspace.

## Features

- Direct schema 2 DBG and schema 3/4 S/R/D decoding, percent-decoded values, independent sessions, loss/gap handling and truncated-tail detection.
- Perspective orbit (right mouse drag), wheel zoom, overhead orthographic camera and robot following.
- Tiled field, perimeter, nominal Override goals/loaders, configurable practice obstacles and chassis dimensions. Green registered-start footprint, or first estimated pose if no registration.
- Separately colored estimated, dead-reckoned, predicted, candidate and PATH_TICK trajectories; optional future traces, current pose/heading, ghost footprints, measured velocity vector and two-standard-deviation covariance ellipse.
- Range rays and ground projections at logged acquisition time, accepted/rejected/occluded colors, measured hit and expected-hit markers when sensor mounts are supplied.
- MCL candidate correction indicator; DSR and SD gap timeline markers.
- Playback, pause, reset, 0.25–4x speed, scrubbing, left/right 20 ms steps, Home/End, Page Up/Down to seek previous/next recorded event, timeline hover labels, independent session selection. T toggles overhead, F toggles following, and R resets the camera.
- Discover and plot every finite numeric telemetry field, including motor ports, wheel travel, IMU, range residuals, localization trust, path/PID errors, wheel commands, SD queue, and profile stages where present. Four synchronized plots with min/max pixel bucketing and a 10 ms reference for per-sample profiling durations. Click plots to seek. Profile values are inclusive; do not sum nested stages.
- Searchable channel browser and current-record inspector, including BUILD provenance and untimed text. Click search, type, Enter to exit search; wheel scroll.

## Scene configuration

All coordinates use field-relative metres (+X right, +Y forward); zero heading points along +Y. Heading is treated as counterclockwise by default; set clockwise_heading if required by your log revision. Sensor bearings in scene config are clockwise relative to robot-forward. The registration record overrides width/length when available. The example below is illustrative, NOT surveyed dimensions or the actual Override sensor order.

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

Use the LOCALIZATION_RANGE index, not physical port number. Disable override_goals for a custom practice layout; obstacles contain x_m, y_m, width_m, length_m and height_m. Without mounts the viewer intentionally shows no spatial range rays; range data remains available in plots.

## Interpretation and current limitations

- The displayed robot is its estimated pose, not independent ground truth. Missing pose samples are not simulated. Trails break across sample gaps longer than 0.5 s; the pose is held at the most recent sample.
- Without an optional model pack, goal and loader geometry is simplified and the chassis is a solid cuboid. With the pack, native GLB meshes replace the field primitives. The robot is always a pose-aligned cuboid with configurable width, length and height. No observed moving scoring elements are inferred.
- The current firmware logs MCL mean/covariance and decisions, not individual particle positions. A true particle cloud, full intended route geometry, lookahead points, contact state, lift geometry or actual scoring events require appropriate recorded data. PATH_TICK is a measured trajectory, not the planned route.
- Untimed records are visible as metadata, not placed at fabricated timestamps. Only t_ms establishes the playback time axis. Rows and channels from unknown kinds are retained automatically.
- This is an initial implementation, source-reviewed but not compiled or GUI-tested in the authoring environment. Run cargo check and use a known real run to verify coordinate orientation, sensor mounts, rendering, decoding and performance before relying on it for tuning.

## Vsim reference audit

The browser-save ZIP contains only a 1,789-byte JavaScript entry point and a 340,784-byte stylesheet. The HTML identifies Three.js r186; the entry point references dynamically loaded boot, state, store, GLTFLoader, and ModelLoader modules not present in the archive. The stylesheet contains replay transport, camera selection, event rail, speed controls, and autonomous editor/inspector selectors. It does not contain field or robot meshes, field textures, replay logic, or physics implementation. The independent replay UI uses the useful interaction concepts (camera modes, timeline, event navigation, inspector), not their proprietary implementation. A subsequent HAR and boot module supplied the 23 captured models; the user states redistribution is authorized. The model pack is delivered separately, not committed as binary files. The loader uses standard GLB only, no Vsim code, encryption, physics, or network requests.

## Detailed model pack

Extract the field-only asset archive `ozton-field-models.zip` into `tools/log-replay`. It contains 11 native-ready field and scoring-object GLBs and SHA256SUMS; no robot models. The viewer discovers models/field.glb in its working directory or in its crate directory. The active Override scene requires field.glb and override.glb. For a portable checkout, commit the models/ directory alongside this crate. The asset redistribution permission was confirmed by the user; no Vsim runtime code is required.

Example scene configuration:

```json
{
  "asset_dir": "models",
  "robot_width_m": 0.38,
  "robot_length_m": 0.38,
  "robot_height_m": 0.35,
  "initial_objects": false
}
```

The robot is a solid cuboid aligned with the logged heading; its white arrow points forward. Press M to toggle detailed and schematic field rendering. The native renderer supports static GLB node hierarchy, embedded geometry, base colors, triangle meshes, supplied normals or calculated face normals, and simple directional shading. Full PBR, textures, exact field assembly, moving scoring objects and all-season field assembly are not implemented. Optional initial_objects shows only a nominal subset of starting pin positions, not measured object locations. Verify alignment against surveyed field data. The GLB integration has been source-reviewed but not compiled or GUI-tested.

## NixOS desktop development

From the repository root:

```sh
nix develop .#replay -c cargo run --release --manifest-path tools/log-replay/Cargo.toml -- /path/to/run.log
```

The `replay` shell includes desktop runtime libraries without building cargo-v5. The default shell also supplies the libraries for existing workflows. Miniquad dynamically opens X11 and GLX/EGL libraries, so the shell sets LD_LIBRARY_PATH and preserves the existing value. On NixOS the host OpenGL driver directory is preferred when present. Run the application inside one of these shells, including when launching an already-built binary. The default Miniquad backend is X11 (XWayland on Wayland desktops); native Wayland is not enabled by this change. No flake inputs were changed.
