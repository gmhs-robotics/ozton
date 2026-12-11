# Ozton Log Replay

Read-only native desktop visualization of recorded VEX runs. No firmware crates, hardware handles, controller execution, physics simulation, or workspace changes. Macroquad renders an original 3D scene with ground-plane overlays. The Vsim public loading page is a reference for the concept only; no Vsim source or assets are included.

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
- Playback, pause, reset, 0.25–4x speed, scrubbing, left/right 20 ms steps, independent session selection.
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
- Goal and loader geometry is a nominal simplified primitive model; the chassis is an approximate wireframe, not a CAD import. No observed moving scoring elements are inferred.
- The current firmware logs MCL mean/covariance and decisions, not individual particle positions. A true particle cloud, full intended route geometry, lookahead points, contact state, lift geometry or actual scoring events require appropriate recorded data. PATH_TICK is a measured trajectory, not the planned route.
- Untimed records are visible as metadata, not placed at fabricated timestamps. Only t_ms establishes the playback time axis. Rows and channels from unknown kinds are retained automatically.
- This is an initial implementation, source-reviewed but not compiled or GUI-tested in the authoring environment. Run cargo check and use a known real run to verify coordinate orientation, sensor mounts, rendering, decoding and performance before relying on it for tuning.
