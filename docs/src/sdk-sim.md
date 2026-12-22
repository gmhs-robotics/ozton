# 3D simulator and Onshape

Ozton includes a CAD-driven 3D simulator built with Rapier 3D so you can test real VEX V5 firmware logic against explicit Onshape mates, gear relations, and anisotropic omniwheel roller friction before touching the robot.

## Crates

| Crate | Purpose |
| --- | --- |
| `hub/ozton-sim-core` | Canonical `cad/robot.ozcad/` bundle loader/compiler, Rapier 3D physics world, explicit revolute joints & gear relations, V5 11W/5.5W motor & realistic 4S LiFePO4 battery models, anisotropic omniwheel roller contacts, sensors, and game-piece/field layouts. |
| `hub/ozton-sim-onshape` | Onshape-URL-only REST importer (`bundle.json`, `meshes.glb`, `constraints.json`, `overrides.json`), explicit mate & gear-relation extractor, direct motor-to-revolute auto-detection, and VEX part recognizer. |
| `hub/ozton-sim-opt` | Real-log physics calibration, Rayon batch runner, and unified recording codec. |
| `hub/ozton-sim` (`vex-sdk-mock`) | Host C ABI bridge implementing VEX V5 SDK calls (motors, sensors, battery, Brain screen, and USB serial IPC) so robot code runs unmodified on Linux/macOS. |

## Standalone 28002A drivetrain example

The repository ships a standalone CAD-driven drivetrain simulation under `examples/drivetrain-28002a/`:

- `Cargo.toml` — depends on `../../robot/ozton` and `vexide = "=0.9.0-beta.1"`.
- `robot.yaml` — V5 Smart Port wiring (`6` drive motors + IMU) and drivetrain extents relative to the drivetrain origin.
- `cad/robot.ozcad/` — canonical Onshape CAD bundle storing both meshes (`meshes.glb`) and explicit constraints (`constraints.json`) relative to the Onshape origin `(0, 0, 0)`, plus persisted user overrides (`overrides.json` with mock Brain + Battery and Brain port bindings).
- `src/main.rs` — standalone autonomous & driver-control firmware verifying straight drive, reverse, and differential turning on omniwheels.

Enter the simulator shell and build/run headless CLI tooling:

```sh
nix develop .#sim
nix run .#sim-cli -- capabilities
```

Or launch **Ozton Hub** (`nix run .#hub`), open a project with an imported Onshape bundle, and choose **Field → Sessions → Add → Simulation**. Simulated sessions use the exact same 3D field renderer, timeline, telemetry stream, and binary `.log` format as real USB and replay sessions.

## Set up a new Onshape CAD model

1. Save your Onshape API keys to `~/.config/ozton/onshape.json` (or set `ONSHAPE_ACCESS_KEY` and `ONSHAPE_SECRET_KEY`).
2. Open the robot project folder in Hub, go to **Robot → Simulation**, paste the Onshape assembly URL (`https://cad.onshape.com/documents/<did>/{w|v|m}/<id>/e/<eid>`), and click **Fetch from Onshape**. Hub fetches the assembly definition, element metadata, mass properties, and binary GLB from the same pinned microversion and writes `cad/robot.ozcad/`.
3. Inspect and override any imported settings in **Robot → Simulation**:
   - **V5 Brain & Battery (Required)**: Every simulated robot requires a V5 Brain and a V5 Battery. When the CAD assembly does not yet include them, enable **Mock V5 Brain** and **Mock V5 Battery** and configure the realistic battery model (`initial_soc`, capacity, resistance, cutoff).
   - **Brain Port Wiring (`robot.yaml`)**: Wires are never modeled in CAD — bind each CAD motor or sensor to its V5 Smart Port in `robot.yaml`.
   - **Coordinate Origins**: The Onshape assembly origin `(0, 0, 0)` is strictly a CAD reference frame; inspect or override the separate **Drivetrain Origin** used for Ozton localization and kinematics.
   - **Motor → Revolute Mate Assignments**: Auto-detection only assigns a motor when a part is directly mated to it with an explicit Onshape `REVOLUTE` mate. Override any motor's assigned revolute mate, cartridge, or direction here.
   - **Explicit Gear Relations & Wheel Friction**: Inspect or override imported Onshape `GEAR` relations and per-wheel `Omni` / `Traction` roller friction coefficients.
4. Click **Save Overrides** to persist `cad/robot.ozcad/overrides.json` without modifying the immutable CAD meshes or constraints. Re-importing a newer Onshape URL preserves valid overrides automatically.
5. Use **Field → Sessions → Add → Simulation** (or `ozton-cli sim-run`) to run the project firmware. Motors spin their assigned revolute joints, propagate torque through explicit gear relations, turn the wheels, and propel the robot purely through wheel-to-ground friction.

The headless equivalent is `ozton-cli sim-import-onshape <ONSHAPE_URL> <PROJECT_DIR>` (or MCP tool `sim_import_onshape`). Use `sim-run` or `sim_run` in MCP to run firmware and record a session under `runs/`.

## Limitations

Simulated physics, omniwheel roller friction, battery sag, and motor response help catch logic, geometry, and control-law bugs early, but they do not replace calibration or validation on a physical robot.
