# 3D simulator and Onshape

Ozton includes a CAD-driven 3D simulator built with Rapier 3D so you can test real VEX V5 firmware logic against explicit Onshape mates, gear relations, and anisotropic omniwheel roller friction before touching the robot.

## Crates

| Crate | Purpose |
| --- | --- |
| `hub/ozton-sim-core` | Canonical `cad/robot.ozcad/` bundle loader/compiler, Rapier 3D physics world, explicit revolute joints & gear relations, V5 11W/5.5W motor & realistic 4S LiFePO4 battery models, anisotropic omniwheel roller contacts, sensors, and game-piece/field layouts. |
| `hub/ozton-sim-onshape` | Onshape-URL-only REST importer (`bundle.json`, `meshes.glb`, `constraints.json`, `overrides.json`), explicit mate & gear-relation extractor, direct motor-to-revolute auto-detection, and VEX part recognizer. |
| `hub/ozton-sim-opt` | Real-log physics calibration, Rayon batch runner, and unified recording codec. |
| `hub/ozton-sim` (`vex-sdk-mock`) | Host C ABI bridge implementing VEX V5 SDK calls (motors, sensors, battery, Brain screen, and USB serial IPC) so robot code runs unmodified on compatible desktop builds. |
| `robot/v5-sim` | Optional observations for Rust V5 projects, re-exported as `ozton::sim`. |

See [Robot components and simulation accuracy](sim-components.md) for CAD bindings, non-Ozton projects, physical goals and real-world validation.

## Standalone 28002A drivetrain example

The repository ships a standalone CAD-driven drivetrain simulation under `examples/drivetrain-28002a/`:

- `Cargo.toml` — depends on `../../robot/ozton` and `vexide = "=0.9.0-beta.1"`.
- `robot.yaml` — V5 Smart Port wiring (`6` drive motors + IMU) and drivetrain extents relative to the drivetrain origin.
- `cad/robot.ozcad/` — canonical Onshape CAD bundle storing both meshes (`meshes.glb`) and explicit constraints (`constraints.json`) relative to the Onshape origin `(0, 0, 0)`, plus persisted user overrides (`overrides.json` with added Brain and Battery devices and Brain port bindings).
- `src/main.rs` — standalone autonomous & driver-control firmware verifying straight drive, reverse, and differential turning on omniwheels.

Enter the simulator shell and build/run headless CLI tooling:

```sh
nix develop .#sim
nix run .#sim-cli -- capabilities
```

Or launch **Ozton Hub** (`nix run .#hub`), open a project with an imported Onshape bundle, and choose **Field → + Source → Simulation**. Simulated sessions use the exact same 3D field renderer, timeline, telemetry stream, and binary `.log` format as real USB and replay sessions.

## Driver practice

1. Open `examples/drivetrain-28002a/Cargo.toml` in Hub. The CAD bundle is included. Choose **Field → + Source → Simulation** and **Empty 12x12** for an open practice floor.
2. Under **Start**, pick a route preset, West, Center or East. You can also enter X right and Y forward in metres from field centre, with heading in degrees. Zero faces forward and positive turns left. This moves the physical robot. Firmware registers its own estimate, so use Center for the example to start with both robots aligned.
3. Choose **Driver Control → Run Driver**. Keep Hub focused. Use **W/S** for forward and reverse and **←/→** to steer. With a gamepad, push the left stick forward and turn with the right stick.
4. For a V5 controller, connect a USB data cable. For Steam Deck, launch Hub through Steam with the **Gamepad** layout in Steam Input. Check the device selector below the motors. On Linux the active user needs read access to the controller's input event device. If auto-selection misses it, pick the device explicitly. You can switch back to **Keyboard / virtual** at any time.
5. Under **View**, try **Red driver · west**, **Blue driver · east**, **Red driver · south** or **Blue driver · north**. These practice viewpoints place the eyes 1.6 m high, 2.35 m from field centre.

Choose **Event → Timers** for a sequence. The defaults give you 3 s disabled, 15 s autonomous, 3 s disabled and 105 s driver control, then leave the field disabled. Enter zero to skip a phase. The countdown uses simulated time. Switching manually to **Disabled**, **Autonomous** or **Driver Control** ends the sequence.

### Read the field and inspector

- **Cyan** tracks simulated ground truth. The solid CAD robot follows this pose. **Yellow** tracks the firmware estimate, shown as a translucent robot when a registered pose is available. Drift is the distance between them. The green marker shows the start.
- **White** shows intent from logged path samples (`PATH_PLAN`) and direct commands (`MOTION_TARGET`). Point commands show the requested endpoint and a reference line. Arcs and turns show the requested curve or direction. Timed motor commands and free driving have no planned path.
- **Robot power** shows charge, volts and amps. **Recharge battery** restores a depleted battery. **Cool motors** returns all motors to ambient temperature. The motor rows show port, temperature, current and speed or throttling. The model steps down to 50%, 25%, 12.5% and zero current at 55, 60, 65 and 70 °C respectively, following the [V5 thermal limits](https://www.vexforum.com/t/v5-motor-temp-in-percent/52433/4). Heating and cooling rates are estimates.
- **Simulator · Host process** reports Linux CPU (100% is one core), resident memory and simulated time per real second. These describe the desktop simulator. Hover for average physics step time.
- **Physics → Short auton** skips motor heating and battery sag/discharge. Turning these off resets heat or charge. You can independently toggle current limits, drag and stiction, sensor noise and longitudinal slip. Removing the longitudinal friction cap still allows residual slip in the contact solver. Thermal protection is independent of the normal current limit.

### Repeat a run without Hub

From the repository root, run the included six-second arcade script with seed 42.

```sh
nix develop .#hub
cargo build --release --locked --manifest-path hub/Cargo.toml -p ozton-cli
robot="$PWD/examples/drivetrain-28002a"
OZTON_SIM_MODE=driver OZTON_SIM_CONTROLLER_SCRIPT="$robot/arcade.json" \
  hub/target/release/ozton-cli sim-run "$robot" default empty 6 42
```

Omit both variables for autonomous development and allow enough time for the route to finish. The final two arguments are the duration limit in seconds and seed. Input timestamps are seconds from simulation start. The JSON result includes the recording path, true endpoint, slip and localization errors. Compare poses and events across runs. Host profiling and recording timestamps vary.

- `OZTON_SIM_MODE` accepts `auton` (default), `disabled`, `driver` or `match`. For a short match set `OZTON_SIM_TIMING='{"ready_s":1,"autonomous_s":1,"intermission_s":1,"driver_s":2}'`. Allow enough time for all phases, including 126 seconds for the default sequence.
- `OZTON_SIM_START_POSE='0.5,-0.5,1.57'` overrides the physical start in metres and **radians**.
- Set any of `OZTON_SIM_NO_THERMAL`, `OZTON_SIM_NO_BATTERY_SAG`, `OZTON_SIM_NO_WHEEL_SLIP`, `OZTON_SIM_NO_SENSOR_NOISE`, `OZTON_SIM_NO_CURRENT_LIMIT` or `OZTON_SIM_NO_DRAG` to `1` to disable that effect.

Run `cargo test --release --manifest-path hub/Cargo.toml --locked -p ozton-sim-core --lib physics::tests::tracking -- --nocapture` to repeat the tracking experiments. A geared test drivetrain drives one metre against a 4 N load using either a time measured without the load or an encoder stop. A second test compares encoder odometry with and without simulated IMU heading during a disturbed pivot. These tests characterize the simulated fixture. They do not calibrate the 28002A hardware.

## Set up a new Onshape CAD model

1. For `cad.onshape.com`, save your Onshape API keys as the `access_key` and `secret_key` strings in `~/.config/ozton/onshape.json` or `$XDG_CONFIG_HOME/ozton/onshape.json`. Use file permissions `0600` on Linux and macOS. Set both `ONSHAPE_ACCESS_KEY` and `ONSHAPE_SECRET_KEY` to override the saved keys. A custom `ONSHAPE_BASE_URL` requires both environment variables.
2. Open the robot project folder in Hub, go to **Robot → Simulation**, paste the Onshape assembly URL (`https://cad.onshape.com/documents/<did>/{w|v|m}/<id>/e/<eid>`), and click **Fetch from Onshape**. Hub fetches the assembly definition, element metadata, mass properties, and binary GLB from the same pinned microversion and writes `cad/robot.ozcad/`.
3. Inspect and override any imported settings in **Robot → Simulation**:
   - **V5 Brain & Battery (Required)**: Every simulated robot requires a V5 Brain and a V5 Battery. When the CAD assembly does not yet include them, enable **Add V5 Brain** and **Add V5 Battery** and configure the realistic battery model (`initial_soc`, capacity, resistance, cutoff).
   - **Brain Port Wiring (`robot.yaml`)**: Wires are never modeled in CAD — bind each CAD motor or sensor to its V5 Smart Port in `robot.yaml`.
   - **Coordinate Origins**: The Onshape assembly origin `(0, 0, 0)` is strictly a CAD reference frame; inspect or override the separate **Drivetrain Origin** used for Ozton localization and kinematics.
   - **Motor → Revolute Mate Assignments**: Auto-detection only assigns a motor when a part is directly mated to it with an explicit Onshape `REVOLUTE` mate. Override any motor's assigned revolute mate, cartridge, or direction here.
   - **Explicit Gear Relations & Wheel Friction**: Inspect or override imported Onshape `GEAR` relations and per-wheel `Omni` / `Traction` roller friction coefficients.
4. Click **Save Overrides** to persist `cad/robot.ozcad/overrides.json` without modifying the immutable CAD meshes or constraints. Re-importing a newer Onshape URL preserves valid overrides automatically.
5. Use **Field → + Source → Simulation** (or `ozton-cli sim-run`) to run the project firmware. Motors spin their assigned revolute joints, propagate torque through explicit gear relations, turn the wheels, and propel the robot purely through wheel-to-ground friction.

The headless equivalent is `ozton-cli sim-import-onshape <ONSHAPE_URL> <PROJECT_DIR>` (or MCP tool `sim_import_onshape`). Use `sim-run` or `sim_run` in MCP to run firmware and record a session under `runs/`.

## Limitations

Simulated physics, omniwheel roller friction, battery sag, and motor response help catch logic, geometry, and control-law bugs early, but they do not replace calibration or validation on a physical robot.
