# 3D simulator and Onshape

Ozton includes a CAD-driven 3D simulator built with Rapier 3D so you can test real VEX V5 firmware logic against a physics world before touching the robot.

## Crates

| Crate | Purpose |
| --- | --- |
| `hub/ozton-sim-core` | Rapier 3D physics world, mechanical joints/constraints, motor & pneumatic models, sensors, contacts, and game-piece/field layouts. |
| `hub/ozton-sim-onshape` | Onshape REST/JSON assembly importer, VEX part recognizer, mass/inertia extraction, and placeholder templates. |
| `hub/ozton-sim-opt` | Real-log physics calibration, Rayon batch runner, and unified recording codec. |
| `hub/ozton-sim` (`vex-sdk-mock`) | Host C ABI bridge implementing VEX V5 SDK calls (motors, sensors, Brain screen, and USB serial IPC) so robot code runs unmodified on Linux/macOS. |

## Clawbot example

The repository ships a complete CAD-driven V5 Clawbot simulation under `examples/clawbot-v5/`:

- `Cargo.toml` — depends on `../../robot/ozton` and `vexide = "=0.9.0-beta.1"`.
- `clawbot_onshape.json` — Onshape assembly definition.
- `sim_robot.json` — derived footprint, mass, center of mass, and inertia tensors.
- `src/main.rs` — robot firmware entrypoint running in the simulator.

Enter the simulator shell and build/run headless CLI tooling:

```sh
nix develop .#sim
nix run .#sim-cli -- capabilities
```

Or launch **Ozton Hub** (`nix run .#hub`), open a project with a simulation configuration, and choose **Field → Sessions → Add → Simulation**. Simulated sessions use the exact same 3D field renderer, timeline, telemetry stream, and binary `.log` format as real USB and replay sessions.

For your own robot, save its surveyed hardware in `robot.yaml` and import the Onshape assembly. The headless `sim-import-onshape SOURCE /path/to/project/sim_robot.json` command reads `robot.yaml` next to that output. Review the bindings in **Robot setup → Simulation → CAD device bindings**. A saved binding maps the CAD component to its device key in `robot.yaml`. The desktop simulator, CLI, and MCP read current hardware settings on each run. If you rename or remove a device, update its binding before starting the simulation. Keep the CAD chassis frame aligned with the surveyed chassis frame when using a distance sensor mount from `robot.yaml`.

## Limitations

Simulated physics, friction, motor response, and game-piece contacts help catch logic, geometry, and control-law bugs early, but they do not replace calibration or validation on a physical robot.
