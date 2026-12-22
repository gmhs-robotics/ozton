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

## Set up a new CAD model

For **Fetch from Onshape**, store your Onshape API key pair in `~/.config/ozton/onshape.json` (or `$XDG_CONFIG_HOME/ozton/onshape.json`). The JSON object has two string fields, `access_key` and `secret_key`. Use file permissions `0600` on Linux and macOS. Hub and the CLI read this file automatically for `cad.onshape.com`. You can override it by setting both `ONSHAPE_ACCESS_KEY` and `ONSHAPE_SECRET_KEY` in the process environment. A custom `ONSHAPE_BASE_URL` requires the environment pair.

1. Open the robot project folder in Hub. Export the GLB and the assembly JSON from the same Onshape revision, keeping separate model nodes for moving assemblies. Under **Robot → Simulation**, choose **Import assembly & GLB…** and select both files, or fetch the assembly and model from Onshape. Hub stores the model under the project’s `cad/` directory and links to it from `sim_robot.json`. Keep both when moving the project. Use **Import assembly JSON…** when you only have a snapshot and want physics with estimated geometry.
2. Review the importer’s bodies, joints, transmissions, and warnings. Under **CAD device bindings**, link each recognized component to its device in `robot.yaml` and save `sim_robot.json`. Edit the wiring and surveyed mounts in **Hardware**. Align the CAD chassis frame to the surveyed chassis frame so distance mounts use the correct axes.
3. Use **Field → Sessions → Add → Simulation** to run the project firmware. Hub, CLI, and MCP check the current source and hardware with Cargo before starting each run. The host build uses Cargo 1.97 or newer and the project's pinned nightly toolchain. It reuses host build artifacts in `.ozton/sim-target` and resolves the SDK patch in a separate lockfile. If your project has multiple binaries, set `package.default-run` in `Cargo.toml`.
4. For firmware recordings, open **Model & field → Replay joints** and bind each recorded joint name to its moving Onshape occurrence. Hub uses the current simulation model whenever the project has no separate visual model. Enter the joint position in the imported geometry and set its positive travel axis, then save the project settings. Override records `lift` in metres and `pivot` in radians, both relative to their startup references. After reimporting an assembly, review the axes and hinge origins if the geometry moved and reselect any occurrences that Onshape replaced. Open a recording in **Field** and scrub through a lift or pivot move to check direction and travel.

The headless equivalent for a local assembly is `sim-import-onshape assembly.json /path/to/project/sim_robot.json --glb assembly.glb`. Use `source`, `out_spec_json`, and `glb` with the MCP tool `sim_import_onshape`. The importer reads `robot.yaml` beside the output. Use `sim-run` or `sim_run` in MCP to run the firmware and record a session under `runs/`.

Reimport into the same `sim_robot.json` to carry forward saved device bindings. Hub, CLI, and MCP match the assembly's Onshape document and element IDs and each component's instance path, so renaming parts or moving ports in `robot.yaml` preserves the mapping. Review the import warnings and bind any replaced components or renamed hardware keys in **CAD device bindings**.

When fetching an editable Onshape workspace, Ozton uses the assembly's document microversion to fetch mass properties and the GLB from the same revision. The saved simulator specification identifies that revision. Fetch the workspace URL again to import newer CAD. If Onshape cannot supply mass properties, the import report flags the estimates for review.

## Limitations

Simulated physics, friction, motor response, and game-piece contacts help catch logic, geometry, and control-law bugs early, but they do not replace calibration or validation on a physical robot.
