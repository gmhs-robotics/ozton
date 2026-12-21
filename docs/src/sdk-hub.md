# Ozton Hub

**Ozton Hub** is the native desktop engineering workspace for Ozton robots (`eframe` + `wgpu`), living in `hub/ozton-hub`. Its headless counterpart, **`ozton-cli`**, lives in `hub/ozton-cli` and provides the CLI, JSON-line server (`serve`), live IPC, and stdio MCP server (`mcp`).

For the mobile companion app see [Ozton Hub (iOS)](sdk-ios.md). For CAD-backed physics simulation see [3D simulator and Onshape](sdk-sim.md). For visual tokens and accents see [Design system (v2.1)](design-system.md).

## Launching the GUI

From the Ozton checkout:

```sh
nix run .#hub
```

Or run directly inside the Nix hub shell:

```sh
nix develop .#hub -c cargo run --release --manifest-path hub/Cargo.toml -p ozton-hub
```

## Workspaces

Once you open a robot project folder, Ozton Hub gives you seven focused tabs plus a global resizable terminal panel (`Ctrl+\``):

| Tab | What it does |
| --- | --- |
| **Robot** | Robot-only 3D preview paired with the `robot.yaml` editor. Use **Field** to show the event field around the robot. Add and configure Ozton devices (`Motor`, `Rotation`, `Inertial`, `Distance`, `Radio`) through a 3-step flow: pick device type → pick smart port (1–21) → set name, direction, gear cartridge, and optional surveyed mount. |
| **Field** | Open USB, replay, simulation, and companion camera sessions from the Sessions list. Tile any combination and use the focused session’s timeline and properties. USB, simulation, and recordings use one field renderer. |
| **Recordings** | Project run library for browsing, filtering, importing, opening, and deleting individual logs. Active captures are protected. |
| **Diagnostics** | Event timeline, range/localization status counters, per-stage `PROFILE` timing summaries, and multi-run comparisons. Click any event timestamp to jump directly to that instant in the **Field** view. |
| **Tuning** | Fit drivetrain geometry, response models, and coast-stopping parameters from logged trials. |
| **Deploy** | Configure the firmware profile (`Enable logging`, `Use project Nix shell`), build and stage releases, inspect/delete/clean staged builds in `.ozton/builds`, upload to slots `1`–`8`, and start or stop slots. |
| **Settings** | Theme (light/dark), accent color, UI scale, and the `ozton-cli mcp` command for coding agents. |

## Field sessions

Open **Field sessions** from the launcher to use USB, replay, or camera sources without a project. In the **Sessions** list, use **Add → Replay** to select one or more binary `.log` files. Open a project with a simulator configuration to use **Add → Simulation**. From a terminal, pass the recording paths to `nix run .#hub -- /path/to/first.log /path/to/second.log`.

Each session has its own camera, playback cursor, and source connection. Turn on **Tile** to see the selected session and all sessions pinned from their row menus. Click a tile or a row to select it. The **Properties** and **Timeline** areas and simulator keyboard/controller input follow the selection. Use **View** and **Overlays** to change the focused field view, and **Panels** to hide the sidebar or timeline. **Graphs** expands the timeline to show the selected session’s pinned series.

Inactive sessions continue to capture or play. USB captures use one port per session. Project settings are shared, and applying physics parameters from the robot editor affects all running simulations for the project. Switching projects closes the previous project's telemetry sessions and keeps companion cameras.

## Private iPhone connection (Ozton Hub iOS)

1. In the **Field** workspace, open **Companion** in the **Sessions** list. Use `127.0.0.1:8710` for a local smoke test. For an iPhone, put both devices on the same private Tailscale network and use the Hub computer's IPv4 address from `tailscale ip -4` with a port such as `8710`.
2. Choose **Start private listener**. Copy the Hub URL and pairing token into the companion. The token changes every time the listener starts. Keep it private.
3. Verify the connection in the companion and tap **Start Publishing**. Grant camera access when prompted and hold the iPhone upright in portrait. Turn on **Publish Camera Pose** to share eligible fixes with the Hub. Open the publisher from the Hub's **Companion** menu and tile its camera tab beside a robot session. To try the camera before pairing, tap **Start Camera Preview**. The preview outlines the stock VEX GPS wall strips (and any separate robot AprilTags) detected in each displayed frame. The companion can also inspect a photo locally.
4. Stop the listener from the same menu when finished.

**Compare field** starts enabled in the camera tab. The phone uses the per-frame lens intrinsics supplied by iOS, so there is no manual lens calibration step. With **Publish Camera Pose** on and a valid fix from stock GPS strips on two walls, the Hub aligns the CAD view to the matching JPEG and field map revision. Pan, orbit, or zoom the CAD view to take manual control, then use **Reset view** to resume following the camera. When fix is lost and fresh JPEGs are arriving without a pose, the camera tab displays **No fix for current frame**, then resumes following cleanly when walls reenter view. The synthetic GPS sequence fixtures and local test procedure are in `hub/ozton-hub/companion/verification.md`.

The Hub's **USB** source reads VEX V5 robot telemetry. The iPhone publishes over the private network. Its optical GPS wall strip detections locate the camera for read-only comparison across all four walls. The Hub uses the selected robot session's telemetry for robot pose. Separate robot AprilTags (IDs 200–255) can be detected on the phone without affecting field camera pose; a locked stationary tripod camera can optionally publish `robot_reference` observations paired with its matching JPEG. See [Ozton Hub (iOS)](sdk-ios.md) and `ios/README.md` for Xcode setup and simulator tests.

## Keyboard shortcuts

| Shortcut | Action |
| --- | --- |
| `Ctrl+K` / `Ctrl+P` / `F1` | Open quick actions palette |
| `Ctrl+\`` | Toggle global Terminal / Output panel |
| `Ctrl+O` | Open one or more `.log` recordings |
| `Ctrl+S` | Save project changes |
| `Ctrl+Shift+B` | Build and stage firmware |
| `Ctrl+Shift+U` | Build and upload firmware |
| `Ctrl+Shift+R` | Build, upload, and run on the Brain |
| `F5` | Play/open recording |

## Headless CLI and MCP

Build `ozton-cli` once for fast scripting or agent workflows:

```sh
nix develop .#hub -c cargo build --release --manifest-path hub/Cargo.toml -p ozton-cli
```

Common commands (JSON stdout with `schema_version: 1`):

```sh
./hub/target/release/ozton-cli capabilities
./hub/target/release/ozton-cli inspect /path/to/1.log
./hub/target/release/ozton-cli channels /path/to/1.log 0
./hub/target/release/ozton-cli events /path/to/1.log 0 0 200
./hub/target/release/ozton-cli export /path/to/1.log jsonl > telemetry.jsonl
./hub/target/release/ozton-cli builds /path/to/my-robot
```

To expose the read, analysis, and calibration tools over stdio MCP, point your client at the absolute `ozton-cli` binary path with args `["mcp"]`.
