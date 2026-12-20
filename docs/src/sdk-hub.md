# Ozton Hub

**Ozton Hub** is the native desktop engineering workspace for Ozton robots, living in `sdk/ozton-hub`. Its headless counterpart, **`ozton-cli`**, lives in `sdk/ozton-cli` and provides the CLI, JSON-line server (`serve`), live IPC, and stdio MCP server (`mcp`).

## Launching the GUI

From the Ozton checkout:

```sh
nix run .#hub
```

Or run directly inside the Nix hub shell:

```sh
nix develop .#hub -c cargo run --release --manifest-path sdk/Cargo.toml -p ozton-hub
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

## Private field companion

1. In the **Field** workspace, open **Companion** in the **Sessions** list. Use `127.0.0.1:8710` for a local smoke test. For an iPhone, put both devices on the same private Tailscale network and use the Hub computer's IPv4 address from `tailscale ip -4` with a port such as `8710`.
2. Choose **Start private listener**. Copy the Hub URL and pairing token into the companion. The token changes every time the listener starts. Keep it private.
3. Verify the connection in the companion and tap **Start Publishing**. Grant camera access when prompted and hold the iPhone upright in portrait. Turn on **Publish Camera Pose** to share eligible fixes with the Hub. Open the publisher from the Hub's **Companion** menu and tile its camera tab beside a robot session. To try the camera before pairing, tap **Start Camera Preview**. The preview outlines the GPS strips and AprilTags detected in each displayed frame. The companion can also inspect a photo locally.
4. Stop the listener from the same menu when finished.

**Compare field** starts enabled in the camera tab. The phone uses the per-frame lens intrinsics supplied by iOS, so there is no manual lens calibration step. With **Publish Camera Pose** on and a valid fix from enough mapped landmarks, the Hub aligns the CAD view to the matching JPEG and field map revision. Pan, orbit, or zoom the CAD view to take manual control, then use **Reset view** to resume following the camera. When the aligned pair expires and fresh JPEGs are arriving, the camera tab displays **No fix for current frame**. The synthetic projection fixtures and the local test procedure are in `sdk/ozton-hub/companion/verification.md`.

The Hub's **USB** source reads VEX V5 robot telemetry. The iPhone publishes over the private network. Its GPS and wall tag detections locate the camera for read-only comparison. The Hub uses the selected robot session's telemetry for robot pose. The phone can outline reserved robot tags, and CAD mount authoring and robot alignment from those tags are pending. See `sdk/ozton-field-companion-ios/README.md` for the integrated Xcode checkout and simulator setup.

### Practice field kit

Use **Companion → Save practice tag kit** or download the PDF. It contains the placement diagram, large `tag36h11` wall tags 100–107, and a 100 mm ruler. Print at **Actual size (100%)** on US Letter and verify the ruler and the 152.4 mm black squares. Mount two tags on the inside of each portable wall below its GPS strip, with their white margins intact. [Actual-size practice tag kit](assets/ozton-vex-practice-v2.pdf)

To regenerate the PDF from the same field map the Hub uses, run:

```sh
nix run .#hub -- --export-practice-kit ozton-vex-practice-v2.pdf
```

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
nix develop .#hub -c cargo build --release --manifest-path sdk/Cargo.toml -p ozton-cli
```

Common commands (JSON stdout with `schema_version: 1`):

```sh
./sdk/target/release/ozton-cli capabilities
./sdk/target/release/ozton-cli inspect /path/to/1.log
./sdk/target/release/ozton-cli channels /path/to/1.log 0
./sdk/target/release/ozton-cli events /path/to/1.log 0 0 200
./sdk/target/release/ozton-cli export /path/to/1.log jsonl > telemetry.jsonl
./sdk/target/release/ozton-cli builds /path/to/my-robot
```

To expose the read, analysis, and calibration tools over stdio MCP, point your client at the absolute `ozton-cli` binary path with args `["mcp"]`.
