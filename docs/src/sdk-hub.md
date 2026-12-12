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
| **Robot** | Interactive 3D chassis preview paired with the `robot.yaml` editor. Add and configure Ozton devices (`Motor`, `Rotation`, `Inertial`, `Distance`, `Radio`) through a 3-step flow: pick device type → pick smart port (1–21) → set name, direction, gear cartridge, and optional surveyed mount. |
| **Field** | Unified 3D field viewer with a **Live USB / Recording** source switch. Use **Live USB** to connect to a V5 Brain or paired controller and auto-save incoming telemetry into `runs/`. Switch to **Recording** to scrub, replay, and inspect any `.log` file with the exact same renderer, toolbar, inspector, and timeline. |
| **Recordings** | Project run library for browsing, filtering, importing, opening, deleting individual logs, or cleaning all project logs (active USB captures are protected). |
| **Diagnostics** | Event timeline, range/localization status counters, per-stage `PROFILE` timing summaries, and multi-run comparisons. Click any event timestamp to jump directly to that instant in the **Field** view. |
| **Tuning** | Fit drivetrain geometry, response models, and coast-stopping parameters from logged trials. |
| **Deploy** | Configure the firmware profile (`Enable logging`, `Use project Nix shell`), build and stage releases, inspect/delete/clean staged builds in `.ozton/builds`, upload to slots `1`–`8`, and start or stop slots. |
| **Settings** | Theme (light/dark), accent color, UI scale, and the `ozton-hub mcp` command for coding agents. |

## Keyboard shortcuts

| Shortcut | Action |
| --- | --- |
| `Ctrl+K` / `Ctrl+P` / `F1` | Open quick actions palette |
| `Ctrl+\`` | Toggle global Terminal / Output panel |
| `Ctrl+O` | Open a `.log` recording |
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

To expose the read, analysis, calibration, and path-inspection tools over stdio MCP, point your client at the absolute `ozton-cli` binary path with args `["mcp"]`.
