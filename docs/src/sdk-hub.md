# Ozton Hub

**Ozton Hub** is the native desktop engineering workspace for Ozton robots (`eframe` + `wgpu`), living in `hub/ozton-hub`. Its headless counterpart, **`ozton-cli`**, lives in `hub/ozton-cli` and provides the CLI, JSON-line server (`serve`), live IPC, and stdio MCP server (`mcp`).

For the mobile companion app see [Ozton Hub (iOS)](sdk-ios.md). For CAD-backed physics simulation see [3D simulator and Onshape](sdk-sim.md). For visual tokens and accents see [Design system (v2.1)](design-system.md).

## Launching the GUI

Run Hub from a Git checkout on a Linux or macOS computer with Nix and flakes enabled.

```sh
git clone https://github.com/gmhs-robotics/ozton.git
cd ozton
nix run .#hub
```

The flake builds and launches Hub from that checkout. Use a tested Git commit when you want a repeatable setup. To try a newer build, update the checkout and run the same command. If you also build the iPhone app from source, use the same commit for both apps.

On NixOS, add Ozton as a flake input and install the package in your host configuration. The package provides the app-menu entry and `ozton-cli`.

```nix
{ inputs, pkgs, ... }:
{
  environment.systemPackages = [
    inputs.ozton.packages.${pkgs.stdenv.hostPlatform.system}.hub
  ];
}
```

The system rebuild compiles the revision in your system's `flake.lock`. Opening **Ozton Hub** from the app menu starts the built application directly. Hub uses the desktop's display scale by default. Use **Settings → Reset scale** to restore it after making an adjustment. To update a source-based installation, run `nix flake update ozton` in the system flake directory and rebuild.

To run Cargo directly inside the Nix Hub shell:

```sh
nix develop .#hub -c cargo run --release --manifest-path hub/Cargo.toml -p ozton-hub
```

## Workspaces

Open a robot project to access all workspaces. The command bar keeps Field, Robot, Recordings, and Diagnostics together. On narrow windows, use the workspace picker and **More**. Toggle the terminal with `Ctrl+\``.

| Tab | What it does |
| --- | --- |
| **Robot** | Robot-only 3D preview paired with the `robot.yaml` editor. Use **Field** to show the event field around the robot. Add and configure Ozton devices (`Motor`, `Rotation`, `Inertial`, `Distance`, `Radio`) through a 3-step flow: pick device type → pick smart port (1–21) → set name, direction, gear cartridge, and optional surveyed mount. |
| **Field** | Start USB, replay, simulation, and phone camera sessions from **+ Source**. Switch between sessions with the session picker and use **Layout** to tile them. |
| **Recordings** | Project run library for browsing, filtering, importing, opening, and deleting individual logs. Active captures are protected. |
| **Diagnostics** | Event timeline, range/localization status counters, per-stage `PROFILE` timing summaries, and multi-run comparisons. Click any event timestamp to jump directly to that instant in the **Field** view. |
| **Tuning** | Under **More**, fit drivetrain geometry, response models, and coast-stopping parameters from logged trials. |
| **Firmware** | Configure the firmware profile (`Enable logging`, `Use project Nix shell`), manage staged builds in `.ozton/builds`, upload to slots `1`–`8`, and start or stop slots. |
| **Settings** | Under **More**, change the theme, accent color, or UI scale and find the `ozton-cli mcp` command. |

## Field sessions

Open **Field** from the launcher to use USB or replay without a project. Choose **+ Source → Replay recording…** to select one or more binary `.log` files. Open a project to record a phone camera or run a simulation. From a terminal, pass the recording paths to `nix run .#hub -- /path/to/first.log /path/to/second.log`.

Each session has its own camera, playback cursor, and source connection. Use **Layout** to select a tiled view and choose which sessions to show. Click a tile or use the session picker to change focus. The inspector, timeline, and simulator keyboard and controller input follow the active session. **View** and **Overlays** change its field view. **Graphs** expands the timeline to show its pinned series.

Inactive sessions continue to capture or play. USB captures use one port per session. Project settings are shared, and applying physics parameters from the robot editor affects all running simulations for the project. Switching projects closes the previous project's telemetry sessions and keeps companion cameras.

## Robot setup

Open an Ozton robot project, then select **Robot**. **Hardware** writes the project's `robot.yaml`. Select a distance sensor or another port in the 3D preview to edit the V5 smart port, mount, and device settings. Application Rust code owns routines and mechanism behavior. Hub's simulator runs authored firmware and Field reviews captured behavior.

- **Model & field → Replay joints** binds recorded signals to moving geometry. With a simulation assembly imported, select the Onshape occurrence for each mechanism so the bindings follow subsequent CAD imports. To supply a separate visual model, use **Import GLB…**, then align it to the tracking origin in **Model alignment**.
- **AprilTag** records the physical tag ID, printed black-square size, and surveyed tag center and heading in robot coordinates. Enter the measured mount on the iPhone to scan that tag. Use IDs 200–255 from tag36h11. See [Local robot tag setup](sdk-ios.md#local-robot-tag-setup).
- **Simulation** imports an Onshape assembly from JSON or the Onshape API. Open **CAD device bindings** to review the imported matches and bind each CAD component to its device in **Hardware**. Choose **Save sim_robot.json** to save the bindings. New simulations use current port numbers, cartridge selection, and reversal from `robot.yaml`. For a chassis-mounted distance sensor, a surveyed mount supplies the position and yaw in the chassis frame. Sensors attached to moving bodies follow their CAD mounts. Check assembly joints, gear mates, mount geometry, mass and friction before running a simulation. A display GLB supplies visual geometry. Use an assembly spec to simulate physical joints and actuators.

## Pair an iPhone

Start Hub on a computer the iPhone can reach over a private network. The same pairing steps work over Wi-Fi and a USB network connection. The computer's operating system handles the network interface and any inbound firewall rules.

- **Wi-Fi.** Connect the iPhone and computer to the same private network and, if prompted, allow Local Network access on the iPhone. Allow inbound TCP port `8710` on the computer's private interface if its firewall blocks it.
- **USB.** Enable **Settings → Personal Hotspot → Allow Others to Join** on the iPhone, connect a data-capable cable, unlock the phone and accept **Trust** if prompted. Wait for the computer to show a network interface with an IPv4 address. If the phone appears only as a photo device, reconnect the cable with Personal Hotspot open and the iPhone unlocked. USB tethering requires OS support and an iPhone plan that supports Personal Hotspot. [Apple USB Personal Hotspot setup](https://support.apple.com/en-us/111785#usb)

Once your connection is ready:

1. Open the project and go to **Field → + Source → Phone camera**.
2. Open **Choose network interface** and select the interface the iPhone can reach. For USB, select the tether interface. It appears as **iPhone USB tether** when the NixOS module names it `oztoniphone`. The picker fills in the address and default port `8710`. You can also enter an address and port directly. **This computer only** is for local testing.
3. Choose **Start private listener**, then **Show pairing QR**. On the iPhone, open Ozton Hub, select **Hub → Scan pairing QR**, and point the camera at the code. The phone connects as soon as it reads the code.
4. Open **Tools → Field scan** on the iPhone, point the camera at the VEX GPS wall strips, and tap **Share live pose**. If AprilTag scanning is enabled and a local tag mount is configured, exposures with a valid GPS pose and matching robot tag also include a robot pose. The camera session appears in Hub after the first observation. **Review capture** opens the project's recording.

For a phone without camera access, use **Manual pairing** on both devices. The QR and manual details cover the same connection. Direct Wi-Fi and USB use pinned HTTPS. A verified private Tailscale address uses the encrypted tunnel. Keep the QR private because it grants access for the lifetime of the listener.

If pairing times out, check reachability, the listener address, and whether the firewall allows the selected port on the chosen interface. Scan the current QR after restarting the desktop listener or fully quitting the iPhone app. The iPhone keeps the pairing token in memory.

The phone computes both poses on-device and publishes observations by default. Its Field session follows the phone's calibrated viewpoint when a fresh fix is available. Drag, pan or zoom to take manual control. **Reset view** resumes phone follow from a manual view, and pressing it while following restores the oblique field overview. In USB, simulation and replay panes, **Reset view** restores that same viewing angle. Use **Show video** to display the optional preview alongside the field. The [recording guide](recording.md) lists the streams each source supplies and where Hub stores diagnostics.

### Optional NixOS companion module

Use the module to configure USB pairing and interface-specific firewall access on NixOS. It enables `usbmuxd`, provides `idevicepair`, names one `ipheth` tether `oztoniphone`, and opens the selected port on that interface. Include your private Wi-Fi interface for Wi-Fi pairing. You can install Hub and enable this module from the same Ozton flake input.

In your **NixOS system flake**, add an Ozton input and include `inputs.ozton.nixosModules.iphoneCompanion` in the host's `modules` list. The system's `flake.lock` pins the module to a Git revision. To use the same checkout you run Hub from, point the input at it. Use an absolute path on the computer that evaluates the system flake and commit any changes you want the input to use.

```nix
inputs.ozton.url = "git+file:///absolute/path/to/ozton";
```

For a system config shared across computers, use a Git remote as the input, such as `github:gmhs-robotics/ozton/main` once that branch contains the module. Each computer can then resolve the locked commit without a shared checkout path.

In the host configuration, enable the module and replace the example interface with the name shown by `ip -brief address`. Omit `interfaces` for USB only.

```nix
services.ozton-iphone-companion = {
  enable = true;
  interfaces = [ "wlan0" ];
  port = 8710;
};
```

Apply the configuration with your usual `nixos-rebuild` workflow. Use the same port in Hub and the module. To update the module, run `nix flake update ozton` from your system flake directory, then rebuild to activate it. [Nix flake updates](https://nix.dev/manual/nix/2.32/command-ref/new-cli/nix3-flake-update)

If the computer already manages tether interface names, set `manageUsbTether = false;` and add the existing tether interface to `interfaces`. For Wi-Fi only, you can skip the module and allow the companion port on the private interface in the system firewall. [NixOS interface-specific firewall rules](https://wiki.nixos.org/wiki/Firewall#Interface_specific_rules)

## Keyboard shortcuts

| Shortcut | Action |
| --- | --- |
| `Ctrl+K` / `Ctrl+P` / `F1` | Open quick actions palette |
| `Ctrl+\`` | Toggle global Terminal / Output panel |
| `Ctrl+O` | Open one or more `.log` recordings |
| `Ctrl+S` | Save project changes |
| `Ctrl+Shift+B` | Build and stage firmware |
| `Ctrl+Shift+U` | Build and upload from the Firmware workspace |
| `Ctrl+Shift+R` | Build, upload, and run on the Brain from the Firmware workspace |
| `F5` | Play/open recording |

## Headless CLI and MCP

The NixOS package puts `ozton-cli` on your `PATH`. For a source checkout, build it in the Hub shell and use `./hub/target/release/ozton-cli`:

```sh
nix develop .#hub -c cargo build --release --manifest-path hub/Cargo.toml -p ozton-cli
```

Common commands (JSON stdout with `schema_version: 1`):

```sh
ozton-cli capabilities
ozton-cli inspect /path/to/1.log
ozton-cli channels /path/to/1.log 0
ozton-cli events /path/to/1.log 0 0 200
ozton-cli export /path/to/1.log jsonl > telemetry.jsonl
ozton-cli builds /path/to/my-robot
```

To expose the read, analysis, and calibration tools over stdio MCP, point your client at the absolute `ozton-cli` binary path with args `["mcp"]`.

Run the checked-in Clawbot assembly and its authored firmware from the Ozton checkout:

```sh
nix develop .#hub -c ./hub/target/release/ozton-cli sim-run \
  examples/clawbot-v5 "Clawbot Demo" empty 8 321
```

Open the returned `log_path` with **Field → + Source → Replay recording…**. Expand the joint inspector to see mechanism motion, or pass the same path to `channels` to check actual sample rates. The MCP equivalent is `sim_run`.

To check robot localization against the phone, open both recordings with **Field → + Source → Replay recording…**, then choose **Layout → Compare poses**. Select **Robot** on the left and the camera's robot tag on the right. The comparison window stays open while you switch sessions and scrub. Pause each replay at the same observed event, such as the robot crossing a marked line, then select **Use cursor** on its side. Choose **Two events** and mark a second common event to account for clock drift across a longer run. To compare firmware estimates and ground truth from one simulator recording, select **Robot** and **Simulation** from that recording and choose **Shared clock**.

Select **Compare** to see matched sample counts and position and heading differences. Under **Inspect maximum**, select either recording's time to pause it at the largest difference. Hub labels interpolated right-side matches and poses explicitly marked untrusted. Check coverage and use the same surveyed field coordinates before interpreting the differences. The maximum interpolation gap bounds the full span between right-side samples used for interpolation.

For the CLI, pass the elapsed seconds of corresponding events in each recording.

```sh
cargo run --manifest-path hub/Cargo.toml -p ozton-cli -- \
  compare-poses robot.log 0 robot camera.log 0 camera 0.2 1.1 0.5 9.2 8.6
```

The MCP tools `channels`, `compare_poses`, and `fuse_poses` work with the same binary files. To compare a simulator run that includes firmware localization, pass the same log path on both sides, use `robot` and `simulation` as the sources, and leave the event times blank. Compare independent estimates before fusing them. In CLI and MCP, `residuals.peaks` gives the first occurrence of each maximum, the elapsed time in each session, whether the right pose was interpolated, and flags for explicitly untrusted poses. Peaks are null when no samples match. `fuse_poses` is offline analysis using diagonal covariance intersection. Supply left and right marginal variances in m², m² and rad² that include calibration, timing, and interpolation uncertainty, a left weight strictly between 0 and 1, and a page offset and limit. It rejects explicit untrusted samples and ambiguous antipodal headings. Camera geometry quality is available for filtering and has no variance units. Inspect known reference points and shared events to distinguish time, field calibration, and actual localization error.

Set `out_log` in MCP or append `--out-log /path/to/fused.log` to `fuse-poses` to save the full fused trajectory. Use a new filename in the project's `runs/` directory to make it easy to find in Hub. Open it in **Field → + Source → Replay recording…**, or pass it to `compare_poses` with source `fusion`. The saved file preserves the left stream's packet clock and records both input selectors and the timing and variance assumptions. Use the independent observations to evaluate localization error before interpreting the fused trajectory.
