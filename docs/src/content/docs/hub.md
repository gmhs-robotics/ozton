---
title: "Run Ozton Hub"
description: "Build the desktop app from the same checkout as the SDK, open a robot project and find the controls for your first run."
---

## Prepare the desktop

Install Git and [Rustup](https://rustup.rs/). Cargo uses the checkout’s `rust-toolchain.toml` to select the pinned nightly and components. Allow network access for the first toolchain and crate downloads.

| Platform | Native build tools |
| --- | --- |
| Windows x64 | Rustup with the MSVC host, Visual Studio Build Tools with **Desktop development with C++** and the Windows SDK |
| macOS | Xcode Command Line Tools, installed with `xcode-select --install` |
| Ubuntu 24.04 | Packages below, plus a working graphics driver and desktop session |
| NixOS | Use `nix develop` in the checkout for the pinned toolchain and native libraries |

On Ubuntu, install the [same development packages used by CI](https://github.com/gmhs-robotics/ozton/blob/main/.github/actions/linux-desktop/action.yml).

```sh
sudo apt-get update
sudo apt-get install build-essential cmake pkg-config \
  libwayland-dev libxkbcommon-dev libxkbcommon-x11-dev \
  libgl1-mesa-dev libudev-dev libfontconfig1-dev libfreetype-dev \
  libxcb1-dev libx11-xcb-dev
```

## Launch from source

```sh
git clone https://github.com/gmhs-robotics/ozton.git
cd ozton
cargo run --locked -p ozton-hub
```

On NixOS, run `nix develop -c cargo run --locked -p ozton-hub` in place of the last command. Keep the terminal open while using Hub. Reuse the checkout for later launches and run just the Cargo command again.

## Choose a starting point

- **New project…** creates a Rust package. Keep **Include the 28002A drivetrain** checked for [simulation](/docs/simulator/) or clear it for [manual wiring](/docs/getting-started/).
- **Open project…** accepts an existing robot project. To run the included example directly, open `examples/drivetrain-28002a/Cargo.toml`.
- **Open recordings…** lets you select several `.log` files for [replay](/docs/recording/). You can also drop them onto the Hub window. Each recording opens in a separate session. Open the matching project when you need its CAD and sensor geometry.

Only build or simulate projects you trust. A Cargo build can execute code on your computer.

## Find your way around

| Task | Where to go |
| --- | --- |
| Import an assembly or configure a sensor | **Robot** → select the part in the tree and edit its properties |
| Check a port or pair a phone | **Devices** |
| Drive, capture USB or watch a recording | **Field → Add source** |
| Inspect a run | **Control & Pose**, **Telemetry & Motion** or **Events & Diagnostics** in Field |
| Define simulated interactions and assertions | **Behaviors** |
| Stage V5 code or inspect Brain slots | **Firmware** |
| Change shortcuts and appearance | **Settings** |

Use **Save Project** after changing robot or project settings. Save Rust files in your editor too. Rebuild after a hardware change so the generated types match the saved model.

### Navigate the 3D view

- **Mouse**. Right-drag to orbit, middle-drag or Shift-right-drag to pan, and scroll to zoom at the pointer.
- **Trackpad**. Slide two fingers to pan. Hold Alt (Option on Mac) while sliding to orbit. Pinch to zoom, or hold Ctrl and scroll on trackpads without pinch events.
- **Wayland touchscreen**. Tap to select, drag one finger to orbit, and use two fingers to pan or pinch to zoom.

Use an overhead view to compare paths.

Use **Layout → Pin for tiling** on the sessions you want together, then choose **Tile pinned**. For two angles on the same source, choose **New view of session** when available. **Reset layout** restores the default arrangement.

## Find a build error

In **Settings → Firmware Defaults**, choose **Check Cargo** to check the simulation toolchain for the open project.

Open **Terminal** from the status bar. The output includes build and upload progress. Search for the first error and read the lines immediately above it. The terminal runs non-interactive commands in the active project and keeps a local journal. Keep secrets out of commands and screenshots.

On Windows, select the direct Cargo option for firmware. If the simulator cannot locate its SDK, set `OZTON_SIM_SDK_PATH` to the checkout’s `simulation/vex-sdk-mock` directory before starting Hub.

## If startup fails

A missing native library usually appears in the first compiler or linker error. Check the platform setup above. If Cargo tries to build Hub for V5, check whether a parent Cargo configuration sets a default target. Use the host triple shown by `rustc -vV` with `cargo run --locked -p ozton-hub --target <host-triple>`. On Windows, a short checkout path also leaves room for local socket names.
