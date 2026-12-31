---
title: "Build and upload V5 firmware"
description: "Compile a program without touching the Brain, then choose the exact build and destination for a transfer."
---

## Build locally

Open a trusted robot project. Save changes in your editor and Hub. In **Firmware**, inspect the active build settings and logging choice. Select **Build** and wait for **Firmware staged**. You can do this with the USB cable disconnected.

From a Hub-created project directory the equivalent Cargo compilation is

```sh
cargo build --release --target thumbv7a-vex-v5
```

Add `--features logging` for the project’s diagnostic preset. Cargo produces a target artifact. Use Hub’s **Build** when you want an entry in **Staged builds**. The project’s `.cargo/config.toml` supplies V5 linker and standard library settings, so use the project directory when running Cargo.

## Choose what reaches the Brain

| Control | Effect |
| --- | --- |
| **Build** | Compiles and stages locally |
| **Firmware → Staged builds → Upload to slot N** | Transfers the selected saved build |
| Toolbar **Upload** | Builds the current project and transfers it without starting it |
| Toolbar **Run** | Can build, upload and start the program according to the selected run mode |

> [!CAUTION]
> An upload can replace the program in the selected slot. Check the connected Brain, slot and program name before transferring. Use a transfer-only control if you intend to leave the robot stopped.

1. Connect the intended Brain by USB. Refresh the connected devices and check which slots are occupied.
2. Stop any active USB recording or terminal job using the connection.
3. Open **Staged builds**. Select the intended build and check its identity and logging status. A saved build keeps the settings used when it was compiled.
4. Choose a destination from slots 1–8. Check **Upload destination**, then use **Upload to slot N** for the selected artifact.
5. Wait for completion and refresh the slot list. Starting a physical program is a separate operator decision.

## Resolve a blocked transfer

- **No build shown** — check the project and clear the staged-build filter. Read the first compiler error if the build failed.
- **Feature unavailable** — check the project’s `[features]` table and SDK path. A logging preset must exist in the project.
- **Port busy** — close the capture or terminal and confirm another application is not using the Brain.
- **Interrupted base refresh** — Hub follows cargo-v5 and writes the new base before replacing the linked patch. An interruption can leave an older patch linked to the new base. Keep the slot stopped until a fresh upload finishes. Reconnect the Brain directly over USB, verify the slot and staged build, then retry **Upload to slot N**.
- **Differential base needs refreshing** — request a full image with **Firmware → Settings → Refresh differential base** and verify the destination again.

For a field test, keep the selected build ID, route, side and start pose with your [recording](/docs/recording/).
