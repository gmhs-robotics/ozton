# Your first robot

Start with a V5 Brain, a controller, and at least one motor on each side of a differential drivetrain. You can drive, select an autonomous route on the Brain screen, and deploy from Ozton Hub in a few minutes.

## 1. Create or configure your project

Add `ozton` and `vexide` to your robot project's `Cargo.toml`.

```toml
[package]
name = "my-robot"
version = "0.1.0"
edition = "2024"

[dependencies]
ozton = { git = "https://github.com/gmhs-robotics/ozton" }
vexide = { version = "=0.9.0-beta.1", features = ["macros", "startup", "allocator", "default-sdk"] }

[features]
logging = ["ozton/logging"]

[package.metadata.v5]
upload-strategy = "differential"
slot = 1
icon = "robot"
compress = true
```

For a local checkout alongside your robot folder, use a path dependency:

```toml
ozton = { path = "../ozton/packages/ozton" }
```

## 2. Write a minimal robot

The code below is included directly from [first_robot.rs](https://github.com/gmhs-robotics/ozton/blob/main/packages/ozton/examples/first_robot.rs). Adjust the ports, gearset, and motor directions to match your wiring, and keep the wheels off the ground for your first test.

```rust,ignore
{{#include ../../packages/ozton/examples/first_robot.rs}}
```

### What each part does

- **`Differential::new(left, right)`** owns the left and right motor groups.
- **`drive.drive_vector(DVec2::new(0.0, forward), turn)`** drives with normalized inputs (`-1.0..=1.0`). A value of `0.25` commands 25% of available voltage.
- **`#[ozton::main]`** wraps the vexide entrypoint, initializes diagnostics, and attaches build provenance (`OZTON_COMMIT`, `OZTON_APP_COMMIT`, etc.) when built with Ozton's build helper.
- **`Runtime::new(robot)`** owns your robot struct and dispatches competition modes:
  - `.with_ui(ui)` attaches the touchscreen route selector.
  - `.on_stop(|r| ...)` guarantees outputs are zeroed on mode stop or cancel.
  - `.driver(Robot::driver)` registers the driver control async task.
  - `.routes([Route::new("Forward", Robot::forward)])` registers selectable autonomous routines.

## 3. Build and upload

### Option A: Ozton Hub (recommended)

Launch the desktop SDK from the Ozton checkout:

```sh
nix run .#hub
```

Open your robot project folder in Ozton Hub, click **Build** (or **Build & Run**) in the top bar, and choose your Brain slot (`1`–`8`). Enable **Enable logging** in the Deploy tab whenever you want live USB telemetry and SD card `.log` files.

### Option B: Command line

Build the included example directly:

```sh
cargo build -p ozton --example first_robot --release --target thumbv7a-vex-v5
```

Or deploy your project using `ozton-v5` / `cargo-v5` from your robot checkout.

## 4. First bench test

1. Select **Forward** on the Brain screen while disabled.
2. Enable driver control and gently push the left stick forward. If the robot turns instead of driving straight, reverse the inverted side in `Differential::new(...)`.
3. Once driver control matches expectations, test the autonomous route with the robot raised, then on the field.

Next, read [Coordinates and units](coordinates.md) and [Drivetrains and assists](drivetrain.md).
