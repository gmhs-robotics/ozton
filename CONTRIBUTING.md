# Contributing to Ozton

This repository contains the VEX V5 framework (`robot/`), desktop tools (`hub/`), simulation and physics (`simulation/`), shared libraries (`crates/`), the iOS companion (`ios/`), and the docs site (`docs/`), which houses the branding guide and assets.

## Development setup

Install Rust with Rustup. Cargo picks the pinned nightly and components from
[rust-toolchain.toml](rust-toolchain.toml). On NixOS, run `direnv allow` from the
repository root with the direnv hook enabled, or enter `nix develop`. Both load
the pinned toolchain and native libraries from the flake.

To launch the Hub directly on NixOS, run `nix develop -c cargo run -p ozton-hub`.

For native Ubuntu 24.04 desktop development, install the packages listed in
the [Linux CI setup](.github/actions/linux-desktop/action.yml). On macOS, install
the Xcode command-line tools. See the Windows setup below for MSVC.

```sh
cargo run -p ozton-hub
```

Run Cargo from the checkout root or one of its subdirectories to share the
checkout's root `target/` across the desktop, robot, simulator SDK, and example
workspaces. Cargo puts V5 artifacts under `target/thumbv7a-vex-v5/`. Each Git
worktree has its own outputs. Hub's simulated robot builds use the robot
project's `.ozton/sim-target` to keep the executable separate from firmware.

Dev builds keep source lines for backtraces. Only `ozton-hub` caches incremental
compilation by default. Use `CARGO_INCREMENTAL=0` to save disk space or
`CARGO_INCREMENTAL=1` to cache all local crates. For full debug info set
`CARGO_PROFILE_DEV_DEBUG=2`.

Each workspace optimizes third-party runtime dependencies at level 3. Cargo
compiles build scripts, procedural macros and their dependencies at level 0.
When adding a local crate, set its `opt-level = 0` in `[profile.dev.package]`
in each workspace that uses it. A wildcard package override takes precedence
over Cargo's build settings and makes even a clean `cargo check` optimize
the build tools.

Hub release builds use level 3 optimization and Cargo's default parallel code
generation with ThinLTO within each crate. Firmware and simulated robot
programs have separate release settings. Measure Hub builds and trace
duplicate versions with the following commands.

```sh
cargo build --release --locked -p ozton-hub --timings
cargo tree --locked -p ozton-hub --duplicates
```

`cargo clean` clears the shared checkout target directory. If an older checkout
left a nested cache, clear that directory explicitly. For example, from the
checkout root run `cargo clean --target-dir hub/target` to clear the old Hub cache.

See the [release workflow](docs/releases.md) for versioning, packaging, and publication.

## Before you open a pull request

Run the checks for the parts of the monorepo you touched:

### Robot framework (`robot/`)

```sh
cd robot
cargo fmt --check
cargo check --workspace --all-targets --locked
cargo clippy --workspace --all-targets --locked --features ozton/logging -- -D warnings
cargo check -p ozton --locked --all-features
cargo check -p ozton --locked --no-default-features
cargo check -p ozton --examples --locked --target thumbv7a-vex-v5
```

### Desktop Hub & simulator (repository root)

```sh
cargo check --locked --workspace --all-targets
cargo clippy --locked --workspace --all-targets -- -D warnings
cargo check --locked --manifest-path simulation/vex-sdk-mock/Cargo.toml --all-targets
```

### Native Windows development

Use 64-bit Windows, Rustup with the MSVC host toolchain, and Visual Studio Build
Tools with the **Desktop development with C++** workload and Windows SDK.
The checkout selects the pinned nightly in [rust-toolchain.toml](rust-toolchain.toml).
See the [Rustup Windows setup guide](https://rust-lang.github.io/rustup/installation/windows-msvc.html).

From the checkout in PowerShell:

```powershell
Push-Location robot
cargo check -p ozton --examples --locked --target thumbv7a-vex-v5
Pop-Location
cargo run --locked -p ozton-hub
```

For firmware builds from Hub, select the direct Cargo build option.
For host simulation, keep the Ozton source checkout available and set
`OZTON_SIM_SDK_PATH` to its `simulation/vex-sdk-mock` folder if discovery fails.

Windows local sockets have a 107-byte UTF-8 path limit. If your Windows profile
path exceeds it, set `OZTON_RUNTIME_DIR` to the same short, private directory for
Hub and MCP. For simulation, set `TMP` to a short, private directory.
For companion pairing, enter the Windows host's private IPv4 address manually
and allow inbound access to the selected port on the private network.

### Documentation (`docs/`)

```sh
cd docs
bun install --frozen-lockfile
bun run build
```

### iOS companion (`ios/`, macOS with Xcode 27.2+)

```sh
xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Debug \
  -destination 'generic/platform=iOS Simulator' build
```

## Guidelines

- **Keep robot-specific values out of Ozton.** Ports, dimensions, and tuned gains belong in your robot project, not in library defaults.
- **Keep files focused.** Prefer implementing functionality in existing files unless it is a new logical component; avoid creating many small files.
- **Use conventional commit messages** (`feat:`, `fix:`, `docs:`, `refactor:`, `chore:`).
- **Keep docs welcoming and concise.** Lead with working examples and keep deep implementation math in `<details>` blocks.
- **Be clear about verification.** State explicitly in your PR if real V5 hardware, iPhone camera, or field testing has not yet been run.

## License

By contributing, you agree that your contributions will be dual-licensed under [MIT](LICENSE-MIT.md) and [Apache-2.0](LICENSE-APACHE.md).
