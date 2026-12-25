# Contributing to Ozton

Thanks for helping improve Ozton! This repository is a single monorepo covering VEX V5 firmware (`robot/`), the desktop Hub and 3D simulator (`hub/`), the iOS companion (`ios/`), design assets (`design/`), and documentation (`docs/`).

## Development setup

Install Rust with Rustup. Cargo picks the pinned nightly and components from
[rust-toolchain.toml](rust-toolchain.toml). On NixOS, run `direnv allow` from the
repository root with the direnv hook enabled, or enter `nix-shell`. Both load
the pinned toolchain and native libraries from `shell.nix`.

For native Ubuntu 24.04 desktop development, install the packages listed in
the [Linux CI setup](.github/actions/linux-desktop/action.yml). On macOS, install
the Xcode command-line tools. See the Windows setup below for MSVC.

```sh
cargo build --release --locked -p ozton --target thumbv7a-vex-v5 --example first_robot
cd hub
cargo run --locked -p ozton-hub
cargo run --locked -p ozton-cli -- capabilities
```

The root Cargo workspace contains the firmware framework. `hub/` is a separate
Cargo workspace with its own lockfile and `target/` cache for host development.
Run Cargo in `hub/` to select it, or pass `--manifest-path hub/Cargo.toml` from
the root. Keep using the same profile and toolchain to reuse compiled artifacts.
The check commands below use paths relative to the repository root.

See the [release workflow](docs/releases.md) for versioning, packaging, and publication.

## Before you open a pull request

Run the checks for the parts of the monorepo you touched:

### Robot framework (`robot/`)

```sh
cargo fmt --all --check
cargo check --workspace --all-targets --locked
cargo clippy --workspace --all-targets --locked --features ozton/logging -- -D warnings
cargo check -p ozton --locked --all-features
cargo check -p ozton --locked --no-default-features
cargo check -p ozton --examples --locked --target thumbv7a-vex-v5
```

### Desktop Hub & simulator (`hub/`)

```sh
cargo check --locked --manifest-path hub/Cargo.toml --workspace --all-targets
cargo test --locked --manifest-path hub/Cargo.toml --workspace
cargo test --locked --manifest-path hub/ozton-sim/Cargo.toml --lib
```

### Native Windows development

Use 64-bit Windows, Rustup with the MSVC host toolchain, and Visual Studio Build
Tools with the **Desktop development with C++** workload and Windows SDK.
The checkout selects the pinned nightly in [rust-toolchain.toml](rust-toolchain.toml).
See the [Rustup Windows setup guide](https://rust-lang.github.io/rustup/installation/windows-msvc.html).

From the checkout in PowerShell:

```powershell
cargo check -p ozton --examples --locked --target thumbv7a-vex-v5
cd hub
cargo run --locked -p ozton-hub
cargo run --locked -p ozton-cli -- capabilities
```

For firmware builds from Hub or CLI, select the direct Cargo build option.
For host simulation, keep the Ozton source checkout available and set
`OZTON_SIM_SDK_PATH` to its `hub/ozton-sim` folder if discovery fails.

Windows local sockets have a 107-byte UTF-8 path limit. If your Windows profile
path exceeds it, set `OZTON_RUNTIME_DIR` to the same short, private directory for
Hub and CLI/MCP. For simulation, set `TMP` to a short, private directory.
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
- **Keep files focused.** Split files approaching ~200 lines into sibling modules when they take on distinct responsibilities.
- **Use conventional commit messages** (`feat:`, `fix:`, `docs:`, `refactor:`, `chore:`).
- **Keep docs welcoming and concise.** Lead with working examples and keep deep implementation math in `<details>` blocks.
- **Be clear about verification.** State explicitly in your PR if real V5 hardware, iPhone camera, or field testing has not yet been run.

## License

By contributing, you agree that your contributions will be dual-licensed under [MIT](LICENSE-MIT.md) and [Apache-2.0](LICENSE-APACHE.md).
