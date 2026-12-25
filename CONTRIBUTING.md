# Contributing to Ozton

This repository contains the VEX V5 framework (`robot/`), desktop tools (`hub/`), simulation and physics (`simulation/`), shared libraries (`common/`), the iOS companion (`ios/`), and the docs site (`docs/`), which houses the branding guide and assets.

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
cargo run --locked -p ozton-cli -- capabilities
```

The root Cargo workspace covers desktop, shared libraries, and simulation.
Cargo reuses build artifacts in `target/` across runs with the same profile and
toolchain. On NixOS, the shell supplies dependencies and Cargo still owns that
cache. The independent workspace in `robot/` has its own lockfile, workspace
profile, V5 Cargo configuration, and cache in `robot/target/`.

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
cargo test --locked --workspace
cargo test --locked --manifest-path simulation/ozton-sim/Cargo.toml --lib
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
cargo run --locked -p ozton-cli -- capabilities
```

For firmware builds from Hub or CLI, select the direct Cargo build option.
For host simulation, keep the Ozton source checkout available and set
`OZTON_SIM_SDK_PATH` to its `simulation/ozton-sim` folder if discovery fails.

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
