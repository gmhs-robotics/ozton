# Contributing to Ozton

Thanks for helping improve Ozton! This repository is a single monorepo covering VEX V5 firmware (`robot/`), the desktop Hub and 3D simulator (`hub/`), the iOS companion (`ios/`), design assets (`design/`), and documentation (`docs/`).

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
nix develop .#hub -c cargo check --manifest-path hub/Cargo.toml --workspace --all-targets
nix develop .#hub -c cargo test --manifest-path hub/Cargo.toml -p ozton-analysis --lib
nix develop .#hub -c cargo fmt --manifest-path hub/Cargo.toml -- --check
```

### Documentation (`docs/`)

```sh
cd docs
bun install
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
