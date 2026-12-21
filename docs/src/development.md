# Development and deployment

Ozton splits its workspace between **VEX V5 framework crates** (`robot/`) and **host SDK crates** (`hub/`).

## Framework verification

From the repository root, using the checked-in Rust toolchain:

```sh
cargo fmt --all --check
cargo check --workspace --all-targets --locked
cargo clippy --workspace --all-targets --locked --features ozton/logging -- -D warnings
cargo check -p ozton --locked --all-features
cargo check -p ozton --locked --no-default-features
cargo check -p ozton --examples --locked --target thumbv7a-vex-v5
```

## Ozton SDK verification

Enter the Nix hub shell so host graphics/udev dependencies are available and the desktop target is used instead of `build-std`:

```sh
nix develop .#hub -c cargo check --manifest-path hub/Cargo.toml --workspace --all-targets
nix develop .#hub -c cargo test --manifest-path hub/Cargo.toml -p ozton-analysis --lib
nix develop .#hub -c cargo test --manifest-path hub/Cargo.toml -p ozton-hub --bin ozton-hub
nix develop .#hub -c cargo fmt --manifest-path hub/Cargo.toml -- --check
```

## Ozton Hub (iOS) verification

On macOS with Xcode 27.2+:

```sh
xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Debug \
  -destination 'generic/platform=iOS Simulator' build

xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Debug \
  -destination 'platform=iOS Simulator,id=SIMULATOR_ID' test
```

See [Ozton Hub (iOS)](sdk-ios.md) for Release build and fixture details.

For hardware validation, build with logging enabled, match the recorded `BUILD` metadata to your source commit, compare estimated pose against measured positions, and inspect `PROFILE` rows for V5 control, MCL, and SD write timing. Keep `logging` disabled for event unless you specifically need telemetry.

## Building this book

The documentation uses [mdBook](https://rust-lang.github.io/mdBook/). Chapters live in `docs/src`, navigation is defined in `docs/src/SUMMARY.md`, and configuration is in `docs/book.toml`.

```sh
mdbook serve docs --open
mdbook build docs
```

Vercel builds `docs/book` automatically on pushes using `vercel.json`.

## Contributing

- Keep robot-specific dimensions, ports, and tuning inside your robot project, never in library defaults.
- Split files approaching ~200 lines into focused sibling modules.
- Commit changes with conventional commit messages (`feat:`, `fix:`, `docs:`, `refactor:`).
- Keep examples and book chapters aligned with API changes.
