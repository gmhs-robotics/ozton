#!/usr/bin/env bash
# Build either architecture from one Mac. No Rosetta or target execution needed.
set -euo pipefail
cd "$(dirname "$0")/../.."
target=${1:?Specify aarch64-apple-darwin or x86_64-apple-darwin}
case "$target" in
    aarch64-apple-darwin|x86_64-apple-darwin) ;;
    *) echo "Unsupported macOS target: $target" >&2; exit 2 ;;
esac

export PATH="$HOME/.cargo/bin:/opt/homebrew/bin:$PATH"
scripts=.github/scripts
version=$(python3 "$scripts/release_version.py")
pin=$(python3 -c 'import pathlib, tomllib; print(tomllib.loads(pathlib.Path("rust-toolchain.toml").read_text())["toolchain"]["channel"])')
export RUSTUP_TOOLCHAIN="$pin"
rustup toolchain install "$pin" --profile minimal --target "$target" --no-self-update

# Chimera disposes of the checkout after each job. Share only compilation
# artifacts between the two architectures, outside the upload directory.
if [[ ${GITHUB_ACTIONS:-} == true ]]; then
    export CARGO_TARGET_DIR="$HOME/Library/Caches/ozton-ci/$pin"
fi
export xcrun_nocache=1
xcrun --sdk macosx metal --version
cargo build --release --locked --target "$target" -p ozton-hub -p ozton-cli
python3 "$scripts/package_desktop.py" "$version" "$target" \
    "${CARGO_TARGET_DIR:-target}/$target/release" "${2:-target/dist}" --package-only
