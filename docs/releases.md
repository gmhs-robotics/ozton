# Ozton releases

Download the archive for your machine from [GitHub Releases](https://github.com/gmhs-robotics/ozton/releases). Each desktop archive contains the Hub, CLI, bundled themes, and licenses.

| Platform | Archive suffix |
| --- | --- |
| Linux x86-64, built on Ubuntu 24.04 | `x86_64-unknown-linux-gnu.tar.gz` |
| macOS Apple silicon | `aarch64-apple-darwin.tar.gz` |
| macOS Intel | `x86_64-apple-darwin.tar.gz` |
| Windows x64 | `x86_64-pc-windows-msvc.zip` |

Keep `bin/` and `share/` together after extracting. Launch `bin/ozton-hub` on Linux or macOS, or `bin\ozton-hub.exe` on Windows. Run `bin/ozton-cli --version` to identify the CLI build. The desktop downloads are unsigned archives. On Linux, use an Ubuntu 24.04-compatible runtime with graphics drivers and the Wayland/X11, XKB, fontconfig, FreeType, and udev libraries. On Linux with flakes enabled, install a tagged release with `nix profile add github:gmhs-robotics/ozton/v0.1.0`, then launch `ozton-hub`. Replace `v0.1.0` with the release tag you want.

Firmware builds require the Rust toolchain pinned in the matching source release. For host simulation, extract or check out that source and set `OZTON_SIM_SDK_PATH` to the absolute path of its `hub/ozton-sim` directory.

Releases also include a static documentation archive and a V5 example ELF built from `first_robot.rs`. Build your own robot application for deployment. The iOS workflow builds the simulator target as a CI check. Distribution of the iOS companion requires a separate Apple signing and distribution workflow.

Compare your download against `SHA256SUMS` from the same release. Use `sha256sum <archive>` on Linux, `shasum -a 256 <archive>` on macOS, or `Get-FileHash <archive> -Algorithm SHA256` in PowerShell.

## Maintainer workflow

The `[workspace.package].version` in `hub/Cargo.toml` is the distribution version. Hub, CLI, and the Nix Hub package use it. Firmware and protocol versions follow their own compatibility requirements.

1. Open a release PR with the version bump and the updated Hub lockfile. Run `cargo update --manifest-path hub/Cargo.toml --workspace` and review the lockfile diff. Use `X.Y.Z` for a stable release or `X.Y.Z-rc.N` for a release candidate. Increment the patch for compatible fixes and the minor for compatible features. Before 1.0, increment the minor for breaking changes and document them in the PR. From 1.0 onward, increment the major for breaking changes.
2. Run **Actions → Release → Run workflow** on the release branch to rehearse the build. Download its artifacts and check the archives on the supported platforms. This run has read-only repository access.
3. Merge and tag the release commit on `main`. Push the matching annotated tag. For example, for version `0.1.0`:

   ```sh
   git tag -a v0.1.0 -m "Ozton 0.1.0" <release-commit>
   git push origin refs/tags/v0.1.0
   ```

4. Follow the Release run. The workflow validates the tag and commit, runs the CI checks, builds the archives, and creates the GitHub release with generated notes and checksums. Release candidates are marked as prereleases. Vercel builds the public docs through its existing integration.

If a job fails transiently, rerun it from Actions. If a publish failure leaves a draft, inspect the draft and its assets before retrying. For changes to a published release, prepare a new version and tag.
