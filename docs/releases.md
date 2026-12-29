# Ozton releases

Choose a version from [GitHub Releases](https://github.com/gmhs-robotics/ozton/releases). Each desktop download includes Ozton Hub, themes, firmware and simulator SDK sources, and licenses. Download the file matching your platform and `SHA256SUMS` from the same release.

| Platform | Native download suffix | Portable download suffix |
| --- | --- | --- |
| Windows x64 | `x86_64-pc-windows-msvc-setup.exe` | `x86_64-pc-windows-msvc.zip` |
| macOS Apple silicon | `aarch64-apple-darwin.dmg` | `aarch64-apple-darwin.tar.gz` |
| macOS Intel | `x86_64-apple-darwin.dmg` | `x86_64-apple-darwin.tar.gz` |
| Ubuntu 24.04 x86-64 | `x86_64-unknown-linux-gnu.deb` | `x86_64-unknown-linux-gnu.tar.gz` |

Compare the SHA-256 hash with the line for your filename. Use `Get-FileHash <file> -Algorithm SHA256` in PowerShell, `shasum -a 256 <file>` on macOS, or `sha256sum <file>` on Linux. Checksums detect damaged downloads. The hosted builds have no verified publisher signature by default. Windows and macOS may warn or block launch. Follow your organization's software installation policy.

## Install or upgrade

Quit Hub and stop any MCP clients first. Find downloads in **Settings → About → View releases**. Updates are manual. For a patch such as 1.0.1, repeat the installation with the new download. Keep your robot projects outside the installation directory.

- **Windows** — Run the setup executable. It installs for your account and adds Ozton Hub to Start. Keep the previous installation directory on upgrade. Check the version with `& "$env:LOCALAPPDATA\Programs\Ozton Hub\bin\ozton.exe" --version` in PowerShell. Remove Hub from **Settings → Apps → Installed apps**.
- **macOS** — Open the disk image, drag **Ozton Hub** to **Applications**, replace the previous copy when prompted, and eject the image. Launch the installed app. Run `"/Applications/Ozton Hub.app/Contents/MacOS/ozton" --version` in Terminal. Remove the app from Applications to uninstall.
- **Ubuntu** — From the download directory run `sudo apt install ./ozton-1.0.0-x86_64-unknown-linux-gnu.deb`, substituting your version. Launch Ozton Hub from the applications menu or run `ozton`. Check `ozton --version`. Uninstall with `sudo apt remove ozton-hub`. The package installs local files and does not add a software repository.
- **Portable** — Extract to a fresh directory and keep `bin/` and `share/` together. Launch `bin/ozton` or `bin\ozton.exe`. Linux archives require an Ubuntu 24.04-compatible runtime with graphics drivers and Wayland/X11, XKB, fontconfig, FreeType and udev libraries.
- **Linux with Nix flakes** — Run `nix run github:gmhs-robotics/ozton/v1.0.0` with the desired tag to launch Hub.

Desktop packages include a prebuilt drivetrain demo. Clone the matching release tag, open `examples/drivetrain-28002a/Cargo.toml` in Hub and choose **Field → + Source → Simulation → Drive bundled demo**.

The desktop packages include source dependencies. Building robot firmware or host simulations also requires the pinned Rust toolchain and native build tools. Use **Settings → About → Install Rust** for the rustup installer. On Windows include the C++ desktop build tools, on macOS install Xcode Command Line Tools, and on Ubuntu install `build-essential`. Allow the first build to download the pinned toolchain and Cargo dependencies.

Choose **New** and keep the drivetrain option checked to create a project with a working simulator model. Hub copies the SDK into `vendor/ozton-<version>`. Updating Hub leaves existing copies in place. Use **Settings → Firmware → Project SDK** to apply a compatible upgrade when ready. Hub keeps the old SDK, refreshes an existing Cargo lockfile and updates the unmodified starter toolchain if needed. Review the changes and rebuild before uploading.

Each release also includes a static documentation archive and a V5 example ELF built from `first_robot.rs`. Build your own robot application for deployment. The iOS simulator build is a CI check. The companion has a separate signing and distribution process.

## Maintainer workflow

1. In a release PR, set `[workspace.package].version` in the root `Cargo.toml`. Update the root lockfile with `cargo update --workspace` and review the diff. Hub, MCP and the Nix package share this version. Firmware and protocol versions have independent compatibility requirements.
2. Use `X.Y.Z` for stable releases or `X.Y.Z-rc.N` with a positive candidate number. Increment the patch for compatible fixes, the minor for compatible features, and the major for breaking changes. For example, a fix after `1.0.0` can go through `1.0.1-rc.1` to `1.0.1`. Debian packages use `1.0.1~rc.1` so the final release sorts higher.
3. Run **Actions → Release → Run workflow** on the release branch. Choose `all` for the full rehearsal. It checks the locked versions, builds the packages and compares the SDK and theme files in both Mac archives with the Linux archive. The default `macos` option builds just the Mac downloads. Neither manual option publishes a release.
4. Download the artifacts. On each supported platform, check first launch, project creation, opening an existing project, and upgrading from the previous release. In a clean environment without Cargo, open the matching drivetrain example, choose **Drive bundled demo**, drive with the keyboard and stop the run. Verify icons, shortcuts, and removal. Separately exercise any affected hardware paths.
5. Merge the PR. Tag the exact commit on `main` and push the matching annotated tag. For example, for the first patch run

   ```sh
   git tag -a v1.0.1 -m "Ozton 1.0.1" <release-commit>
   git push origin refs/tags/v1.0.1
   ```

6. Follow the tag run. Publication requires the Rust, Hub and documentation jobs, four native packages, four portable archives, the docs archive and V5 example. The publisher checks the tag still resolves to the built commit and verifies the manifest and all ten files before creating the release. Release candidates are prereleases. The iOS companion runs its simulator build in a dedicated workflow.

Rerun failed jobs for transient errors. Inspect any leftover draft and its files before retrying publication. For changes to a published release, prepare a new version and tag.

## Mac builds

The private Ozton release workflow uses a repository runner with the `self-hosted`, `macOS`, `ARM64` and `ozton-mac` labels. Only dispatch trusted revisions. The runner compiles Apple silicon and Intel targets sequentially, signs the app and produces a DMG and a portable archive for each target. It never launches the packaged executables. A successful build alone does not establish runtime compatibility.

To reproduce either package locally, use a Mac with Xcode, the Metal toolchain, rustup and Python 3.11 or newer. Run either command from the repository root. The files appear under `target/dist`.

```sh
bash .github/scripts/build_macos.sh aarch64-apple-darwin
bash .github/scripts/build_macos.sh x86_64-apple-darwin
```

## Optional signing

Build the Linux release on Ubuntu 24.04. The packaging script checks the executable loader, library search paths and glibc requirements before creating the archive. A binary produced in the Nix shell can depend on its local Nix store. Use the flake to install on NixOS.

The hosted workflow runs without signing credentials. macOS apps receive an ad hoc signature for local integrity. For a separately provisioned build host, run the same `.github/scripts/package_desktop.py VERSION TARGET BUILD_DIR OUTPUT_DIR` command with Python 3.11+ on the target OS. Signing errors fail the build.

- On Windows, install Inno Setup 6.3+ and put Windows SDK `signtool.exe` on PATH. Set `OZTON_WINDOWS_SIGN_SHA1` to the thumbprint of a code signing certificate in the current user's certificate store. The tool signs both binaries, setup and the uninstaller with SHA-256.
- On macOS, set `OZTON_MAC_SIGN_IDENTITY` to an available Developer ID Application identity to sign the app and the DMG. Setting `OZTON_MAC_NOTARY_PROFILE` as well submits the disk image to Apple using that existing notarytool keychain profile and staples the ticket. These options apply to the native image. The portable macOS archive contains the original Cargo binaries.

The macOS and Linux packages use the [canonical app icon](../ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png). To refresh the Windows icon from the repository root, run

```sh
magick ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png -define icon:auto-resize=256,128,64,48,32,24,16 .github/scripts/packaging/ozton.ico
```
