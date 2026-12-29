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

Quit Hub and stop any MCP clients first. Find GitHub downloads in **Settings → About → View releases**. GitHub installs are updated manually. For a patch such as 1.0.1, repeat the installation with the new download. Keep your robot projects outside the installation directory.

- **Windows** — Run the setup executable. It installs for your account and adds Ozton Hub to Start. Keep the previous installation directory on upgrade. Check the version with `& "$env:LOCALAPPDATA\Programs\Ozton Hub\bin\ozton.exe" --version` in PowerShell. Remove Hub from **Settings → Apps → Installed apps**.
- **Microsoft Store build** — Install Ozton Hub through the Store when available. The GitHub `.msix` is the submission artifact and needs a trusted publisher signature for direct installation. For direct downloads use the setup executable.
- **macOS** — Open the disk image, drag **Ozton Hub** to **Applications**, replace the previous copy when prompted, and eject the image. Launch the installed app. Run `"/Applications/Ozton Hub.app/Contents/MacOS/ozton" --version` in Terminal. Remove the app from Applications to uninstall.
- **Ubuntu** — From the download directory run `sudo apt install ./ozton-1.0.0-x86_64-unknown-linux-gnu.deb`, substituting your version. Launch Ozton Hub from the applications menu or run `ozton`. Check `ozton --version`. Uninstall with `sudo apt remove ozton-hub`. The package installs local files and does not add a software repository.
- **Flatpak (Steam Deck and x86-64 Linux)** — In Desktop Mode, use Discover to install from Flathub when available. To install a GitHub build, configure the [Flathub remote](https://flathub.org/setup) and run `flatpak install --user ./ozton-1.0.1-x86_64-linux.flatpak`, substituting the release version. Run `flatpak run best.eli.ozton.OztonHub` or open the app through your launcher.
- **Portable** — Extract to a fresh directory and keep `bin/` and `share/` together. Launch `bin/ozton` or `bin\ozton.exe`. Linux archives require an Ubuntu 24.04-compatible runtime with graphics drivers and Wayland/X11, XKB, fontconfig, FreeType and udev libraries.
- **Linux with Nix flakes** — Run `nix run github:gmhs-robotics/ozton/v1.0.0` with the desired tag to launch Hub.

Regular packages contain the drivetrain starter source and CAD for **New Project**. The prebuilt driver practice demo is available through separately packaged demo releases.

The desktop packages include source dependencies. Building robot firmware or host simulations also requires the pinned Rust toolchain and native build tools. Use **Settings → About → Install Rust** for the rustup installer. On Windows include the C++ desktop build tools, on macOS install Xcode Command Line Tools, and on Ubuntu install `build-essential`. Allow the first build to download the pinned toolchain and Cargo dependencies. For Flatpak, follow [the in-sandbox toolchain setup](#rust-in-flatpak).

Choose **New** and keep the drivetrain option checked to create a project with a working simulator model. Hub copies the SDK into `vendor/ozton-<version>`. Updating Hub leaves existing copies in place. Use **Settings → Firmware → Project SDK** to apply a compatible upgrade when ready. Hub keeps the old SDK, refreshes an existing Cargo lockfile and updates the unmodified starter toolchain if needed. Review the changes and rebuild before uploading.

Each release also includes a static documentation archive and a V5 example ELF built from `first_robot.rs`. Build your own robot application for deployment. The iOS simulator build is a CI check. The companion has a separate signing and distribution process.

## Rust in Flatpak

Open projects and replay recordings directly after installing Ozton Hub. To compile project firmware or host simulations, install Rust inside the app sandbox. The Freedesktop SDK already supplies the native compiler, linker, and Git. Run these commands in a terminal as your regular user:

```sh
flatpak run --command=sh best.eli.ozton.OztonHub
export CARGO_HOME="$XDG_DATA_HOME/cargo" RUSTUP_HOME="$XDG_DATA_HOME/rustup"
curl -fsSL https://sh.rustup.rs -o "$XDG_CACHE_HOME/ozton-rustup.sh"
sh "$XDG_CACHE_HOME/ozton-rustup.sh" --no-modify-path --profile minimal --default-toolchain none
exit
```

Restart Hub, open a trusted project, and use **Settings → Firmware Defaults → Check Cargo**. The project supplies the toolchain pin. The Flatpak supports project and recording access in your home directory. For routine V5 USB firmware and telemetry use the native Linux package, which installs the host serial device rule. The Flatpak exposes graphics and gamepad input, and host serial access requires separate permissions.

## Maintainer workflow

1. In a release PR, set `[workspace.package].version` in the root `Cargo.toml`. Update the root lockfile with `cargo update --workspace` and review the diff. Hub, MCP and the Nix package share this version. Firmware and protocol versions have independent compatibility requirements.
2. Use `X.Y.Z` for stable releases or `X.Y.Z-rc.N` with a positive candidate number. Increment the patch for compatible fixes, the minor for compatible features, and the major for breaking changes. For example, a fix after `1.0.0` can go through `1.0.1-rc.1` to `1.0.1`. Debian packages use `1.0.1~rc.1` so the final release sorts higher.
3. Run **Actions → Release → Run workflow** on the release branch. Choose `all` for the full rehearsal. It checks the locked versions, builds the packages and compares the SDK and theme files in both Mac archives with the Linux archive. The default `macos` option builds just the Mac downloads. The rehearsal uploads Actions artifacts. A stable-version rehearsal also prepares the `flathub-submission` artifact.
4. Download the artifacts. On each supported platform, check first launch, project creation, opening an existing project, and upgrading from the previous release. Create a drivetrain starter, confirm **Drive bundled demo** is absent, install the platform toolchain and simulate the starter. Verify icons, shortcuts, and removal. Separately exercise any affected hardware paths.
5. Merge the PR. Tag the exact commit on `main` and push the matching annotated tag. For example, for the first patch run

   ```sh
   git tag -a v1.0.1 -m "Ozton 1.0.1" <release-commit>
   git push origin refs/tags/v1.0.1
   ```

6. Follow the tag run. Publication requires the Rust, Hub and documentation jobs, four native packages, four portable archives, the MSIX, the Flatpak, the docs archive and V5 example. The publisher checks the tag still resolves to the built commit and verifies the manifest and all twelve files before creating the release. Release candidates are prereleases. The iOS companion runs its simulator build in a dedicated workflow.

Rerun failed jobs for transient errors. Inspect any leftover draft and its files before retrying publication. For changes to a published release, prepare a new version and tag.

## Mac builds

The release workflow selects a macOS runner based on repository visibility. Only dispatch trusted revisions. The runner compiles Apple silicon and Intel targets sequentially, signs the app and produces a DMG and a portable archive for each target. It never launches the packaged executables. A successful build alone does not establish runtime compatibility.

To reproduce either package locally, use a Mac with Xcode, the Metal toolchain, rustup and Python 3.11 or newer. Run either command from the repository root. The files appear under `target/dist`.

```sh
bash .github/scripts/build_macos.sh aarch64-apple-darwin
bash .github/scripts/build_macos.sh x86_64-apple-darwin
```

## Optional signing

Build the Linux release on Ubuntu 24.04. The packaging script checks the executable loader, library search paths and glibc requirements before creating the archive. A binary produced in the Nix shell can depend on its local Nix store. Use the flake to install on NixOS.

The hosted workflow runs without signing credentials. macOS apps receive an ad hoc signature for local integrity. For a separately provisioned build host, run the same `.github/scripts/package_desktop.py VERSION TARGET BUILD_DIR OUTPUT_DIR` command with Python 3.11+ on the target OS. Signing errors fail the build.

- On Windows, install Inno Setup 6.3+ and put Windows SDK `signtool.exe` on PATH. Set `OZTON_WINDOWS_SIGN_SHA1` to the thumbprint of a code signing certificate in the current user's certificate store. The tool signs the staged executables, setup, uninstaller and MSIX with SHA-256.
- On macOS, set `OZTON_MAC_SIGN_IDENTITY` to an available Developer ID Application identity to sign the app and the DMG. Setting `OZTON_MAC_NOTARY_PROFILE` as well submits the disk image to Apple using that existing notarytool keychain profile and staples the ticket. These options apply to the native image. The portable macOS archive contains the original Cargo binaries.

The macOS and Linux packages use the [canonical app icon](../ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png). To refresh the Windows installer and MSIX icons from the repository root, run

```sh
magick ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png -define icon:auto-resize=256,128,64,48,32,24,16 .github/scripts/packaging/ozton.ico
for size in 44 50 150; do
  magick ios/OztonHub/Assets.xcassets/AppIcon.appiconset/AppIcon.png -resize "${size}x${size}" -strip ".github/scripts/packaging/msix/Ozton-${size}.png"
done
```

## Store distribution

Reserve the Store listing before building the first submission. Set these repository-level GitHub Actions variables from the Partner Center **Product identity** page. A rehearsal without these variables uses a local test identity.

| Variable | Partner Center value |
| --- | --- |
| `OZTON_MSIX_NAME` | Package/Identity/Name |
| `OZTON_MSIX_PUBLISHER` | Package/Identity/Publisher, including the `CN=` prefix |
| `OZTON_MSIX_PUBLISHER_DISPLAY_NAME` | Package/Properties/PublisherDisplayName |

Run **Actions → Release → all**. Upload the Windows MSIX to the first Partner Center submission, explain the `runFullTrust` capability, and supply the listing and privacy policy. The Hub invokes Cargo and simulator binaries for user projects and accesses V5 serial and HID devices as a desktop app. **Private audience** gives testers a Store install during the beta. Microsoft signs the Store download. The fourth version component remains zero for Store packaging. Submit stable versions and increment the version for updates.

After the initial submission, create a GitHub Actions environment named `microsoft-store`. Set its `OZTON_MS_STORE_PRODUCT_ID` variable to the Store ID. Connect an authorized Microsoft Entra application in Partner Center and add the following environment secrets from the submission API configuration:

- `OZTON_MS_STORE_TENANT_ID`
- `OZTON_MS_STORE_SELLER_ID`
- `OZTON_MS_STORE_CLIENT_ID`
- `OZTON_MS_STORE_CLIENT_SECRET`

Restrict the environment to maintainer-approved release tags and the default branch for manual retries. Run **Actions → Microsoft Store** with a published stable tag to retry a submission. Set the repository variable `OZTON_MS_STORE_AUTO_PUBLISH` to `true` to submit future stable tag releases after GitHub publication. Keep independent listing changes out of pending Partner Center drafts when running the submission workflow. The Microsoft CLI creates a fresh submission from the last published one.

For Flathub, download the stable tag run's `flathub-submission` artifact and submit its files to the [Flathub new app review](https://docs.flathub.org/docs/for-app-authors/submission). The manifest uses app ID `best.eli.ozton.OztonHub` and the exact URL and SHA-256 of that tag's GitHub Linux archive. It targets x86-64. Explain the development SDK runtime, access to chosen project folders in home, network access for Git, Cargo and the companion, and device input for controllers. Confirm the application supports these features in the reviewer build. After approval, Flathub's external data checker opens update PRs from subsequent stable GitHub Releases. Review and merge those PRs in the Flathub app repository to trigger its build and publication. Flathub requires approval for automerge. Request it after verification if you want fully automatic publication.

## Package locally

On Windows, install the Windows SDK with MakeAppx and Inno Setup. Set the identity variables above in your shell when building for Partner Center. On Ubuntu 24.04 build the native archive first.

```sh
# On Windows in Git Bash
cargo build --release --locked --target x86_64-pc-windows-msvc -p ozton-hub
python .github/scripts/package_desktop.py "$(python .github/scripts/release_version.py)" \
  x86_64-pc-windows-msvc target/x86_64-pc-windows-msvc/release dist

# On Ubuntu 24.04
cargo build --release --locked --target x86_64-unknown-linux-gnu -p ozton-hub
version=$(python3 .github/scripts/release_version.py)
python3 .github/scripts/package_desktop.py "$version" \
  x86_64-unknown-linux-gnu target/x86_64-unknown-linux-gnu/release dist
```

With Flatpak 1.16 or newer and Flatpak Builder, prepare a local manifest from that Linux archive and build a sideloadable bundle:

```sh
app_id=best.eli.ozton.OztonHub
archive="dist/ozton-$version-x86_64-unknown-linux-gnu.tar.gz"
python3 .github/scripts/package_flatpak.py "$version" "$archive" target/flatpak-input
flatpak --user remote-add --if-not-exists flathub https://dl.flathub.org/repo/flathub.flatpakrepo
flatpak-builder --user --disable-rofiles-fuse --default-branch=stable --install-deps-from=flathub --force-clean --repo=target/flatpak-repo \
  target/flatpak-build "target/flatpak-input/$app_id.json"
flatpak build-bundle target/flatpak-repo "dist/ozton-$version-x86_64-linux.flatpak" "$app_id" stable \
  --runtime-repo=https://dl.flathub.org/repo/flathub.flatpakrepo
```

To regenerate the Flathub review files from the corresponding published stable archive, pass `--remote` to `package_flatpak.py` and use a separate output directory.

## Build a standalone demo release

When the demo is ready, run **Actions → Release → demo** on the intended commit. It builds Windows, Linux, and both Mac desktop packages into the `demo-*` workflow artifacts. The archived packages have `-demo` in their names. This rehearsal builds the extra drivetrain executable and leaves publication to the maintainer.

If the demo should be downloadable, create a single GitHub prerelease on a separate, non-`v` tag pointing to that same commit, such as `clanker-demo-<version>`. Attach the demo packages you want to offer and a `SHA256SUMS` generated from those exact files. Tell users to open `examples/drivetrain-28002a/Cargo.toml` from that tag and choose **Field → + Source → Simulation → Drive bundled demo**. Use the regular packages for store submissions.
