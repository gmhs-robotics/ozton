# Ozton Field Companion (iOS)

Native SwiftUI companion app for **Ozton Field Companion protocol v1** (`sdk/ozton-hub/companion/v1/`), with on-device **Metal field localization** from the stock VEX GPS wall strips (and separate robot AprilTag detection).

## Features

- **Private Hub connection (hardened)**:
  - Plaintext `http://` is restricted strictly to loopback (`localhost`, `127.0.0.0/8`, `::1`) or numeric Tailscale ranges (`100.64.0.0/10`, `fd7a:115c:a1e0::/48`). `https://` remains permitted under normal TLS validation.
  - All HTTP redirects are blocked (`RedirectBlockingDelegate`) so pairing tokens and JPEG/pose payloads are never forwarded.
  - Pairing token is ephemeral in memory only (never saved to `UserDefaults`, Keychain, caches, or logs) and redacted from errors and descriptions.
- **Read-only status & sessions**: Calls `GET /v1/status` with `Authorization: Bearer <token>`, polls at most once per second while active, tolerates additive JSON fields and unknown session kinds, and exposes no robot controls.
- **Opt-in camera publisher**: Allocates a fresh lowercased UUID per start, renders upright orientation-corrected JPEGs (`<= 1280` px, `<= 1 MiB`), publishes sequentially to `POST /v1/cameras/{id}/frame` at up to 5 fps (discards frames while an upload is in flight, never retries old frames), and stops on Stop, Disconnect, backgrounding, capture interruption, `401`/`403`, `409`, or blocked redirects.
- **Local camera preview**. Start Camera Preview works before pairing to the Hub. The preview displays the same upright JPEG and outlines produced for an individual capture. Stock GPS wall strips are yellow, and separate robot AprilTags are mint.
- **Metal field localization**. Xcode bundles the Hub’s [stock GPS field map](../ozton-hub/companion/field-map/README.md) (`ozton-vex-gps` revision 1) directly, with no custom field AprilTags. Metal reads the camera surface, computes upright luminance, detects and refines all four stock VEX GPS wall strips, and matches them against the map. Robot AprilTag IDs 200–255 produce separate mint outlines and never affect field pose. Their codewords come from AprilRobotics tag36h11 v3.4.5 and use the bundled upstream license.
- **Camera pose**. Metal fits a single SE(3) camera transform to the visible GPS strip corners together using per-sample AVFoundation intrinsics, homography seeds, and Huber-weighted Levenberg–Marquardt refinement. The camera uses a portrait transform for the buffer and intrinsics. Frame encoding scales the entire upright image to the JPEG dimensions.
- **Local photo inspector**. The inspector analyzes the selected image with the same Metal pipeline. It reports GPS strip (and robot tag) outlines. It uses no camera calibration and sends nothing to the Hub. The earlier guided CPU inspector and solver remain reference tests.

## Pose acceptance

- GPS candidates require at least 22 decoded Manchester columns, at most two disagreements, and a three-bit margin over the next map match.
- A pose needs at least two complete inlier GPS strips on different wall planes (any adjacent corner pair around the four walls). A strip contributes when all four corners reproject within 4 pixels. At least 75% of detected GPS corners must belong to accepted strips, and their RMSE must be at most 2.5 pixels.
- Missing or invalid intrinsics, single-wall or empty views, incompatible pose candidates, and Metal failures produce **No fix**. Detections may still be shown on that capture. A pose is never carried forward to another capture.

## Open the integrated revision in Xcode

Use a checkout of the integrated `feat/ozton-field-companion` branch. It contains this Xcode project, the shared protocol fixtures under `sdk/ozton-hub/companion/v1`, and the calibrated optical fixture under `sdk/ozton-hub/companion/fixtures`. The original iOS handoff describes an earlier detached checkout.

If the branch only exists on NixOS, run these commands from the `feat/ozton-field-companion` checkout and transfer the bundle over the private mesh. Include `HEAD` so a default T3 clone checks out the integration revision.

```sh
git bundle create /tmp/ozton-field-companion.bundle HEAD feat/ozton-field-companion
git bundle list-heads /tmp/ozton-field-companion.bundle
scp /tmp/ozton-field-companion.bundle mesh-mac:/tmp/ozton-field-companion.bundle
```

On the Mac, create a dedicated checkout at an unused path and compare its `HEAD` with the SHA printed by `git bundle list-heads`:

```sh
git clone --branch feat/ozton-field-companion /tmp/ozton-field-companion.bundle \
  "$HOME/Developer/ozton-field-companion-integrated"
cd "$HOME/Developer/ozton-field-companion-integrated"
git rev-parse HEAD
git status --short --branch
open sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj
```

If that dedicated checkout already exists, fetch the new bundle from inside it with `git fetch /tmp/ozton-field-companion.bundle feat/ozton-field-companion`, then update with `git merge --ff-only FETCH_HEAD`. Confirm `HEAD` again before opening Xcode.

In Xcode, select the **OztonFieldCompanion** scheme, choose an installed **iPhone simulator**, and press **Run**. The app opens to the pairing form and local photo inspector. The simulator can exercise the UI and protocol tests. Live camera capture and intrinsics require a physical iPhone.

## Simulator checks

Run these commands from the integrated checkout with Xcode and its Metal Toolchain component available. On the homelab Mac, use `"$HOME/.codex/bin/codex-xcodebuild"` in place of `xcodebuild`.

Build for generic iOS Simulator (Debug / Release):

```bash
xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -configuration Debug \
  -destination 'generic/platform=iOS Simulator' build

xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -configuration Release \
  -destination 'generic/platform=iOS Simulator' build
```

List installed destinations, then substitute an available iPhone simulator ID in the test command. Tests read the integrated checkout’s fixtures. For an independently staged calibrated JPEG and JSON pair, set `TEST_RUNNER_OZTON_COMPANION_OPTICAL_FIXTURES_DIR`. The Metal tests report the device and command duration when a Metal device is available.

```bash
xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -showdestinations

xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -configuration Debug \
  -destination 'platform=iOS Simulator,id=SIMULATOR_ID' test
```

To include `IMG_3898.jpg` and `IMG_3899.jpg` in the test run, prefix the test command with `TEST_RUNNER_OZTON_GPS_SAMPLE_DIR="$HOME/Developer/ozton-field-gps-samples"` or use the directory that holds your private copies.

## FAQ

- **How does the publisher pair a projection with a JPEG?**
  With Publish Camera Pose enabled and matching field-map identities, the app uploads the JPEG first. The projection records its `X-Ozton-Sequence` and the map identity. The upload slot stays held until the pose request finishes. Rejected JPEGs and excessively old fixes do not produce pose uploads.

## Notes & Limitations

- `Info.plist` sets `NSAllowsArbitraryLoads = true` because ATS has no CIDR exception for Tailscale `100.64.0.0/10` plaintext HTTP links; `CompanionProtocol.normalizeBaseURL` enforces the exact loopback/numeric-Tailscale plaintext restriction before any request is issued.
- Sample field photos are kept outside Git and skipped when `TEST_RUNNER_OZTON_GPS_SAMPLE_DIR` is unset. They carry no calibrated intrinsics or surveyed pose. They verify strip recognition and the **No fix** state.
- Robot outlines identify markers in the image. CAD tag mounts and robot pose alignment remain pending. Robot pose in the Hub still comes from robot telemetry.
- Hold the iPhone upright in portrait for live capture. Physical capture, handset roll, live intrinsics, lens distortion, phone-to-Hub connectivity, and accuracy against a surveyed field reference remain unverified.
