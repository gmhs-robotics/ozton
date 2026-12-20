# Ozton Field Companion (iOS)

Native SwiftUI companion app for **Ozton Field Companion protocol v1** (`sdk/ozton-hub/companion/v1/`), with on-device **VEX GPS strip optical localization** matching `sdk/ozton-hub/src/models/markers.rs`.

## Features

- **Private Hub connection (hardened)**:
  - Plaintext `http://` is restricted strictly to loopback (`localhost`, `127.0.0.0/8`, `::1`) or numeric Tailscale ranges (`100.64.0.0/10`, `fd7a:115c:a1e0::/48`). `https://` remains permitted under normal TLS validation.
  - All HTTP redirects are blocked (`RedirectBlockingDelegate`) so pairing tokens and JPEG/pose payloads are never forwarded.
  - Pairing token is ephemeral in memory only (never saved to `UserDefaults`, Keychain, caches, or logs) and redacted from errors and descriptions.
- **Read-only status & sessions**: Calls `GET /v1/status` with `Authorization: Bearer <token>`, polls at most once per second while active, tolerates additive JSON fields and unknown session kinds, and exposes no robot controls.
- **Opt-in camera publisher**: Allocates a fresh lowercased UUID per start, renders upright orientation-corrected JPEGs (`<= 1280` px, `<= 1 MiB`), publishes sequentially to `POST /v1/cameras/{id}/frame` at up to 5 fps (discards frames while an upload is in flight, never retries old frames), and stops on Stop, Disconnect, backgrounding, capture interruption, `401`/`403`, `409`, or blocked redirects.
- **On-device VEX GPS optical localization**:
  - Uses the exact 510-column Manchester LFSR sequence (`seed = 0x16`, taps `0, 1, 6, 7`), starting phases (`80, 207, 334, 461`), and CAD wall geometry from `sdk/ozton-hub/src/models/markers.rs`, mapped from macroquad `(X, Y, Z)` to Ozton field coordinates (`right = X`, `forward = -Z`, `up = Y`, heading `atan2(-right, forward)`).
  - Full-scene automatic detection (`GpsStripDetector`: multi-scale alternating seam detector + deterministic Hough clustering) and user-guided seam selection (`GpsStripDecoder`: globally balanced `(dy, halfHeight)` seam lock, local-pitch Manchester run decoding handling perspective pitch variation, exact bit matching with quality & ambiguity-margin rejection, sub-pixel outer-edge fitting).
  - Calibrated 6-DoF PnP pose solver (`GpsPoseSolver`): normalized multi-wall 3D DLT or single-wall planar homography initialization + Huber-weighted Levenberg-Marquardt refinement with positive depth, reprojection RMSE, inlier ratio, orthonormality, and bounds validation.
  - Live capture requests unrotated sensor buffers (`videoRotationAngle = 0`) with `kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix` when supported and applies one shared portrait transform (`.right` / 90° CW) to grayscale analysis, `K`, and the upright JPEG. When enabled via the opt-in **Publish Optical GPS Pose** toggle, only fresh (`<= 2.0 s`), calibrated, validated observations are sent on `POST /v1/cameras/{id}/pose` using a separate monotonic pose sequence starting at `1` per camera UUID.
  - When pose publishing is off, the optical detector is skipped so video-only publishing stays on the fast path.
  - Uncalibrated, ambiguous, invalid, or stale observations are **never** transmitted.
- **Local photo inspector**: `PhotosPicker` runs the exact same detector and optional two-tap guided seam decoding locally. Still photos without calibrated intrinsics report recognized strip matches only and never transmit pose guesses.

## Open the integrated revision in Xcode

Use a checkout of the integrated `feat/ozton-field-companion` branch. It contains both this Xcode project and the shared fixtures under `sdk/ozton-hub/companion/v1`. The original iOS handoff describes an earlier detached checkout.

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

Run these commands from the integrated checkout. On the homelab Mac, use `"$HOME/.codex/bin/codex-xcodebuild"` in place of `xcodebuild`.

Build for generic iOS Simulator (Debug / Release):

```bash
xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -configuration Debug \
  -destination 'generic/platform=iOS Simulator' build

xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -configuration Release \
  -destination 'generic/platform=iOS Simulator' build
```

List installed destinations, then substitute an available iPhone simulator ID in the test command. The tests automatically read the checked-in fixtures from the same checkout.

```bash
xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -showdestinations

xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -configuration Debug \
  -destination 'platform=iOS Simulator,id=SIMULATOR_ID' test
```

To include `IMG_3898.jpg` and `IMG_3899.jpg` in the test run, prefix the test command with `TEST_RUNNER_OZTON_GPS_SAMPLE_DIR="$HOME/Developer/ozton-field-gps-samples"` or use the directory that holds your private copies.

## FAQ

- **Can this build drive the Hub's 3D comparison?**
  The Hub requires a matching JPEG and `projection.field_map` identifying its bundled field map. This phone build sends JPEGs and can report optical GPS pose for read-only comparison. Adding the field map to the phone's pose pipeline is pending. To see 3D follow in the Hub, use the [synthetic fixture](../ozton-hub/companion/verification.md#reproduce-a-local-camera-request).

- **How does the publisher pair a projection with a JPEG?**
  When **Publish Optical GPS Pose** is enabled and capture intrinsics map to the upright JPEG, `projection.frame_sequence` records the `X-Ozton-Sequence` from that capture. The `FrameUploadGate` keeps the slot until the paired pose upload finishes. If the JPEG upload fails, the phone skips that pose request. If the JPEG succeeds and a valid pose is available without a projection, the phone can send the pose by itself.

## Notes & Limitations

- `Info.plist` sets `NSAllowsArbitraryLoads = true` because ATS has no CIDR exception for Tailscale `100.64.0.0/10` plaintext HTTP links; `CompanionProtocol.normalizeBaseURL` enforces the exact loopback/numeric-Tailscale plaintext restriction before any request is issued.
- Sample field photos are kept strictly outside Git and skipped cleanly when `TEST_RUNNER_OZTON_GPS_SAMPLE_DIR` is unset. They carry no focal-length EXIF and no surveyed pose, so they verify strip recognition only (`Uncalibrated`, no pose claimed or transmitted).
- Optical GPS estimates the iPhone camera pose from the field strips. The current recognizer and pose solver run on the CPU. AprilTag detection, fused pose, matching-frame outlines in the live preview, and direct USB transport for the iPhone are pending. Robot tracking uses the separate robot telemetry source in Hub.
- Physical iPhone capture, live intrinsics, lens distortion, phone-to-Hub connectivity, and accuracy against a surveyed field reference remain unverified. Live capture uses a fixed portrait transform.
