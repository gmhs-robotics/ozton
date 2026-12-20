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

## Verification

Build for generic iOS Simulator (Debug / Release):

```bash
xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -configuration Debug \
  -destination 'generic/platform=iOS Simulator' build

xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -configuration Release \
  -destination 'generic/platform=iOS Simulator' build
```

Run unit tests (with optional detached-worktree fixture and private sample-photo paths):

```bash
TEST_RUNNER_OZTON_COMPANION_FIXTURES_DIR="$HOME/Developer/ozton-field-companion-contract-v1/sdk/ozton-hub/companion/v1" \
TEST_RUNNER_OZTON_GPS_SAMPLE_DIR="$HOME/Developer/ozton-field-gps-samples" \
xcodebuild -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion -configuration Debug \
  -destination 'platform=iOS Simulator,name=iPhone 17,OS=27.2' test
```

## FAQ

- **How does Hub 3D view alignment (`projection`) stay matched to the right JPEG?**
  When the opt-in **Publish Optical GPS Pose** toggle is enabled and capture intrinsics map cleanly to the transmitted upright JPEG, the publisher attaches an optional `projection` object (`frame_sequence`, `height_m > 0`, unit perpendicular `forward` and `up` in Ozton `(right, forward, up)` coordinates, and normalized `fx`, `fy`, `cx`, `cy`). `frame_sequence` is always the `X-Ozton-Sequence` of the **already uploaded** JPEG from the exact same capture, and the `FrameUploadGate` slot stays held until that paired pose `POST` finishes so a newer JPEG cannot overtake it on the Hub. If the frame upload fails or intrinsics cannot be mapped, `projection` is omitted.

## Notes & Limitations

- `Info.plist` sets `NSAllowsArbitraryLoads = true` because ATS has no CIDR exception for Tailscale `100.64.0.0/10` plaintext HTTP links; `CompanionProtocol.normalizeBaseURL` enforces the exact loopback/numeric-Tailscale plaintext restriction before any request is issued.
- Sample field photos are kept strictly outside Git and skipped cleanly when `TEST_RUNNER_OZTON_GPS_SAMPLE_DIR` is unset. They carry no focal-length EXIF and no surveyed pose, so they verify strip recognition only (`Uncalibrated`, no pose claimed or transmitted).
- Physical iPhone camera capture, live intrinsic-matrix delivery, dynamic device rotation (the data connection requests `videoRotationAngle = 0` and applies one shared fixed-portrait `.right` transform), lens distortion calibration, Tailscale mesh connectivity, and surveyed end-to-end Hub interoperability were not executed in this simulator-only build.
