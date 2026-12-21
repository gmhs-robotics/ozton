# Ozton Hub (iOS)

Native SwiftUI app for **Ozton Hub** with offline Metal localization from the stock VEX GPS wall strips. Pair with the desktop Hub over the [private connection protocol](../ozton-hub/companion/v1/) to see sessions or share a camera view.

## Features

- **Private Hub connection (hardened)**:
  - Plaintext `http://` is restricted strictly to loopback (`localhost`, `127.0.0.0/8`, `::1`) or numeric Tailscale ranges (`100.64.0.0/10`, `fd7a:115c:a1e0::/48`). `https://` remains permitted under normal TLS validation.
  - All HTTP redirects are blocked (`RedirectBlockingDelegate`) so pairing tokens and JPEG/pose payloads are never forwarded.
  - Pairing token is ephemeral in memory only (never saved to `UserDefaults`, Keychain, caches, or logs) and redacted from errors and descriptions.
- **Read-only status & sessions**: Calls `GET /v1/status` with `Authorization: Bearer <token>`, polls at most once per second while active, tolerates additive JSON fields and unknown session kinds, and exposes no robot controls.
- **Opt-in camera publisher**: Allocates a fresh lowercased UUID per start, renders upright orientation-corrected JPEGs (`<= 1280` px, `<= 1 MiB`), publishes sequentially to `POST /v1/cameras/{id}/frame` at up to 5 fps (discards frames while an upload is in flight, never retries old frames), and stops on Stop, Disconnect, backgrounding, capture interruption, `401`/`403`, `409`, or blocked redirects.
- **Offline field scan**. Open **Tools → Field scan** and grant camera access. Solid outlines mark observed GPS strips. Dashed lines show the field boundary inferred from a valid camera pose. Optional robot AprilTag outlines are mint.
- **Offline diagnostics export**. Opt-in bounded JSONL per-frame diagnostics (timing, Metal counters, per-wall decode/rejection reasons, and overlay state — zero images/tokens) can be toggled in **Settings → Diagnostics**, shared in-app, or pulled from the app container via `xcrun devicectl`. See [DIAGNOSTICS.md](DIAGNOSTICS.md).
- **Metal field localization**. Xcode bundles the Hub’s [stock GPS field map](../ozton-hub/companion/field-map/README.md) (`ozton-vex-gps` revision 1). Metal reads the camera surface, computes upright luminance, detects and refines the four stock VEX GPS wall strips, and matches them against the map. Robot AprilTag IDs 200–255 produce separate outlines and are excluded from field pose. Their codewords come from AprilRobotics tag36h11 v3.4.5 and use the bundled upstream license.
- **Camera pose**. Metal uses the AVFoundation intrinsics attached to each sample. The image and its calibration use the same upright pixel coordinates for portrait and landscape. The hardware preview runs separately from frame analysis, so overlays may lag the preview during motion. Frame encoding scales the entire upright image to the JPEG dimensions for the Hub.

## Pose acceptance

- GPS candidates require at least 22 decoded Manchester columns, at most two disagreements, and a three-bit margin over the next map match.
- A uniquely decoded partial strip can contribute geometric constraints. The solver checks the available observations against a shared pose and rejects ambiguous or poorly constrained fits. A clearly outlined strip can appear before the scanner has enough evidence to report position and heading.
- Missing or invalid intrinsics, insufficient or conflicting geometry, and Metal failures produce **No fix**. Each frame is evaluated independently. A frame without a valid pose clears the inferred boundary and provides no pose to send to the Hub.

## Tripod robot reference

1. Fix the iPhone on a tripod with at least two stock GPS walls in view. Open **Tools → Field scan** and choose **Set up tag**.
2. Mount a horizontal, up-facing tag36h11 on the chassis and enter its ID (200–255), black edge length, height above the floor, and center offsets from the robot origin. Measure distances in meters. Enter the direction of the printed top edge relative to robot forward in degrees, with positive angles turning left. Keep the white margin and all four corners visible.
3. Select **Lock tripod** and leave the camera still while GPS verifies the mount. The scanner reports robot position, heading, and full-capture reprojection RMS locally when the lock is verified and a unique configured tag fits the measured square.

The lock requires a stable GPS pose for half a second. Each robot reference requires reliable GPS evidence from its own exposure. Occluded strips, a missing or duplicate tag, or uncertain camera geometry pause robot output. A verified camera move, capture orientation or calibration change, edited tag measurements, or leaving Field scan requires a new lock. Use **Unlock tripod** before moving the mount. The geometry score describes the observed fit and does not quantify field accuracy.

With the Hub connected to the same field map, **Send pose** and pose-enabled streaming can include the reference with its matching JPEG and camera pose. The reference is separate from robot telemetry. A physical tripod, surveyed field, and measured test poses are still needed to validate live accuracy.

## Open in Xcode

From a checkout of `main` (which includes this Xcode project, the shared protocol fixtures under `sdk/ozton-hub/companion/v1`, and the calibrated optical fixture under `sdk/ozton-hub/companion/fixtures`):

```sh
open "sdk/ozton-hub-ios/Ozton Hub.xcodeproj"
```

In Xcode, select the **Ozton Hub** scheme, choose an installed **iPhone simulator**, and press **Run**. The app opens to the **Tools** tab (`Field scan` on-device and `Live sessions` when connected to a Hub). The simulator can exercise the UI and protocol tests. Live camera capture and intrinsics require a physical iPhone.

## Simulator checks

Run these commands from the integrated checkout with Xcode and its Metal Toolchain component available. On the homelab Mac, use `"$HOME/.codex/bin/codex-xcodebuild"` in place of `xcodebuild`.

Build for generic iOS Simulator (Debug / Release):

```bash
xcodebuild -project "sdk/ozton-hub-ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Debug \
  -destination 'generic/platform=iOS Simulator' build

xcodebuild -project "sdk/ozton-hub-ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Release \
  -destination 'generic/platform=iOS Simulator' build
```

List installed destinations, then substitute an available iPhone simulator ID in the test command. Tests read the integrated checkout’s fixtures. For an independently staged calibrated JPEG and JSON pair, set `TEST_RUNNER_OZTON_COMPANION_OPTICAL_FIXTURES_DIR`. The Metal tests report the device and command duration when a Metal device is available.

```bash
xcodebuild -project "sdk/ozton-hub-ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -showdestinations

xcodebuild -project "sdk/ozton-hub-ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Debug \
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
- Simulator fixtures verify synthetic calibration and projection. Live iPhone capture latency, thermal behavior, lens distortion, and accuracy against a surveyed field reference remain unmeasured.
