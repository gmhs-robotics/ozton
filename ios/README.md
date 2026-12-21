# Ozton Hub (iOS)

Native SwiftUI app for **Ozton Hub** with offline Metal localization from the stock VEX GPS wall strips. Pair with the desktop Hub over the [private connection protocol](../hub/ozton-hub/companion/v1/) to see sessions or share a camera view.

## Features

- **Private Hub connection (hardened)**:
  - Plaintext `http://` is restricted strictly to loopback (`localhost`, `127.0.0.0/8`, `::1`) or numeric Tailscale ranges (`100.64.0.0/10`, `fd7a:115c:a1e0::/48`). `https://` remains permitted under normal TLS validation.
  - For direct Wi-Fi or USB tethering, paste the private HTTPS URL, pairing token, and 64-character certificate fingerprint from the running Hub listener. The fingerprint is scoped to that exact origin.
  - All HTTP redirects are blocked (`CompanionSessionDelegate`) so pairing tokens and JPEG/pose payloads are never forwarded.
  - Pairing token is ephemeral in memory only (never saved to `UserDefaults`, Keychain, caches, or logs) and redacted from errors and descriptions.
- **Read-only status & sessions**: Calls `GET /v1/status` with `Authorization: Bearer <token>`, polls at most once per second while active, tolerates additive JSON fields and unknown session kinds, and exposes no robot controls.
- **Pose sharing**. **Send pose** posts a fresh calibrated fix. **Share live pose** sends timestamped fixes in ordered batches of up to 16 via `POST /v1/cameras/{id}/poses`. The sender collects poses for up to 50 ms, buffers at most 32 pending poses, and sheds the oldest on pressure. Only one pose request is in flight. A transient failure gets one retry while the original poses and any verified robot references are still fresh. Sustained connection loss can leave gaps in the recording. Enable **Upload camera previews** to send upright JPEGs and their matching poses at up to five frames per second (1280 pixels and 1 MiB per frame). A new sharing session gets a new camera ID.
- **Offline field scan**. Open **Tools → Field scan** and grant camera access. Solid outlines mark observed GPS strips. Dashed lines show the field boundary inferred from a valid camera pose. Optional robot AprilTag outlines are mint.
- **Diagnostics**. The paired app sends scanner lifecycle and capture rate summaries automatically to the Hub journal. Developer builds can collect bounded local per-frame data. See [DIAGNOSTICS.md](DIAGNOSTICS.md).
- **Metal field localization**. Xcode bundles the Hub’s [stock GPS field map](../hub/ozton-hub/companion/field-map/README.md) (`ozton-vex-gps` revision 1). Metal reads the camera surface, computes upright luminance, detects and refines the four stock VEX GPS wall strips, and matches them against the map. Robot AprilTag IDs 200–255 produce separate outlines and are excluded from field pose. Their codewords come from AprilRobotics tag36h11 v3.4.5 and use the bundled upstream license.
- **Camera capture**. AVFoundation negotiates a calibrated wide-angle camera format up to 3840×2160 at 120 fps. Sustained low capture or analysis cadence, missing intrinsics, or system pressure can move the session to a lower mode. The hardware preview and frame analysis have independent cadences. Settings can show negotiated and measured rates, processing latency, and dropped frames. The solver rotates native camera luminance and its per-frame intrinsics together.

## Pose acceptance

- GPS candidates require at least 22 decoded Manchester columns, at most two disagreements, and a three-bit margin over the next map match.
- A uniquely decoded partial strip can contribute geometric constraints. The solver checks the available observations against a shared pose and rejects ambiguous or poorly constrained fits. A clearly outlined strip can appear before the scanner has enough evidence to report position and heading.
- Missing or invalid intrinsics, insufficient or conflicting geometry, and Metal failures produce **No fix**. Each frame is evaluated independently. The overlay can hold the last GPS outlines, robot tag outlines, and projected field pose independently for up to 100 ms during a detector miss. Upload and robot verification still require a valid current exposure.

## Tripod robot reference

1. Fix the iPhone on a tripod with at least two stock GPS walls in view. Open **Tools → Field scan** and choose **Set up tag**.
2. Mount a horizontal, up-facing tag36h11 on the chassis and enter its ID (200–255), black edge length, height above the floor, and center offsets from the robot origin. Measure distances in meters. Enter the direction of the printed top edge relative to robot forward in degrees, with positive angles turning left. Keep the white margin and all four corners visible.
3. Select **Lock tripod** and leave the camera still while GPS verifies the mount. The scanner reports robot position, heading, and full-capture reprojection RMS locally when the lock is verified and a unique configured tag fits the measured square.

The lock requires a stable GPS pose for half a second. Each robot reference requires reliable GPS evidence from its own exposure. Occluded strips, a missing or duplicate tag, or uncertain camera geometry pause robot output. A verified camera move, capture orientation or calibration change, edited tag measurements, or leaving Field scan requires a new lock. Use **Unlock tripod** before moving the mount. The geometry score describes the observed fit and does not quantify field accuracy.

When Hub provides a project tag, **Use project tag** copies its measured mount into the scanner. With a matching field map, **Send pose** and **Share live pose** send the robot reference alongside its camera pose. A physical tripod, surveyed field, and measured test poses are still needed to validate live accuracy.

## Open in Xcode

From a checkout of `main` (which includes this Xcode project, the shared protocol fixtures under `hub/ozton-hub/companion/v1`, and the calibrated optical fixture under `hub/ozton-hub/companion/fixtures`):

```sh
open "ios/Ozton Hub.xcodeproj"
```

In Xcode, select the **Ozton Hub** scheme, choose an installed **iPhone simulator**, and press **Run**. The app opens to the **Tools** tab (`Field scan` on-device and `Live sessions` when connected to a Hub). The simulator can exercise the UI and protocol tests. Live camera capture and intrinsics require a physical iPhone.

## Simulator checks

Run these commands from the integrated checkout with Xcode and its Metal Toolchain component available. On the homelab Mac, use `"$HOME/.codex/bin/codex-xcodebuild"` in place of `xcodebuild`.

Build for generic iOS Simulator (Debug / Release):

```bash
xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Debug \
  -destination 'generic/platform=iOS Simulator' build

xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Release \
  -destination 'generic/platform=iOS Simulator' build
```

List installed destinations, then substitute an available iPhone simulator ID in the test command. Tests read the integrated checkout’s fixtures. For an independently staged calibrated JPEG and JSON pair, set `TEST_RUNNER_OZTON_COMPANION_OPTICAL_FIXTURES_DIR`. The Metal tests report the device and command duration when a Metal device is available.

```bash
xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -showdestinations

xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Debug \
  -destination 'platform=iOS Simulator,id=SIMULATOR_ID' test
```

To include `IMG_3898.jpg` and `IMG_3899.jpg` in the test run, prefix the test command with `TEST_RUNNER_OZTON_GPS_SAMPLE_DIR="$HOME/Developer/ozton-field-gps-samples"` or use the directory that holds your private copies.

## FAQ

- **How does the publisher pair a projection with a JPEG?**
  With **Upload camera previews** enabled and matching field maps, the app uploads the JPEG first. The projection records its `X-Ozton-Sequence` and the field map. The upload slot stays held until the one-pose batch finishes.

## Notes & Limitations

- `Info.plist` sets `NSAllowsArbitraryLoads = true` because ATS has no CIDR exception for Tailscale `100.64.0.0/10` plaintext HTTP links; `CompanionProtocol.normalizeBaseURL` enforces the exact loopback/numeric-Tailscale plaintext restriction before any request is issued.
- Sample field photos are kept outside Git and skipped when `TEST_RUNNER_OZTON_GPS_SAMPLE_DIR` is unset. They carry no calibrated intrinsics or surveyed pose. They verify strip recognition and the **No fix** state.
- Simulator fixtures verify synthetic calibration and projection. Verify actual 4K120 delivery, lighting and thermal behavior, and pose accuracy on a physical iPhone with a surveyed field and tag mount. USB tethering and Wi-Fi each require a route to the paired Hub listener.
