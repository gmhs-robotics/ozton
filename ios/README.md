# Ozton Hub (iOS)

Native SwiftUI app for **Ozton Hub** with offline Metal localization from the stock VEX GPS wall strips. Pair with the desktop Hub over the [private connection protocol](../hub/ozton-hub/companion/v1/) to see sessions or share a camera view.

## Features

- **Private Hub connection (hardened)**:
  - Plaintext `http://` is restricted strictly to loopback (`localhost`, `127.0.0.0/8`, `::1`) or numeric Tailscale ranges (`100.64.0.0/10`, `fd7a:115c:a1e0::/48`). `https://` remains permitted under normal TLS validation.
  - Choose **Hub → Scan pairing QR** to connect to the desktop listener. **Manual pairing** accepts the URL, pairing token, and certificate fingerprint when camera access is unavailable. For direct Wi-Fi or USB tethering, the fingerprint is scoped to the exact HTTPS origin.
  - All HTTP redirects are blocked (`CompanionSessionDelegate`) so pairing tokens and JPEG/pose payloads are never forwarded.
  - Pairing token is ephemeral in memory only (never saved to `UserDefaults`, Keychain, caches, or logs) and redacted from errors and descriptions.
- **Read-only status & sessions**: Calls `GET /v1/status` with `Authorization: Bearer <token>`, polls at most once per second while active, tolerates additive JSON fields and unknown session kinds, and exposes no robot controls.
- **Pose sharing**. The phone analyzes the camera locally. **Send pose** posts a fresh calibrated fix. **Share live pose** sends timestamped fixes in ordered batches of up to 16 via `POST /v1/cameras/{id}/poses`, with no camera frames. The sender collects poses for up to 50 ms, buffers at most 32 pending poses, and sheds the oldest on pressure. Only one pose request is in flight. A transient failure gets one retry while the original poses and any robot references are still fresh. Sustained connection loss can leave gaps in the recording. A new sharing session gets a new camera ID.
- **Offline field scan**. Open **Tools → Field scan** and grant camera access. Solid lines mark observed GPS sections. With a valid camera pose, dashed lines show the full mapped outline of each identified strip and the optional field boundary. Optional robot AprilTag outlines are mint.
- **Diagnostics**. The paired app sends scanner lifecycle and capture rate summaries automatically to the Hub journal. Developer builds can collect bounded local per-frame data. See [DIAGNOSTICS.md](DIAGNOSTICS.md).
- **Separated Metal vision pipelines**. Portable VEX GPS perimeter dimensions and Manchester LFSR sequence live in typed Swift constants (`Vision/GPS/GPSField.swift`, protocol identity `ozton-vex-gps` revision 1) rather than a bundled JSON map. Shared upright luminance preparation (`Vision/Shared/`) stores `.r8Unorm` luma and reads upright full-range `420f` camera planes directly without copying. GPS detection, local contrast-adaptive strip verification, and pose fitting run in `Vision/GPS/`. AprilTag (`tag36h11`, IDs 200–255 from AprilRobotics v3.4.5 with bundled upstream license) lives independently in `Vision/AprilTag/` and stays unloaded in standby until enabled.
- **Camera capture**. **Settings → Camera Capture** selects the highest supported calibrated format by default, preferring 3840×2160 at 120 fps when the camera supports it. Choose a specific mode to keep that preference across launches. The scanner keeps its selected resolution during a scan and reports capture limits or interruptions. Delivered and analyzed frame rates are shown separately. If a frame is still being analyzed, the scanner skips the incoming frame to keep latency bounded. The solver rotates native camera luminance and its per-frame intrinsics together.

## Pose acceptance

- GPS candidates require at least 22 decoded Manchester columns, at most two disagreements, and a three-bit margin over the next map match.
- A uniquely decoded partial strip can contribute geometric constraints. The solver checks the available observations against a shared pose and rejects ambiguous or poorly constrained fits. Mapped strip extensions are drawn from the solved pose and add no correspondences. A clearly outlined strip can appear before the scanner has enough evidence to report position and heading.
- After fitting a pose, the scanner checks all four walls with a bounded local black/white brightness reference model in strip coordinates, normalizing contrast against local separation/noise and rejecting clipped or low-separation cells as erasures. A distinctive 30-column window can recover span continuity across a few unreadable columns, and already-established phase extends outward only into directly measured adjacent columns with verified edge transitions. Only measured junctions from directly observed neighboring columns contribute to the fit.
- Missing or invalid intrinsics, insufficient or conflicting geometry, and Metal failures produce **No fix**. Each frame is evaluated independently. During a detector miss, the preview can hold the last result for 100 ms from presentation, or two analysis intervals at slower rates, with a 500 ms limit after capture. Upload and robot pose composition still require a valid current exposure.

## On-phone robot tag pose

1. AprilTag scanning is **off (standby)** by default so GPS-only scanning skips AprilTag shader compilation, buffers, and GPU dispatch.
2. Enable **Scan tags** in **Tools → Field scan** (or **Detect Robot AprilTags (200–255)** in **Settings**) to run the independent `tag36h11` pipeline.
3. Choose **Set up tag** to store a phone-local up-facing chassis tag mount: tag ID (200–255), black edge length, height above the floor, and center offsets from the robot origin in meters, plus printed top yaw in degrees (positive left). Keep the white margin and all four corners visible.

When a valid same-exposure GPS camera pose, a unique matching tag detection, and a local tag mount are all available, the phone composes robot position, heading, and reprojection RMS on CPU strictly *after* both independent detectors finish. Tag detections never feed camera localization, and the app ignores Hub-supplied project tag mounts or field geometry as scanning inputs. **Send pose** and **Share live pose** transmit the composed robot reference alongside the camera pose when the user chooses to share over Wi-Fi or USB. A surveyed field and measured tag mount are still needed to validate live accuracy.

## Open in Xcode

From a checkout of `main` (which includes this Xcode project, the shared protocol fixtures under `hub/ozton-hub/companion/v1`, and the calibrated optical fixture under `hub/ozton-hub/companion/fixtures`):

```sh
open "ios/Ozton Hub.xcodeproj"
```

In Xcode, select the **Ozton Hub** scheme, choose an installed **iPhone simulator**, and press **Run**. The app opens to the **Tools** tab (`Field scan` on-device and `Live sessions` when connected to a Hub). The simulator can exercise the UI and protocol tests. Live camera capture and intrinsics require a physical iPhone.

## Simulator checks

Run these commands from the repository root with Xcode and its Metal Toolchain component available.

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

Set `TEST_RUNNER_OZTON_GPS_SAMPLE_DIR` to the directory containing the optional photo fixtures if you have them. The checked-in synthetic fixture runs without these photos.

## Notes & Limitations

- `Info.plist` sets `NSAllowsArbitraryLoads = true` because ATS has no CIDR exception for Tailscale `100.64.0.0/10` plaintext HTTP links; `CompanionProtocol.normalizeBaseURL` enforces the exact loopback/numeric-Tailscale plaintext restriction before any request is issued.
- Sample field photos are kept outside Git and skipped when `TEST_RUNNER_OZTON_GPS_SAMPLE_DIR` is unset. They carry no calibrated intrinsics or surveyed pose. They verify strip recognition and the **No fix** state.
- Simulator fixtures verify synthetic calibration and projection. Verify actual 4K120 delivery, lighting and thermal behavior, and pose accuracy on a physical iPhone with a surveyed field and tag mount. USB tethering and Wi-Fi each require a route to the paired Hub listener.
