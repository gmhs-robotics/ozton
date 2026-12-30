# Ozton for iPhone

Ozton is a SwiftUI companion for the desktop Hub. [Scan the field offline](../docs/src/content/docs/ios.mdx#scan-the-field) with Metal, or [pair with Hub](../docs/src/content/docs/hub.mdx#pair-an-iphone) to watch sessions, inspect simulation results, print project tags, and share poses. See the [companion protocol](../hub/ozton-hub/companion/v1/) for wire formats.

## Appearance and settings

**Settings → Appearance** previews the desktop Ozton and Catppuccin palettes offline. System follows iOS, with separate choices for Ozton accents and Catppuccin dark variants. Length units apply to camera and robot position readouts. Capture mode, inferred boundary, telemetry overlay, and AprilTag detection persist. Reset preferences retains local mounts and Hub pairing.

Run `cargo xtask themes` after editing either built-in desktop theme in `hub/ozton-hub/themes/`. CI checks the generated Swift colors with `cargo xtask themes --check`.

## Features

- **Private Hub connection**
  - Plaintext `http://` is restricted strictly to loopback (`localhost`, `127.0.0.0/8`, `::1`) or numeric Tailscale ranges (`100.64.0.0/10`, `fd7a:115c:a1e0::/48`). `https://` remains permitted under normal TLS validation.
  - Choose **Hub → Connect to Hub → Scan pairing QR** to connect to the desktop listener. **Manual pairing** accepts the URL, pairing token, and certificate fingerprint when camera access is unavailable. For Wi-Fi, USB tethering, or a pinned Tailscale connection, the fingerprint is scoped to the exact HTTPS origin.
  - All HTTP redirects are blocked (`CompanionSessionDelegate`) so pairing tokens and pose payloads are never forwarded.
  - After a successful status response the app can save one pinned HTTPS origin, token, and certificate fingerprint in the device-only Keychain. The app tries the saved connection on launch. **Disconnect** leaves the pairing intact. **Forget Hub** deletes it from this phone. Unpinned connections last only for the session.
- **Live rendering**. **iPhone 60 FPS mode** is on by default for new and existing HTTPS pairings. Opening a session or worker downloads a compressed display mesh. The app caches the most recent mesh in foreground memory and receives compact pose updates. Metal draws interpolated poses at a target of 60 Hz. Turn this mode off in Hub’s Agent & MCP settings to keep meshes on the desktop. JPEG streaming is also the fallback for oversized models.
- **Robot & AprilTags**. Orbit the loaded Hub assembly. Hub renders and picks surfaces, using the same materials and graphics settings as the desktop. The phone caches up to 48 compressed inspection views in memory (6 MiB total) until the revision changes or the connection ends. No CAD or material library ships with the phone. See [remote views](../hub/ozton-hub/companion/v1/README.md#robot-views). Measure between surfaces, place up-facing tags and share coordinates. Local edits and project mounts are separate. The scanner prefers project mounts when available. The app reads the previous single local mount as a one-item list.
- **Remote monitoring**. The foreground app streams status and live 3D views over the paired connection, including Tailscale. **Hub → Watch sessions** follows simulations, replays, USB and camera tracking. **Simulation jobs** shows workers, leaderboard and finished seeds. Enable **iPhone playback and jobs** separately under **Settings → Agent & MCP** to allow all devices with this pairing to play, pause, step and seek shared replays or cancel jobs. The app uses polling with older servers.
- **Pose sharing**. The phone analyzes the camera locally. **Send pose** posts a fresh calibrated fix. **Share live pose** sends timestamped fixes in ordered batches of up to 16 via `POST /v1/cameras/{id}/poses`, with no camera frames. The sender collects poses for up to 50 ms, buffers at most 32 pending poses, and sheds the oldest on pressure. Only one pose request is in flight. A transient failure gets one retry while the original poses and any robot references are still fresh. Sustained connection loss can leave gaps in the recording. A new sharing session gets a new camera ID.
- **Offline field scan**. Open **Tools → Field scan** and grant camera access. Solid lines mark observed GPS sections. With a valid camera pose, dashed lines show the full mapped outline of each identified strip and the optional field boundary. Optional robot AprilTag outlines are mint.
- **Diagnostics**. The paired app sends scanner lifecycle and capture rate summaries automatically to the Hub journal. Developer builds can collect bounded local per-frame data. See [DIAGNOSTICS.md](DIAGNOSTICS.md).
- **Separated Metal vision pipelines**. Portable VEX GPS perimeter dimensions and Manchester LFSR sequence use typed Swift constants generated from the [shared field map](../crates/ozton-game/catalog/vision.md) (`Vision/FieldMap.generated.swift`, protocol identity `ozton-vex-gps` revision 1). Shared upright luminance preparation (`Vision/Shared/`) stores `.r8Unorm` luma and reads upright full-range `420f` camera planes directly without copying. GPS detection, local contrast-adaptive strip verification, and pose fitting run in `Vision/GPS/`. AprilTag (`tag36h11`, IDs 200–255 from AprilRobotics v3.4.5 with bundled upstream license) lives independently in `Vision/AprilTag/` and stays unloaded in standby until enabled.
- **Camera capture**. **Settings → Camera** selects the highest supported calibrated format by default, preferring 3840×2160 at 120 fps when the camera supports it. Choose a specific mode to keep that preference across launches. The scanner keeps its selected resolution during a scan and reports capture limits or interruptions. Delivered and analyzed frame rates are shown separately. If a frame is still being analyzed, the scanner skips the incoming frame to keep latency bounded. The solver rotates native camera luminance and its per-frame intrinsics together.

## Pose acceptance

- GPS candidates require at least 22 decoded Manchester columns, at most two disagreements, and a three-bit margin over the next map match.
- A uniquely decoded partial strip can contribute geometric constraints. The solver checks the available observations against a shared pose and rejects ambiguous or poorly constrained fits. Mapped strip extensions are drawn from the solved pose and add no correspondences. A clearly outlined strip can appear before the scanner has enough evidence to report position and heading.
- After fitting a pose, the scanner checks all four walls with a bounded local black/white brightness reference model in strip coordinates, normalizing contrast against local separation/noise and rejecting clipped or low-separation cells as erasures. A distinctive 30-column window can recover span continuity across a few unreadable columns, and already-established phase extends outward only into directly measured adjacent columns with verified edge transitions. Only measured junctions from directly observed neighboring columns contribute to the fit.
- Missing or invalid intrinsics, insufficient or conflicting geometry, and Metal failures produce **No fix**. Each frame is evaluated independently. During a detector miss, the preview can hold the last result for 100 ms from presentation, or two analysis intervals at slower rates, with a 500 ms limit after capture. Upload and robot pose composition still require a valid current exposure.

## On-phone robot tag pose

1. AprilTag scanning is **off (standby)** by default so GPS-only scanning skips AprilTag shader compilation, buffers, and GPU dispatch.
2. In desktop **Robot → AprilTags**, configure an up-facing tag and save the project. On the paired iPhone, open **Tools → Print tags** and select the IDs to print with AirPrint or share as a PDF. Tags share each sheet at actual size. Verify the black edge length and leave the white margin intact.
3. Enable **Robot tag pose** in **Tools → Field scan** or **Scan AprilTags** in **Settings**. Valid Hub mounts take precedence while connected. For offline use, open **Tools → Robot & AprilTags** and choose **Add AprilTag**. Enter the ID, black edge length, height above the floor, right and forward offsets in millimetres, and printed top yaw in degrees (positive left).

The phone composes robot position, heading, and reprojection RMS from a valid GPS camera pose and a unique matching tag detection in the same exposure, using the active tag mount. GPS and AprilTag use independent detectors. The scanner uses its own built-in field geometry and works without a Hub connection. **Send pose** and **Share live pose** transmit the robot reference alongside the camera pose over Wi-Fi or USB. A surveyed field and measured tag mount are needed to validate live accuracy.

### Tripod Scan & Lock GPS

1. Open **Tools → Field scan**, place the iPhone on a tripod facing stock VEX GPS wall strips at the selected camera resolution, and tap **Scan & Lock GPS**.
2. During calibration, AprilTag detection stays off while the calibrator collects valid calibrated GPS observations over time (at least 8 samples spaced at least 50 ms apart across at least 0.75 s) using sample mean, orthonormalized mean camera basis, and Bessel-corrected spread. Moving the camera, jumping pose, or changing resolution, orientation, intrinsics, or field map resets the calibration window. **Cancel** returns to live GPS preview.
3. Once converged, the app locks the camera pose, turns GPS analysis off, and automatically switches to AprilTag tracking (running `fieldLuma` in the same Metal command buffer when rotation or range conversion is needed) without changing the persisted **Scan AprilTags** standby setting. If paired with Hub, it automatically starts streaming timestamped locked camera poses and same-exposure robot references over the existing `POST /v1/cameras/{id}/poses` live stream.
4. Any camera rotation past 1.5° (from CoreMotion device motion using `.xArbitraryZVertical`, no magnetometer), format/resolution reconfiguration, orientation change, material intrinsics shift, sustained loss of intrinsics, field map change, capture interruption, or backgrounding immediately invalidates the lock, stops streaming, discards pending poses, and blocks stale frames. Tap **Re-scan** or **Re-scan & Lock GPS** to recalibrate.
5. **Notes:** RGB-D / LiDAR / ARKit depth capture does **not** exist in `ios/`. Pure slow tripod translation without rotation is not detectable from CoreMotion alone once GPS is off; re-scan if you move the tripod without rotating it. On devices or simulators without CoreMotion device motion, the UI notes that motion monitoring is unavailable while configuration/session invalidation remains active.

## Open in Xcode

Open the project from the repository root.

```sh
open "ios/Ozton Hub.xcodeproj"
```

In Xcode, select the **Ozton Hub** scheme, choose an installed **iPhone simulator**, and press **Run**. The app opens to the **Tools** tab. Use the simulator to inspect the interface. Live camera capture and intrinsics require a physical iPhone.

## Approve a desktop MCP connection

In desktop Hub, start a private HTTPS listener under **Devices → Tracking**.
Enable **Settings → Agent & MCP → iPhone approvals** only if every device
with that pairing is trusted to grant workspace access. New pairings start
with approvals off. Use **Stop and forget** if a pairing was shared.

Keep the paired app active and open **Hub**. The tab badge counts pending
connections. Check the requested access and the self-reported client name.
Choose **Deny** or confirm **Allow** within 60 seconds. The first answer
from desktop or phone wins. Access lasts until that connection closes,
including when projects change. Turning off iPhone approvals stops new
phone decisions and leaves approved connections running.

The phone must be able to reach the paired address. A Hub paired on
Tailscale can work away from the local network. There are no push alerts.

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

xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Debug \
  -destination 'platform=iOS Simulator,name=iPhone 16' test
```

## Notes & Limitations

- `Info.plist` sets `NSAllowsArbitraryLoads = true` because ATS has no CIDR exception for Tailscale `100.64.0.0/10` plaintext HTTP links; `CompanionProtocol.normalizeBaseURL` enforces the exact loopback/numeric-Tailscale plaintext restriction before any request is issued.
- Verify actual 4K120 delivery, lighting and thermal behavior, and pose accuracy on a physical iPhone with a surveyed field and tag mount. USB tethering and Wi-Fi each require a route to the paired Hub listener.
