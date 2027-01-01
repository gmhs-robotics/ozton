# Ozton for iPhone

Ozton is a SwiftUI companion for the desktop Hub. Scan the field offline with Metal, or pair with Hub to watch sessions, inspect simulation results, print project tags, and share poses. See the [companion protocol](../hub/ozton-hub/companion/v1/README.md) for wire formats.

## Appearance and settings

**Settings → Appearance** previews the desktop Ozton and Catppuccin palettes offline. System follows iOS, with separate choices for Ozton accents and Catppuccin dark variants. Length units apply to camera and robot position readouts. Capture mode, inferred boundary, telemetry overlay, and AprilTag detection persist. Reset preferences retains local mounts and Hub pairing.

Run `cargo xtask themes` after editing either built-in desktop theme in `hub/ozton-hub/themes/`. CI checks the generated Swift colors with `cargo xtask themes --check`.

## Features

- **Private Hub connection**
  - Plaintext `http://` is restricted strictly to loopback (`localhost`, `127.0.0.0/8`, `::1`) or numeric Tailscale ranges (`100.64.0.0/10`, `fd7a:115c:a1e0::/48`). `https://` remains permitted under normal TLS validation.
  - Choose **Hub → Connect to Hub → Scan pairing QR** to connect to the desktop listener. **Manual pairing** accepts the URL, pairing token, and certificate fingerprint when camera access is unavailable. For Wi-Fi, USB tethering, or a pinned Tailscale connection, the fingerprint is scoped to the exact HTTPS origin.
  - All HTTP redirects are blocked (`CompanionSessionDelegate`) so pairing tokens and pose payloads are never forwarded.
  - The device-only Keychain holds the installation’s camera ID and one credential per pinned HTTPS origin. The app migrates the previous single entry. Successful pairing replaces only the matching origin. Unpinned connections last only for the session.
  - **Saved Hubs** selects which desktop supplies sessions, robot tags, controls and approvals. The last successful selection opens on launch. While Ozton is active, other saved Hubs use independent presence streams with reconnect backoff. Switching Hubs stops pose sharing. **Disconnect** pauses that connection until selected again or the app relaunches. **Forget Hub** deletes just that entry from this phone.
  - On desktop, choose **Pair iPhone** for each device. **Stop listener** keeps the saved phones and stays stopped across launches. **Revoke** removes one phone. **Stop and forget** resets the listener and all credentials, including old shared tokens.
- **Live rendering**. **iPhone 60 FPS mode** is on by default for new and existing HTTPS pairings. Opening a session or worker downloads a compressed display mesh. The app caches the most recent mesh in foreground memory and receives compact pose updates. Metal draws interpolated poses at a target of 60 Hz. Turn this mode off in Hub’s Agent & MCP settings to keep meshes on the desktop. JPEG streaming is also the fallback for oversized models.
- **Robot & AprilTags**. Orbit the loaded Hub assembly. Hub renders and picks surfaces, using the same materials and graphics settings as the desktop. The phone caches up to 48 compressed inspection views in memory (6 MiB total) until the revision changes or the connection ends. No CAD or material library ships with the phone. See [remote views](../hub/ozton-hub/companion/v1/README.md#robot-views). Measure between surfaces, place top and vertical tags and share coordinates. Local edits and project mounts are separate. The scanner prefers project mounts when available. The app reads the previous single local mount as a one-item list.
- **Remote monitoring**. The foreground app streams status and live 3D views over the paired connection, including Tailscale. **Hub → Watch sessions** follows simulations, replays, USB and camera tracking. **Simulation jobs** shows workers, leaderboard and finished seeds. Enable **iPhone playback and jobs** separately under **Settings → Agent & MCP** to allow all paired phones to play, pause, step and seek shared replays or cancel jobs. The app uses polling with older servers.
- **Pose sharing**. The phone analyzes the camera locally. **Send pose** posts a fresh calibrated fix. **Share live pose** sends timestamped fixes in ordered batches of up to 16 via `POST /v1/cameras/{id}/poses`, with no camera frames. Up to 16 completed analyses can wait for the UI. The sender buffers at most 32 pending poses and sheds the oldest on pressure. Only one pose request is in flight. A batch starting with a robot fix is ready immediately. Camera-only fixes can wait up to 50 ms for more samples. A transient failure gets one retry while the original poses and any robot references are still fresh. Sustained connection loss can leave gaps in the recording. Manual and continuous poses share one camera ID and an increasing sequence per Hub across scans. A reconnect resumes from the last sequence reported by Hub.
- **Offline field scan**. Open **Tools → Field scan** and grant camera access. Solid lines mark observed GPS sections. With a valid camera pose, dashed lines show the full mapped outline of each identified strip and the optional field boundary. Optional robot AprilTag outlines are mint.
- **Diagnostics**. The paired app sends scanner lifecycle and capture rate summaries automatically to the Hub journal. Developer builds can collect bounded local per-frame data. See [DIAGNOSTICS.md](DIAGNOSTICS.md).
- **Separated Metal vision pipelines**. Portable VEX GPS perimeter dimensions and Manchester LFSR sequence use typed Swift constants generated from the [shared field map](../crates/ozton-game/catalog/vision.md) (`Vision/FieldMap.generated.swift`, protocol identity `ozton-vex-gps` revision 1). Shared upright luminance preparation (`Vision/Shared/`) stores `.r8Unorm` luma and reads upright full-range `420f` camera planes directly without copying. GPS detection, local contrast-adaptive strip verification, and pose fitting run in `Vision/GPS/`. AprilTag (`tag36h11`, IDs 200–255 from AprilRobotics v3.4.5 with bundled upstream license) lives independently in `Vision/AprilTag/` and stays unloaded in standby until enabled.
- **Camera capture**. **Settings → Camera → Auto** prefers calibrated 1920×1080 at 60 fps, then 1080p30. Manual modes, including 4K and 120 fps where supported, persist across launches. Choose 4K if distant tags or strips are too small at 1080p. The scanner keeps the selected resolution and target frame rate fixed throughout the scan and favors native full-range luma. The solver rotates luminance and intrinsics together. A busy scanner skips new frames and reports delivered and analyzed rates separately.

## Pose acceptance

- GPS candidates require at least 22 decoded Manchester columns, at most two disagreements, and a three-bit margin over the next map match.
- A uniquely decoded partial strip can contribute geometric constraints. The solver checks the available observations against a shared pose and rejects ambiguous or poorly constrained fits. Mapped strip extensions are drawn from the solved pose and add no correspondences. A clearly outlined strip can appear before the scanner has enough evidence to report position and heading.
- After fitting a pose, the scanner checks all four walls with a bounded local black/white brightness reference model in strip coordinates, normalizing contrast against local separation/noise and rejecting clipped or low-separation cells as erasures. A distinctive 30-column window can recover span continuity across a few unreadable columns, and already-established phase extends outward only into directly measured adjacent columns with verified edge transitions. Only measured junctions from directly observed neighboring columns contribute to the fit.
- AprilTag detection checks the full upright image for edges each frame. Metal groups tiles containing candidate edges before tracing contours and reads the 36 payload cells once per decode for all four rotations. A wider brightness transition can seed a motion-blurred border. Corner refinement retries weak gradients across a wider span. The tag ID and rotation must agree before and after refinement. Distinct copies of one ID are rejected. The scanner leaves exposure under camera control.
- Missing or invalid intrinsics, insufficient or conflicting geometry, and Metal failures produce **No fix**. Each frame is evaluated independently. During a detector miss, the preview can hold the last result for 100 ms from presentation, or two analysis intervals at slower rates, with a 500 ms limit after capture. Upload and robot pose composition still require a valid current exposure.

## On-phone robot tag pose

In desktop **Robot → Tracking**, set the tag ID, black edge length, center position and orientation, then save the project. On iPhone, open **Tools → Print tags** to print at actual size. Measure the black square and keep the white margin intact. For side or rear tags, mount the printed top straight up.

While connected, valid Hub mounts take precedence. For offline use, add a mount or copy a project mount in **Tools → Robot & AprilTags**. Check accuracy against surveyed field positions and measured mounts.

The scanner intersects all four corners with their surveyed heights, then refines position and yaw against the measured image corners. It keeps the tag size and mount geometry fixed. The fit must stay within 10% of the edge length in the field plane and 2.5 pixels RMS in the image. The best visible tag can change between exposures. A missed fit leaves that exposure without a robot reference.

For a tripod, use **Scan & Lock GPS** below. For a moving camera, enable **Robot tag pose** in **Tools → Field scan** or **Scan AprilTags** in **Settings**. Moving-camera tracking needs a GPS fix and a configured tag in the same exposure. **Send pose** and **Share live pose** include the robot reference when available. AprilTag scanning defaults to off to avoid GPU work during GPS-only scanning.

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

## Approve a one-time local IPC connection

These prompts cover direct local IPC requests. HTTP MCP clients pair once in the desktop’s **Settings → Agent & MCP** and reuse a key. The phone cannot create or revoke keys.

In desktop Hub, start a private HTTPS listener under **Devices → iPhone**.
Enable **Settings → Agent & MCP → iPhone approvals** only if every device
paired to the listener is trusted to grant workspace access. New listeners start
with approvals off. These permissions apply to every paired phone.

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
  -destination 'platform=iOS Simulator,name=iPhone 18 Pro,OS=latest' test
```

## Notes & Limitations

- `Info.plist` sets `NSAllowsArbitraryLoads = true` because ATS has no CIDR exception for Tailscale `100.64.0.0/10` plaintext HTTP links; `CompanionProtocol.normalizeBaseURL` enforces the exact loopback/numeric-Tailscale plaintext restriction before any request is issued.
- Verify sustained delivery, lighting, thermal behavior, and pose accuracy on a physical iPhone with a surveyed field and tag mount. USB tethering and Wi-Fi each require a route to the paired Hub listener.
