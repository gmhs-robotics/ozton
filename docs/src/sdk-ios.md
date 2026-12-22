# Ozton Hub (iOS)

**Ozton Hub (iOS)** lives in `ios/` and is built with SwiftUI and Metal (`Ozton Hub.xcodeproj`). It gives teams a portable, offline-first field scanner and optional camera companion for the desktop Hub.

## What it does

- **Offline Metal GPS field scan** (**Tools → Field scan**): reads stock VEX GPS wall strips on the GPU using the bundled field map (`hub/ozton-hub/companion/field-map/v1.json`, `ozton-vex-gps` revision 1) and live per-frame AVFoundation intrinsics. Solid lines mark observed GPS sections. Dashed lines show the full mapped outline of identified strips and the optional field boundary.
- **Independent robot AprilTags**: detects `tag36h11` markers (IDs 200–255) separately from field pose so chassis tags never corrupt camera localization.
- **Stationary tripod robot reference**. Mount a horizontal, up-facing `tag36h11` on the chassis. The iPhone verifies a stationary two-wall GPS lock for half a second and fits the robot origin and heading on the GPU. The robot observation carries its exposure timestamp.
- **Capture**. **Settings → Camera Capture** lets you choose a supported calibrated wide-camera mode. Auto prefers 3840×2160 at 120 fps when supported. The selected resolution stays fixed during the scan. The scanner reports delivery limits and shows the capture and analysis rates separately.
- **Live preview**. The scanner holds the latest overlay for 100 ms or two analysis intervals, whichever is longer, with a 500 ms limit after capture. Publishing still requires a fresh fix.
- **Private Hub connection**. Scan the desktop Hub’s pairing QR over Wi-Fi, USB tethering, or Tailscale. Manual pairing is available when the camera is unavailable. Pairing tokens stay in memory, and the app blocks redirects. See [Pair an iPhone](sdk-hub.md#pair-an-iphone).
- **Pose sharing**. **Send pose** publishes one calibrated fix. **Share live pose** batches fresh fixes from the scanner and includes robot pose when the tripod has a lock. Enable **Upload camera previews** for same-exposure JPEG previews at up to five frames per second, capped at 1280 pixels and 1 MiB per frame.
- **Diagnostics**. The paired app sends scanner and capture rate summaries to the desktop Hub journal automatically. Developer builds also offer bounded local per-frame diagnostics. See `ios/DIAGNOSTICS.md`.

## Using the tripod reference

1. Place the iPhone on a tripod seeing at least two stock GPS wall strips.
2. Open **Tools → Field scan → Set up tag**. Use the paired project's tag survey or enter the measurements manually.
   - Tag ID (`200`–`255`)
   - Outer black border size (m)
   - Height above the floor (m)
   - Center offsets right and forward of the robot origin (m)
   - Direction of the printed top edge relative to robot forward (degrees, positive left)
3. Tap **Lock tripod** and leave the phone still until GPS verifies the mount.

If the camera moves, orientation or intrinsics change, tag measurements are edited, or Field scan closes, the lock invalidates automatically and pauses robot output until you re-lock.

## Opening and testing in Xcode

From a checkout of `main` on macOS (Xcode 27.2+ with Metal Toolchain):

```sh
open "ios/Ozton Hub.xcodeproj"
```

To install a development build, select the **Ozton Hub** scheme, choose your connected iPhone, configure a development team in **Signing & Capabilities**, and click **Run**. Once the app is installed, it can pair with Hub on any reachable supported computer. The computer running Hub can be different from the one running Xcode.

Build for the generic iOS Simulator:

```sh
xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Debug \
  -destination 'generic/platform=iOS Simulator' build

xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Release \
  -destination 'generic/platform=iOS Simulator' build
```

Run tests against an installed iPhone simulator (replace `SIMULATOR_ID` from `-showdestinations`):

```sh
xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -showdestinations

xcodebuild -project "ios/Ozton Hub.xcodeproj" \
  -scheme "Ozton Hub" -configuration Debug \
  -destination 'platform=iOS Simulator,id=SIMULATOR_ID' test
```

Simulator tests cover protocol serialization, Metal detection on fixtures, tripod state transitions, and diagnostics. Verify actual capture cadence, lighting, thermal behavior, tethering, and surveyed pose accuracy on the intended iPhone.

For full protocol details, see `hub/ozton-hub/companion/v1/README.md` and `ios/README.md`.
