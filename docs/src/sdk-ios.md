# Ozton Hub (iOS)

**Ozton Hub (iOS)** lives in `ios/` and is built with SwiftUI and Metal (`Ozton Hub.xcodeproj`). It gives teams a portable, offline-first field scanner and optional camera companion for the desktop Hub.

## What it does

- **Offline Metal GPS field scan** (**Tools → Field scan**): reads stock VEX GPS wall strips on the GPU using the bundled field map (`hub/ozton-hub/companion/field-map/v1.json`, `ozton-vex-gps` revision 1) and live per-frame AVFoundation intrinsics. Solid outlines mark observed GPS strips; dashed lines mark the inferred field boundary.
- **Independent robot AprilTags**: detects `tag36h11` markers (IDs 200–255) separately from field pose so chassis tags never corrupt camera localization.
- **Stationary tripod robot reference**: mounts a horizontal, up-facing `tag36h11` marker on the chassis, verifies a stationary two-wall GPS lock for half a second using synchronized presentation timestamps (`CameraExposureClock`), and fits the robot origin and heading on the GPU (`TripodRobotPose.metal`). A shared `TripodReferenceGate` consumes each observation only after its paired JPEG succeeds.
- **Private Hub connection**: plaintext `http://` is restricted strictly to loopback or numeric Tailscale ranges (`100.64.0.0/10`, `fd7a:115c:a1e0::/48`); `https://` uses normal TLS validation. All HTTP redirects are blocked, and pairing tokens stay ephemeral in memory only.
- **One-shot & streaming uploads**: send a single calibrated frame + pose (**Send pose**), or stream upright JPEGs (`<= 1280 px`, `<= 1 MiB`) at up to 5 fps with optional paired `robot_reference` payloads.
- **Offline diagnostics export**: opt-in bounded JSONL per-frame records (timing, Metal counters, decode/rejection reasons, overlay flags — zero images or tokens) in **Settings → Diagnostics**. See `ios/DIAGNOSTICS.md`.

## Using the tripod reference

1. Place the iPhone on a tripod seeing at least two stock GPS wall strips.
2. Open **Tools → Field scan → Set up tag** and enter:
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

> **Note:** Simulator tests validate protocol serialization, Metal shaders on synthetic/fixture images, tripod state transitions, and diagnostics export. Live camera intrinsics, capture latency, lens distortion, thermal behavior, and surveyed field accuracy still require a physical iPhone.

For full protocol details, see `hub/ozton-hub/companion/v1/README.md` and `ios/README.md`.
