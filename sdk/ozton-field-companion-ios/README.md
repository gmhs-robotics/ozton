# Ozton Field Companion (iOS)

Native SwiftUI companion app for **Ozton Field Companion protocol v1** (`sdk/ozton-hub/companion/v1/`).

## Features

- **Private Hub connection**: Paste a loopback (`http://127.0.0.1:8080`) or private Tailscale Hub URL and ephemeral pairing token.
- **Read-only status & sessions**: Calls `GET /v1/status` with `Authorization: Bearer <token>`, polls at most once per second while active, ignores additive JSON fields, and displays `usb`, `replay`, `simulation`, `camera`, and unknown future session kinds. No robot controls are exposed.
- **Opt-in camera publisher**: Camera capture never starts automatically. On explicit Start, allocates a fresh lowercased UUID, shows an upright `AVCaptureVideoPreviewLayer`, renders upright orientation-corrected JPEGs bounded to `<= 1280` pixels per side and `<= 1 MiB`, and uploads sequentially to `POST /v1/cameras/{id}/frame` with `X-Ozton-Sequence` starting at `1` (target 5 fps, short timeout, discards frames while an upload is in flight, never retries old frames).
- **Lifecycle & error handling**:
  - Simulator and camera-less devices display an explicit unavailable state while Hub status/sessions stay usable.
  - Permission denied/restricted states explain how to enable access and link to iOS Settings when denied.
  - Publishing stops automatically on Stop, Disconnect, backgrounding (`scenePhase != .active`), capture interruption/runtime error, `401`/`403` authorization rejection, and `409` stale sequence.
  - Transient `429` capacity, 5xx, and network errors are surfaced without retrying old frames.
- **Pose upload omitted**: `PoseObservation` and `CompanionClient.uploadPose` are implemented and contract-tested against `pose.json`, but live pose publishing is disabled in this build because validated field alignment is not available.

## Privacy & Transport Notes

- The pairing token is stored **in memory only** (never persisted to `UserDefaults`, Keychain, caches, or logs) and is redacted in `CompanionConfiguration.description` / `debugDescription` and all error messages. Only the non-secret Hub URL is saved in `UserDefaults`.
- HTTP requests use `URLSessionConfiguration.ephemeral` with `urlCache = nil`, cookies disabled, and `.reloadIgnoringLocalCacheData`.
- `Info.plist` sets `NSAllowsArbitraryLoads = true` because protocol v1 carries HTTP inside private Tailscale mesh links (e.g., `http://100.x.y.z:...` or `http://*.ts.net:...`), which Apple's App Transport Security does not classify as local networking.

## Setup & Shared Fixtures

Open `sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj` in Xcode (iOS 17.0+, Swift 6 strict concurrency).

Unit tests load the shared protocol v1 fixtures (`status.json`, `pose.json`, `frame.jpg`) without duplicating them:

1. When integrated into the repository alongside `sdk/ozton-hub/companion/v1/`, `FixtureLoader` resolves them automatically relative to `#filePath`.
2. In a detached worktree without `sdk/ozton-hub/companion/v1/`, set `TEST_RUNNER_OZTON_COMPANION_FIXTURES_DIR` to the handoff copy directory.

## Verification

Build for generic iOS Simulator:

```bash
xcodebuild \
  -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion \
  -configuration Debug \
  -destination 'generic/platform=iOS Simulator' \
  build
```

Run unit tests on an available simulator (integrated repo):

```bash
xcodebuild \
  -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion \
  -configuration Debug \
  -destination 'platform=iOS Simulator,name=iPhone 17,OS=27.2' \
  test
```

Run unit tests from a detached worktree using the handoff fixture copy:

```bash
TEST_RUNNER_OZTON_COMPANION_FIXTURES_DIR="$HOME/Developer/ozton-field-companion-contract-v1/sdk/ozton-hub/companion/v1" \
xcodebuild \
  -project sdk/ozton-field-companion-ios/OztonFieldCompanion.xcodeproj \
  -scheme OztonFieldCompanion \
  -configuration Debug \
  -destination 'platform=iOS Simulator,name=iPhone 17,OS=27.2' \
  test
```

## Limitations

- Physical camera capture, real-device orientation rotation (`videoRotationAngle = 90` assumes portrait upright), Tailscale link connectivity, and end-to-end Hub interoperability were **not** verified in this build (simulator-only build and unit tests).
- No field calibration or pose alignment is included; pose upload remains disabled.
- Dynamic rotation tracking (`AVCaptureDevice.RotationCoordinator`) is deferred until physical device testing.
