# Field sessions verification

## NixOS build

From the repository root:

```sh
nix develop .#sim -c cargo check --workspace --all-targets --locked
nix develop .#sim -c cargo check --workspace --all-targets --locked --features ozton/logging
nix develop .#hub -c cargo test --manifest-path sdk/Cargo.toml --locked -p ozton-hub -p ozton-analysis -p ozton-robot -p ozton-v5
nix develop .#hub -c cargo build --release --manifest-path sdk/Cargo.toml --locked -p ozton-hub
nix develop .#hub -c cargo clippy --manifest-path sdk/Cargo.toml --locked -p ozton-hub --all-targets --no-deps
```

Both workspace checks and the Hub release build passed. The SDK run passed 32 tests, including synthetic USB frames compared byte-for-byte with an SD recording, independent replay cursors, simulator capture through the last frame, two independent camera publishers, exact JPEG-to-pose pairing, and projection of off-center intrinsics and camera roll. Hub-only Clippy passed with existing warnings. Dependency-wide Clippy stops on the existing `collapsible_if` denial in `sdk/ozton-v5/src/radio.rs`. Workspace-wide rustfmt reports existing formatting differences. The local CLI also passed `capabilities`, JSON-line `serve`, MCP initialization and tool listing over stdio, and `description-read` against the checked-in robot fixture. Hosted CI has yet to run for this local branch.

The documentation built with mdBook 0.5.3.

## Desktop and private transport

The first-run review launched `nix run .#hub` on a 1440×900 Xvfb display with an empty profile. The previous 1600×1000 window clipped the session controls. The 1280×720 default showed the launcher and Field controls at once without resizing. **Field sessions** opened the project-free workspace and **Projects** returned to the launcher. A second launch opened the two synthetic replays from command-line paths. With **Tile** enabled, playing `replay-b.log` advanced its own cursor while `replay-a.log` stayed at 0.00 seconds.

On NixOS under Xvfb, the release Hub tiled two synthetic replay logs with two JPEG camera tabs. Each log contained a registration and a distinct five-second pose track encoded with the current diagnostics wire writer. Playing one replay left the other at 0.00 seconds. The camera inspector showed the fixture pose and marked it stale when updates stopped. Two Clawbot simulations ran concurrently in another smoke test. Their separate capture files decoded to 5,297 and 5,379 rows with zero decoder errors. The Hub displayed each simulation’s own clock and virtual Brain screen.

The revised Field workspace displayed both supplied photographs as separate camera sources beside the two replay logs. Both JPEG requests returned 204. Hiding the sidebar and timeline expanded both replay viewports in tiled mode.

The release Hub opened the bundled Clawbot CAD with setup markers in the Robot workspace. The Field toggle added the field for context. The synthetic calibrated camera fixture opened a side-by-side view with synchronized JPEG and field CAD. Orbiting switched to manual control and held the manual angle across the next valid frame. Reset view restored the calibrated projection. When the publisher stopped, both panes held the last matched pair and showed it as stale.

The loopback listener accepted both JPEG publishers and rejected an unauthenticated status request. The release build then bound to the NixOS host’s Tailscale IPv4. An authenticated request from the Mac returned the open Hub sessions, an unauthenticated request returned 401, and stopping the listener closed the port.

## Optical GPS photo references

The original private `IMG_3898.jpg` and `IMG_3899.jpg` show two adjacent Override field walls. Independent luminance sampling of the complementary rows matched three code windows in both images against the Hub CAD strip generator. Columns are zero-based from the start of each strip.

| Visible strip | First matching column | Consecutive columns matched |
| --- | ---: | ---: |
| #1, left wall | 15 | 30 |
| #2, right wall near the far corner | 10 | 40 |
| #2, right wall toward the near corner | 78 | 38 |

The native companion independently identified strips #1 and #2 in both photographs. For strip #2 it matched all 122 decoded columns in each image. The guided recognizer also passed the three checks on each photograph. Both photos produced the companion's **Uncalibrated** result, with pose publishing withheld. The originals are outside the repository.

## iOS Simulator

The companion passed 38 tests with Xcode 27.2 (27B52) on an iPhone 17 simulator running iOS 27.2. The tests covered the shared v1 fixtures, private connection and redirect handling, optical strip recognition in the two sample photos, a synthetic calibrated strip-to-pose case, off-center camera intrinsics after rotation, and the upload order when a paired pose request is delayed. The generic iOS Simulator Release build also passed. The first-run review repeated both checks in a clean Mac checkout of integrated revision `65996706018be9885eddfbb2a04637c53e2df172`. The test command used the repository fixtures with the fixture override unset. The [companion README](../../ozton-field-companion-ios/README.md) lists the bundle transfer, Xcode launch, and test commands.

Known camera intrinsics and a surveyed reference are needed to measure field pose accuracy. Physical iPhone camera intrinsics, orientation, live localization latency, and comparison against an actual robot remain unverified.

## Reproduce a local camera request

Open **Companion** in the Field workspace's **Sessions** list, start the listener on `127.0.0.1:8710`, and copy the pairing token. From the repository root in Bash:

```sh
read -rs -p 'Pairing token: ' ozton_pairing_token
printf '\n'
printf 'header = "Authorization: Bearer %s"\n' "$ozton_pairing_token" |
  curl --fail --silent --show-error --config - \
    -H 'Content-Type: image/jpeg' -H 'X-Ozton-Sequence: 1' \
    --data-binary @sdk/ozton-hub/companion/v1/frame.jpg \
    http://127.0.0.1:8710/v1/cameras/smoke/frame
printf 'header = "Authorization: Bearer %s"\n' "$ozton_pairing_token" |
  curl --fail --silent --show-error --config - \
    -H 'Content-Type: application/json' \
    --data-binary @sdk/ozton-hub/companion/v1/projection.json \
    http://127.0.0.1:8710/v1/cameras/smoke/pose
printf 'header = "Authorization: Bearer %s"\n' "$ozton_pairing_token" |
  curl --fail --silent --show-error --config - http://127.0.0.1:8710/v1/status
unset ozton_pairing_token
```

Open **smoke** in the Companion menu within 30 seconds. The fixture uses a synthetic camera pose for the comparison. To repeat the request, increase the JPEG sequence, pose sequence, and pose's `frame_sequence`, or choose a new camera ID. Stop the listener when finished. See the [v1 contract](v1/README.md) for the pose format and expected responses.

## Practice field map revision 1

The release Hub at `bfda3c8ebee9259636950a854643329d434c63ab` launched with a clean profile on NixOS under Xvfb. Its loopback listener accepted the synthetic JPEG and projection with map `ozton-vex-practice` revision 1. The CAD showed the matching perspective and practice tags. Dragging the CAD switched to manual orbit and the next valid pair preserved that orbit. **Reset view** restored follow mode. A later JPEG without pose briefly showed **Last aligned frame**. After the matched pair expired, fresh video displayed **No fix for current frame**.

A fresh Sol reviewer reran the 20 Hub tests, including the frame, publisher, and map revision checks and projection checks against independent pinhole coordinates. The reviewer found setup text that overstated what the phone could publish. The Hub guide, [iOS setup](../../ozton-field-companion-ios/README.md), and [map readme](field-map/README.md) now describe that limitation.

The reviewer regenerated the [practice tag kit PDF](../../../docs/src/assets/ozton-vex-practice-v1.pdf) and verified a byte-for-byte match. It has ten US Letter pages. The eight tag images match the AprilRobotics references cell for cell, and each black border rasterizes to 432 × 432 pixels at 72 dpi, or 152.4 × 152.4 mm. The placement page's 100 mm line measures 283.46457 PDF points. The physical printer and installed tag locations still need a scale and layout check.

The iOS results above are for the earlier CPU GPS implementation. The linked Mac Sol worker encountered `gRPC code-mode host timed out waiting for session opening response` on both attempts and produced no iOS changes. The current app can publish video and eligible read-only GPS pose. Its projection omits the field map revision, so the current 3D follow evidence uses the synthetic Hub fixture. AprilTag detection, live matching-frame outlines, fused pose on Metal, iPhone signing and live intrinsics, and surveyed field validation remain open.
