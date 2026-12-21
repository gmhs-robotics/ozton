# Field sessions verification

## NixOS laptop and iPhone Simulator pairing

At `7a09faab91af605cb8939992c965383b330dc3ae`, the laptop built the release Hub and CLI with locked dependencies. An isolated listener using the production Rust TLS and HTTP implementation presented the expected certificate fingerprint and returned HTTP 401 for a local status request without a bearer token.

The Xcode 27.2 iPhone 18 Pro Simulator ran the targeted Swift pairing test on the same private subnet. Its first status request timed out. The laptop's active firewall had no rule allowing the fixture's test port on Wi-Fi. A follow-up using SSH forwarding ended on the laptop's forwarding policy before reaching the listener. Both attempts ran without skips and produced no pose recordings or diagnostic journal entries. The fixtures stopped after verification.

Direct pairing still needs a run with the laptop's scoped Wi-Fi rule active at the chosen Hub port. USB tethering, camera cadence and temperature, and surveyed field and robot pose accuracy need a physical iPhone.

## Pose-only recording throughput

The NixOS Hub development build recorded 2,400 synthetic exposures with a robot reference per exposure. Exposure timestamps were spaced at 120 Hz. A persistent, authenticated loopback HTTP connection sent each run at full speed with one request in flight. The table reports medians of three runs. Request bytes include HTTP headers and JSON.

| Poses per request | Requests | Ingestion time | Request bytes |
| ---: | ---: | ---: | ---: |
| 1 | 2,400 | 547 ms | 1,299,693 |
| 6 | 400 | 200 ms | 908,093 |
| 16 | 150 | 159 ms | 858,993 |

All runs recorded all 2,400 observations in both streams with exact exposure timestamps. Each recording occupied about 614 kB. The companion tests also verify that a rejected batch leaves the recording unchanged and that paired HTTPS writes a valid recording. Measured capture cadence, application throughput, and sustained heat require a physical iPhone.

## NixOS build

From the repository root:

```sh
nix develop .#sim -c cargo check --workspace --all-targets --locked
nix develop .#sim -c cargo check --workspace --all-targets --locked --features ozton/logging
nix develop .#hub -c cargo test --manifest-path hub/Cargo.toml --locked -p ozton-hub -p ozton-analysis -p ozton-robot -p ozton-v5
nix develop .#hub -c cargo build --release --manifest-path hub/Cargo.toml --locked -p ozton-hub
nix develop .#hub -c cargo clippy --manifest-path hub/Cargo.toml --locked -p ozton-hub --all-targets --no-deps
```

Both workspace checks and the Hub release build passed. The SDK run passed 32 tests, including synthetic USB frames compared byte-for-byte with an SD recording, independent replay cursors, simulator capture through the last frame, two independent camera publishers, exact JPEG-to-pose pairing, and projection of off-center intrinsics and camera roll. Hub-only Clippy passed with existing warnings. Dependency-wide Clippy stops on the existing `collapsible_if` denial in `hub/ozton-v5/src/radio.rs`. Workspace-wide rustfmt reports existing formatting differences. The local CLI also passed `capabilities`, JSON-line `serve`, MCP initialization and tool listing over stdio, and `description-read` against the checked-in robot fixture. Hosted CI has yet to run for this local branch.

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

The earlier CPU reference independently identified strips #1 and #2 in both photographs. For strip #2 it matched all 122 decoded columns in each image. The guided reference also passed the three checks on each photograph. The Metal inspector identifies strips #1 and #2 and reports **No fix** for both photos because the fixture supplies no intrinsics. The originals are outside the repository.

## Earlier iOS Simulator baseline

The companion passed 38 tests with Xcode 27.2 (27B52) on an iPhone 17 simulator running iOS 27.2. The tests covered the shared v1 fixtures, private connection and redirect handling, optical strip recognition in the two sample photos, a synthetic calibrated strip-to-pose case, off-center camera intrinsics after rotation, and the upload order when a paired pose request is delayed. The generic iOS Simulator Release build also passed. The first-run review repeated both checks in a clean Mac checkout of integrated revision `65996706018be9885eddfbb2a04637c53e2df172`. The test command used the repository fixtures with the fixture override unset. The [iOS README](../../../ios/README.md) lists the bundle transfer, Xcode launch, and test commands.

Known camera intrinsics and a surveyed reference are needed to measure field pose accuracy. Physical iPhone camera intrinsics, orientation, live localization latency, and comparison against an actual robot remain unverified.

## Reproduce a local camera request

Open **Companion** in the Field workspace's **Sessions** list, start the listener on `127.0.0.1:8710`, and copy the pairing token. From the repository root in Bash:

```sh
read -rs -p 'Pairing token: ' ozton_pairing_token
printf '\n'
printf 'header = "Authorization: Bearer %s"\n' "$ozton_pairing_token" |
  curl --fail --silent --show-error --config - \
    -H 'Content-Type: image/jpeg' -H 'X-Ozton-Sequence: 1' \
    --data-binary @hub/ozton-hub/companion/v1/frame.jpg \
    http://127.0.0.1:8710/v1/cameras/smoke/frame
printf 'header = "Authorization: Bearer %s"\n' "$ozton_pairing_token" |
  curl --fail --silent --show-error --config - \
    -H 'Content-Type: application/json' \
    --data-binary "$(jq -c '{poses: [. + {capture_time_unix_us: 1, field_map: .projection.field_map}]}' hub/ozton-hub/companion/v1/projection.json)" \
    http://127.0.0.1:8710/v1/cameras/smoke/poses
printf 'header = "Authorization: Bearer %s"\n' "$ozton_pairing_token" |
  curl --fail --silent --show-error --config - http://127.0.0.1:8710/v1/status
unset ozton_pairing_token
```

Open **smoke** in the Companion menu within 30 seconds. The fixture uses a synthetic camera pose for the comparison. To repeat the request, increase the JPEG sequence, pose sequence, `capture_time_unix_us`, and `frame_sequence`, or choose a new camera ID. Stop the listener when finished. See the [v1 contract](v1/README.md) for the pose format and expected responses.

## Practice field map revision 1

The release Hub at `bfda3c8ebee9259636950a854643329d434c63ab` launched with a clean profile on NixOS under Xvfb. Its loopback listener accepted the synthetic JPEG and projection with map `ozton-vex-practice` revision 1. The CAD showed the matching perspective and practice tags. Dragging the CAD switched to manual orbit and the next valid pair preserved that orbit. **Reset view** restored follow mode. A later JPEG without pose briefly showed **Last aligned frame**. After the matched pair expired, fresh video displayed **No fix for current frame**.

A fresh Sol reviewer reran the 20 Hub tests, including the frame, publisher, and map revision checks and projection checks against independent pinhole coordinates. The reviewer found setup text that overstated what the phone could publish. The Hub guide, [iOS setup](../../../ios/README.md), and [map readme](field-map/README.md) now describe that limitation.

The reviewer regenerated the revision 1 practice kit and verified a byte-for-byte match. It had ten US Letter pages. The eight tag images matched the AprilRobotics references cell for cell, and each black border rasterized to 432 × 432 pixels at 72 dpi, or 152.4 × 152.4 mm. The placement page's 100 mm line measured 283.46457 PDF points.

The iOS baseline used the earlier CPU GPS implementation. At that revision its projection omitted the field map revision, so the 3D follow test used the Hub fixture. The linked Mac Sol worker initially reported `gRPC code-mode host timed out waiting for session opening response`. The Mac tool host resumed after the signed Homebrew helper's standard first-launch approval.

## Portable wall tags and field map revision 2

The release Hub launched under Xvfb with a clean NixOS profile and accepted the revision 2 JPEG and pose fixture with HTTP 204. The aligned CAD showed the targets below the GPS strips. Manual orbit survived a new pair, **Reset view** resumed following, and the unmatched update moved from **Last aligned frame** to **No fix for current frame** after the aligned pair expired.

Both locked firmware workspace checks passed, including `logging`. The Hub, analysis, robot and V5 crates passed 34 tests, including 21 Hub tests. The checks cover tag fit under each strip, projection at independent pinhole coordinates, and rejection of the old map revision for camera alignment. Hub Clippy passed with five existing warnings and the local mdBook build passed.

The [revision 2 practice kit](../../../docs/src/assets/ozton-vex-practice-v2.pdf) has ten US Letter pages. At 72 dpi, all eight `tag36h11` targets match the AprilRobotics references cell for cell. Each black border is 432 × 432 pixels with 54 pixels of white margin on each side. The 100 mm ruler is 283.46457 PDF points long. Check actual printer scale and mounted geometry before using the tags as a pose reference.

A fresh Sol reviewer independently checked all eight printed patterns against AprilRobotics source and raster references, verified the print dimensions, and reran all 21 Hub tests. The reviewer confirmed two targets per wall, with each target's white margin clearing the nominal floor and GPS strip by 20.75 mm. The reviewer found no substantive defect in the scoped wall-tag changes.

The native Mac worker used the approved Xcode wrapper with its Apple Metal Toolchain for the implementation below. The earlier sandboxed invocation could not resolve that toolchain. The native worker confirmed the installed toolchain through the approved scope.

## Calibrated mixed optical fixture

The [mixed optical fixture](fixtures/README.md) adds a 1280 × 720 JPEG and independently projected reference coordinates for two GPS strips and two complete `tag36h11` wall targets. The Hub regression reprojects the map geometry using the fixture's camera model, checks the landmark corners within 0.01 pixel, and samples cell centers from the decoded JPEG. Two more targets are partially outside the frame. The selected NixOS SDK suite passed 35 tests, including 22 Hub tests, at `fd205f03e2ea6659b1522109d658aa9f8f39ad7f`.

The release Hub launched under Xvfb from a fresh profile and accepted the JPEG followed by its reference pose on loopback. Both requests returned 204. The camera tab entered **Following camera**, the same strips and tags lined up in the CAD view, and the inspector showed revision 2 and the reference position. This Hub run used the fixture's independently projected reference pose.

## Native Metal camera path

The native implementation at `8ccb9edfdb85ec6d8426dc4a1dd313e81cab7618` passed 44 tests in Debug and Release with Xcode 27.2 (27B52) on the iPhone 17 simulator running iOS 27.2. The Metal test dispatched luminance, GPS and AprilTag detection, landmark selection, and pose fitting on the Apple iOS simulator GPU. It found GPS strips 1 and 2 and wall tags 101 and 102. The fit used 16 corners and recovered a position of `(-1.350152, 1.250343, 0.949203)` m against the reference `(-1.35, 1.25, 0.95)` m, with 0.214 px RMS reprojection error. One Release run measured 3.46 ms of GPU command time on that Mac simulator. The test also recognized the two GPS strips in each supplied photo and correctly withheld pose without intrinsics.

The tests cover capture-specific JPEG and outline association, JPEG-before-pose upload order, withholding fixes for invalid inputs, and separate robot tag detection. Robot tags can be outlined without contributing to the camera solve. CAD mount authoring and robot pose alignment from tags remain pending.

An independent Sol review reran all 22 Hub tests, checked that the pose and outlines stay associated with their JPEG, and traced the Metal dispatches and map identity through to the Hub. The reviewer exported the practice kit again and matched the checked-in PDF byte for byte (SHA-256 `ec487b3e56749c008903dd73972d93515adfda7b32641905846b7bcb44a65eee`).

Physical iPhone signing and deployment, AVFoundation intrinsics from a real camera, handheld capture and GPU timing, and accuracy against a surveyed field remain unverified. Check the ruler and map measurements on the actual field before field testing. Use repeatable upright captures of surveyed tags to check live intrinsics, orientation, and pixel alignment.

## Integrated Metal pose and Hub follow

At `de4fb59400d8452e7ddf26d8cfcfda9fd2989f14`, both locked Linux workspace checks passed, including `logging`, along with 35 selected SDK tests and the release Hub build. On the iPhone 17 simulator, Xcode 27.2 passed all 44 tests in Debug and Release using the checked-in optical fixture and both private GPS photos. The unsigned generic iOS Release build passed. An independent reviewer verified the GPU basis, frame sequence, map identity, and exclusion of robot tags from camera pose, reran 22 Hub tests, and reproduced the practice PDF byte for byte.

The release Hub accepted the shared JPEG at sequence 42 and the iPhone simulator’s actual Metal pose over loopback. Both requests returned HTTP 204. The Hub aligned the same GPS strips and wall tags in read-only **Following camera** mode. Dragging held **Manual view** across the next pair, **Reset view** restored follow, and a fresh JPEG without a pose showed **No fix** after the matched pair expired.

The simulator launch at this revision showed a default URL of `http://127.0.0.1:8080`. The Hub listener defaults to port 8710, and an iPhone needs the desktop’s mesh URL. The setup follow-up leaves the URL empty for new installs, remembers the last successful URL, and points users to the Hub’s **Companion** menu for the URL and pairing token. Physical signing, capture, and field testing were outside this verification.
