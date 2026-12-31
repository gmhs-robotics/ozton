# Ozton Hub iOS scanner diagnostics

## Hub journal

Once paired, the scanner sends lifecycle events and an aggregate of localization, capture, and analysis rates about every five seconds. On the Hub, these events appear in the companion journal. Each authenticated batch contains up to 16 events. The app holds up to 128 pending events for 15 minutes and removes them after the Hub acknowledges their batch. Temporary network and server failures trigger bounded retries. After an app restart, delivery resumes once the same Hub URL, token, and fingerprint have successfully paired again. The local spool contains an opaque pairing identifier and the event data. Events contain no images, credentials, or per-frame data. If an acknowledgment is lost after the Hub writes a batch, retrying can produce duplicate journal entries.

Each five-second window covers one mode (`gps`, `combined` or `tripod`). A mode change starts a new window. For GPS, `field_fixes` counts frames with a newly solved geometric pose. A locked tripod camera contributes zero GPS fixes. A fix loss marks the transition from a valid pose to a frame without one. Moving-camera tracking requires a GPS solve and AprilTag corners from the same exposure. Tripod tracking uses the locked camera pose with current intrinsics and current tag corners.

Scanner summaries also report `gpu_mean_ms` for frames with Metal timings and `thermal_state` at the end of each window. Compare these with capture rate and analysis skips to diagnose sustained slowdowns. Camera system-pressure warnings appear as separate capture events.

A second journal event reports rates before preview coalescing and upload. Compare these fields over the same scene, lighting and thermal state.

| Field | Measurement |
| --- | --- |
| `requested_fps`, `target_fps`, `capture_fps` | Nominal rate of the selected mode, configured rate (including fractional rates), and latest one-second delivery rate from presentation timestamps |
| `analyzed_fps` | Completed analyses per second, including misses |
| `gps_fps`, `tag_fps` | Frames per second with a fresh GPS fix or at least one accepted tag ID, respectively |
| `robot_fps` | Frames per second with a fitted mounted tag and valid exposure timestamp, before publisher admission |
| `analysis_mean_ms`, `exposure_age_p95_ms` | Mean processor time and 95th percentile time from synchronized exposure to analysis completion, excluding frames without a usable timestamp from the percentile |

At 60 fps the frame interval is 16.67 ms. At 30 fps it is 33.33 ms. Check `analysis_skips`, `capture_drops` and valid references alongside latency. A successful camera lock alone says nothing about how often the robot was measured.

## Comparing sustained performance on iPhone

Use a Release build, a fixed tripod, the same lighting, screen brightness and charge state, and a measured mount. Let the phone return to nominal temperature before each run. Compare Auto against the previous manual mode for at least ten minutes per run. Repeat with the farthest expected tag and with the robot moving. Test tripod and moving-camera analysis separately.

Compare the first and last minute of `tag_fps`, `robot_fps`, `exposure_age_p95_ms`, busy skips and thermal state. Check pose error against measured positions and record power with Instruments. Confirm that the selected capture target stays fixed throughout each run.

## Repeating the synthetic benchmark

Run `ScannerVisionTests/testScannerThroughput` in the Ozton Hub test scheme on a Metal-capable simulator. Each `scanner` log line gives the median and maximum processor time for 15 samples after a warm-up, using upright full-range luma at 3840×2160 and at 1920×1080. The smaller image averages each 2×2 block before timing begins. The scenes include a clean strip and tag, short alternating distractors, and nine-pixel vertical motion blur. Each sample checks the expected strip and, where enabled, the mounted tag ID and exposure time. Simulator processing times exclude camera delivery, networking and sustained phone thermal load.

## Developer recording

Launch a Debug build through Xcode with `--record-diagnostics` and open **Tools → Field scan**. Add `--open-field-scan` to enter the scanner automatically. Leaving the scanner flushes the recording. Files stay in `Documents/Diagnostics` in the app container. Each session is capped at 10,000 frames or 8 MiB, and the app retains at most five files. The recorder excludes camera pixels, audio, Hub URLs, and pairing tokens.

## Copying a developer recording over USB

On a Mac with Xcode, list the connected devices to get the paired iPhone's UDID. Use the Bundle Identifier shown in your app target's **Signing & Capabilities** settings to copy `Documents/Diagnostics` from the app container.

```bash
xcrun devicectl list devices

mkdir -p /tmp/ozton-ios-diag
xcrun devicectl device copy from \
  --device 'DEVICE_UDID' \
  --domain-type appDataContainer \
  --domain-identifier 'APP_BUNDLE_ID' \
  --source Documents/Diagnostics \
  --destination /tmp/ozton-ios-diag
```

## Interpreting the JSONL Schema (v1)

Each `.jsonl` file contains one JSON object per line:

1. **`session_header`**: `schema_version`, `app_bundle_id`, `metal_device`, `field_map_id`, `field_map_revision`, `active_tile_cap` (`16384`), `observation_cap` (`8192`), `max_frames`, `max_bytes`.
2. **`frame`** (one per analyzed capture):
   - **Identity & cadence**: `frame_id`, `capture_unix_us`, `frame_gap_ms`, `analyzed_fps`, `dropped_frames_total`, `dropped_frames_delta`. Only `exposure_unix_us` identifies a synchronized exposure eligible for sharing.
   - **Tag geometry** records `robot_tag_corners_px` in the order of `drawn_robot_tag_ids`, with four upright pixel-center pairs per tag in print order (top left, top right, bottom right, bottom left). Compare them with `pose_forward`, `pose_up`, camera position, intrinsics and surveyed mounts to reproduce a fit. `robot_tag_fit` records the selected result before timestamp and upload checks. These details stay in the local developer recording.
   - **Timing breakdown**:
     - `gpu_ms`: Metal GPU execution time (`command.gpuEndTime - command.gpuStartTime`).
     - `command_ms`: CPU command creation-to-completion wall time (includes Metal scheduling & synchronization).
     - `total_ms`: Full `CameraFrameProcessor.process` wall time.
   - **Capture rates**: `capture_target_fps`, `capture_delivered_fps`, `capture_pixel_format`, `analysis_skipped_total`. Capture drops are reported by AVFoundation. Busy skips occur when the previous analysis is still running. `thermal_state` is sampled at most once per second while recording.
   - **Capture & intrinsics**: `orientation` (`up|right|down|left`), `width`, `height`, `intrinsics_valid`, `intrinsics_source`, `fx`, `fy`, `cx`, `cy`.
   - **Metal budget saturation**: `active_tiles` vs `active_tile_cap`, `raw_observations` vs `observation_cap`, `ambiguous_count`, `geometry_rejected_count`.
   - **Per-wall decode vs pose acceptance (`gps_slots`)**: array of `{ slot, strip_id, column, bits, quality, accepted_inlier, rejection_reason, reprojection_rmse_px }`. The optional reprojection error measures how far the four independently decoded corners are from their projected locations under the fitted pose. It is available for both accepted and rejected observations with valid projections. Decoded strips excluded from the pose fit include a `rejection_reason`.
   - **Verified GPS outlines (`verified_gps_outlines`)**: array of `{ strip_id, column, bits }` for drawn spans whose registered code matches the current image at the fitted pose. The decoder can verify sufficiently distinctive spans across a few unreadable columns. These spans can extend past the decoded pose inliers and can include strips without a pose inlier.
   - **GPS junction inliers (`gps_junction_inliers`)**: array of `{ strip_id, points }` for internal code junctions measured in the current image and used in the final pose. Junctions can contribute from strips whose outer corners failed the fit. `gps_slots` continues to report the independent four-corner observations.
   - **Pose & overlay**: `pose_status`, `diagnostic_reason`, `pose_status_code`, `pose_inlier_strips`, `pose_point_count`, `pose_rmse_px`, `pose_inlier_ratio`, `pose_x_m`, `pose_y_m`, `pose_z_m`, `pose_heading_rad`, `drawn_gps_outline_ids`, `drawn_robot_tag_ids`, `drawn_field_boundary`, `robot_tag_scan_enabled`, `robot_pose_valid`.
3. **`session_summary`**: `recorded_frames`, `localized_frames`, `rejected_frames`, `capped`, `ended_at_iso8601`.

### Quick Agent Triage Queries (`jq`)

```bash
# 1. Summary & localization rate
jq -c 'select(.type == "session_summary")' /tmp/ozton-ios-diag/Diagnostics/*.jsonl

# 2. Median/max GPU vs command latency and budget saturation
jq -s '[.[] | select(.type=="frame")] | {
  frames: length,
  max_gpu_ms: (map(.gpu_ms) | max),
  max_cmd_ms: (map(.command_ms) | max),
  max_active_tiles: (map(.active_tiles) | max),
  tile_cap_hits: (map(select(.active_tiles >= .active_tile_cap)) | length),
  obs_cap_hits: (map(select(.raw_observations >= .observation_cap)) | length)
}' /tmp/ozton-ios-diag/Diagnostics/ozton-scan-*.jsonl

# 3. Breakdown of rejection reasons when strips were decoded
jq -s '[.[] | select(.type=="frame" and .pose_status != "Localized")] | group_by(.diagnostic_reason) | map({reason: .[0].diagnostic_reason, count: length, with_decoded_strips: (map(select((.gps_slots | length) > 0)) | length)})' /tmp/ozton-ios-diag/Diagnostics/ozton-scan-*.jsonl
```
