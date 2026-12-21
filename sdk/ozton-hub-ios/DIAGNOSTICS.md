# Ozton Hub (iOS) Offline Scanner Diagnostics

Ozton Hub includes an **opt-in, bounded, offline NDJSON (`.jsonl`) diagnostics recorder** for diagnosing physical iPhone detection, pose acceptance, and cadence without collecting images, audio, URLs, or pairing tokens.

## Recording on iPhone

1. Open **Ozton Hub → Settings → Diagnostics**.
2. Toggle **Record Scan Diagnostics (Offline JSONL)** ON (off by default).
3. Open **Tools → Field scan** and aim at the VEX field. A compact `Recording diagnostics (N frames)` indicator appears while active.
4. Tap **Stop** (or leave Field scan / toggle off in Settings) to flush and write the session summary.
5. Export directly in-app via **Export Latest Diagnostics** (`ShareLink`), or pull from the paired Mac below.

### Safety & Bounds

- Default OFF: zero extra allocations or file I/O during normal scanning.
- Local app container only (`Documents/Diagnostics/ozton-scan-<timestamp>.jsonl`), no cloud upload.
- Bounded to **10,000 frames** or **8 MiB** per session, retaining at most the **5** most recent `.jsonl` files.
- Never records camera pixels, JPEGs, audio, Hub URLs, or pairing tokens.

## Pulling Diagnostics from a Paired iPhone (macOS / Agent Workflow)

From the paired Mac (`mesh-mac`), list connected devices to find the UDID, then copy `Documents/Diagnostics` out of the `best.eli.oztonhub` app container:

```bash
xcrun devicectl list devices

mkdir -p /tmp/ozton-ios-diag
xcrun devicectl device copy from \
  --device <UDID> \
  --domain-type appDataContainer \
  --domain-identifier best.eli.oztonhub \
  --source Documents/Diagnostics \
  --destination /tmp/ozton-ios-diag
```

## Interpreting the JSONL Schema (v1)

Each `.jsonl` file contains one JSON object per line:

1. **`session_header`**: `schema_version`, `app_bundle_id`, `metal_device`, `field_map_id`, `field_map_revision`, `active_tile_cap` (`16384`), `observation_cap` (`8192`), `max_frames`, `max_bytes`.
2. **`frame`** (one per analyzed capture):
   - **Identity & cadence**: `frame_id`, `capture_unix_us`, `frame_gap_ms`, `analyzed_fps`, `dropped_frames_total`, `dropped_frames_delta`.
   - **Timing breakdown**:
     - `gpu_ms`: Metal GPU execution time (`command.gpuEndTime - command.gpuStartTime`).
     - `command_ms`: CPU command creation-to-completion wall time (includes Metal scheduling & synchronization).
     - `total_ms`: Full `CameraFrameProcessor.process` wall time.
   - **Capture & intrinsics**: `orientation` (`up|right|down|left`), `width`, `height`, `intrinsics_valid`, `intrinsics_source`, `fx`, `fy`, `cx`, `cy`.
   - **Metal budget saturation**: `active_tiles` vs `active_tile_cap`, `raw_observations` vs `observation_cap`, `ambiguous_count`, `geometry_rejected_count`.
   - **Per-wall decode vs pose acceptance (`gps_slots`)**: array of `{ slot, strip_id, column, bits, quality, accepted_inlier, rejection_reason }`. Decoded strips that were rejected from the pose fit appear with `accepted_inlier: false` and a concrete `rejection_reason` (`"excluded_outlier_from_pose_fit"`, `"No intrinsics"`, `"Ambiguous strip or camera pose"`, `"Strip geometry disagrees with the fit"`, or `"Insufficient geometry"`).
   - **Pose & overlay**: `pose_status`, `diagnostic_reason`, `pose_status_code`, `pose_inlier_strips`, `pose_point_count`, `pose_rmse_px`, `pose_inlier_ratio`, `pose_x_m`, `pose_y_m`, `pose_z_m`, `pose_heading_rad`, `drawn_gps_outline_ids`, `drawn_robot_tag_ids`, `drawn_field_boundary`, `tripod_lock_state`.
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
