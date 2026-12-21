# Recording and replay

Enable the firmware’s `logging` feature to record VEX telemetry. Ozton writes a new numbered `.log` file to a writable Brain SD card. Keep `index.bin` and `index.bin.bak` on the card to preserve run numbering. Hub can also capture the same packets over Controller USB without an SD card.

| Producer | Default destination | Available data |
| --- | --- | --- |
| VEX Brain | Numbered `.log` on its SD card | Estimated robot pose, event status, hardware feedback, mechanisms reported by the project, and diagnostics |
| Hub USB | `<project>/runs/usb-*.log` | The firmware packets received over the Controller connection |
| Simulator | `<project>/runs/` or a path supplied to the headless runner | Simulated robot pose, rigid-body joint positions, field objects and score, plus telemetry from logging-enabled simulated firmware |
| iPhone companion | `<project>/runs/camera-*.log` | Camera pose from stock VEX GPS strips and chassis pose when a surveyed robot AprilTag is observed under a locked tripod calibration |
| Offline pose fusion | New file supplied to CLI or MCP | Fused planar chassis pose and the inputs, alignment, and variance assumptions used to produce it |

Review any of these files in **Field → + Source → Replay recording…**. **Review capture** opens the data already written by a live source. USB capture without an open project asks where to store its file.

USB and Simulator save complete recordings while Hub indexes recent telemetry in the background. Open the saved run to inspect the entire timeline.

```sh
cargo run --manifest-path hub/Cargo.toml -p ozton-cli -- inspect 1.log
cargo run --manifest-path hub/Cargo.toml -p ozton-cli -- channels 1.log 0
cargo run --manifest-path hub/Cargo.toml -p ozton-cli -- export 1.log jsonl
```

## Streams, units and time

- `ROBOT_POSE` uses `source=robot`, `source=simulation`, `source=camera` or `source=fusion`. Each uses `x_m`, `y_m` and `heading_rad` in the field frame. The field origin is its center. Positive x points right, positive y points forward, and positive heading turns left from forward. The firmware flags registration and trust. Camera samples carry the map revision, tag, lock identity and reprojection error. Fusion samples use the left stream's timestamps and mark segments across gaps, registration changes and camera lock changes. `FUSION_INPUT` identifies each input and its alignment and variances.
- `CAMERA_POSE` is the optical center projected onto the field plane and the heading of the camera. Chassis pose from the robot tag is a separate `ROBOT_POSE` sample from the same exposure.
- `JOINT_POSITION` carries a stable project-defined joint name, physical position, and optional velocity. Translation uses metres and metres per second. Rotation uses radians and radians per second. Override records the measured `lift` travel and `pivot` angle. A model can bind those names to CAD geometry for replay.
- `COMPETITION_STATUS` records the initial state and changes observed by the firmware or the simulator. It identifies the source and carries `disabled`, `autonomous`, or `driver_control`, the connection status, and the control system. When both sources are present, Replay and analysis display mode intervals from the simulator's field control. Hardware streams identify devices by their smart port. Shared motor groups report the software command when available.
- `RECORDING_SOURCE` describes the pose producer and clock. The robot uses monotonic tracking time, simulation truth uses simulated elapsed time, and the phone uses exposure time in Unix microseconds. Hub uses simultaneous firmware tracking and log timestamps to register clocks within a physical robot run. A simulator recording declares a clock ID unique to the run and records that the emulated firmware tracking clock shares its origin. Select **Shared clock** to compare the firmware estimate with simulation truth from that recording. For an independent iPhone and Brain recording, align using events observed in both streams.

Each record has its own timestamp. There is no file-wide sample rate. Firmware records pose on estimator updates, polls hardware health at up to 10 Hz in autonomous and 4 Hz otherwise, and Override samples mechanisms at up to 25 Hz. The phone negotiates capture independently of analysis and publication. Pose-only uploads batch valid fixes at their original exposure times. Optional preview uploads pair images and poses at up to five frames per second.

The replay Mechanisms panel and CAD animation sample the joints at the playhead. Positions interpolate between readings of the same joint, source, and unit up to 250 ms apart. Velocity interpolates when both readings report it. For a longer gap or at the end of a stream, Replay displays the previous reading for up to 250 ms. After that the panel omits the joint and the model uses its reference geometry. The recording and data exports retain the original measurements.

Open **View → Robot** to replay mechanisms with the chassis held in place. Saved robot recordings with joint measurements and no field registration open in this view automatically. Import the robot CAD under **Robot → Model & field** and bind the recorded joint names to their moving CAD occurrences. Simulation uses its recorded body poses in the chassis frame. Select **View → Field** to return to field playback at the same time on the timeline.

The Field viewport shows the last 30 seconds of the traveled trail. In **Overlays**, turn on **Full trail** to see the entire route to the playhead. **Future trail** adds a faded preview of the next 30 seconds, or the rest of the recording when **Full trail** is on.

In a Field replay, open **Inspector → Recording timing** and choose a stream. Hub, CLI `channels`, and MCP `channels` report the same record count, number of distinct sample times, observed rate, and longest gap between consecutive sample times. Rate and gap require at least two distinct timestamps. The observed rate averages the intervals from the first sample to the last, so it measures recorded observations, including on streams that only emit on change. On a camera recording, check `ROBOT_POSE [source=camera]` for robot tag fixes and `CAMERA_POSE` for the camera's own field pose.

For `CAMERA_POSE`, **Missing pose sequences** (`missing_sequences` in CLI and MCP) counts skipped sequence numbers between the first and last recorded fixes. A number can be absent after a dropped upload, a queue discard, or damage to the file. Misses during detection can lengthen time gaps without skipping sequence numbers. The count requires at least two strictly increasing sequence numbers. The robot tag stream can omit exposures when the tag is out of view or the tripod lock is invalid.

## Binary format

Version 4 starts with `OZLOG` followed by byte `04`. Each record has a two-byte sync marker (`D3 04`), a little-endian payload length, a payload of up to 4,096 bytes, and a little-endian CRC-16/CCITT-FALSE over the encoded length and payload. The payload identifies the record kind and holds a varint microsecond timestamp and typed fields. The shared implementation in `robot/ozton-diagnostics/src/wire/` defines the exact encoding and symbol table. The frequently emitted robot pose uses a fixed layout with 32-bit measurements and registration/trust flags. USB adds escaped delimiters and removes that envelope before appending the validated record to disk. The binary reader recovers after damaged frames and rejects recordings with other schema headers.

Replay flags recovered recordings and shows the amount of damage on hover. CLI inspection and MCP include `recording_integrity`, with separate counts for invalid frame candidates, bytes skipped during recovery, and trailing bytes from an incomplete frame. A damaged sync marker can add discarded bytes without producing a frame candidate. Transport and firmware drop reports track loss during capture, independently of these checks on the saved file.

Host recorders create a run with its header in place. If a disk write fails partway through a batch, Hub and the headless simulator attempt to truncate the file to the preceding complete batch. An abrupt shutdown can still leave an incomplete tail. Replay recovers the readable frames and reports the damage.

## Controller USB

Pair the V5 Controller with the Brain and plug the Controller into the computer. Start logging-enabled firmware, open **Field → + Source → USB robot**, select the Controller and press **Connect**. The original capture saves automatically. Use **Stop & review** before uploading firmware so the uploader can acquire the Controller port.

The SD writer batches writes and normally syncs once a second. `SD_GAP` reports dropped rows and `SD_QUEUE` reports backlog. Allow the writer to flush before removing the card. Capture over USB has its own independent loss counters.

## Profiling and provenance

`BUILD` identifies application and source revisions when the build supplies them. A dirty revision identifies the base commit. `PROFILE` reports count, total, mean, maximum, an upper p95 estimate, and over-budget work per time window. Nested stages such as `MclPredict` and `MclObserve` contribute to `Localization` and should be read as inclusive timings. Path records share a process-local path ID. `PATH_SAMPLE` is reference geometry, and `ROBOT_POSE` records observations or simulation truth.

Hub, CLI, and MCP write JSONL diagnostics automatically in the Hub settings directory under `logs/`. Each process has its own journal in that directory. Paired iPhone summaries arrive in the Hub journal. **Copy diagnostics path** in Hub points to the current journal. To locate the directory from a script or agent, run `ozton-cli diagnostics-path` or call MCP `diagnostics_path`. Set `OZTON_HUB_LOG_DIR` to choose a different directory for all three desktop processes.

While scanning, the phone reports a summary about every five seconds. `capture_fps` is the latest measured camera delivery rate. `analyzed`, `field_fixes`, `tag_frames`, and `robot_fixes` count analyzed frames, camera field fixes, frames with a decoded robot tag, and verified tripod robot poses in that window. The fix loss counters count transitions from a fix to a miss on consecutive analyzed frames. `capture_drops` counts AVFoundation drops and `analysis_skips` counts frames skipped while the analyzer was busy. Divide the window counts by `window_s` to compare throughputs.

The iPhone retries temporary delivery failures automatically and can hold up to 128 events for 15 minutes. After an app restart, delivery resumes when the same Hub URL, token, and certificate fingerprint are authenticated again. Hub acknowledges the batch after saving it. A lost acknowledgment can result in duplicate entries.

The CLI and MCP journals record command and tool names, outcomes, and durations. Detailed errors are returned in the command or tool response. Robot and simulator measurements are in the separate OZLOG recordings.
