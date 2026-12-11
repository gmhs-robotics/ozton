# Logging and profiling

Build firmware with the logging feature. A writable SD card is optional for USB recording. Ozton records telemetry to a new numbered binary file (`1.log`, `2.log`, …). Keep the binary `index.bin` and `index.bin.bak` files when deleting recordings to retain the run numbering. Firmware opens new files exclusively to protect existing recordings.

```sh
cargo build --release --features logging
cargo run --manifest-path tools/log-replay/Cargo.toml -- export 1.log jsonl > telemetry.jsonl
cargo run --manifest-path tools/log-replay/Cargo.toml -- export 1.log text > telemetry.txt
```

The same canonical binary frames are offered to independent SD and USB sinks. USB uses a zero-free binary envelope to accommodate the controller FIFO; the Hub validates and saves original frame bytes with the normal SD header, automatically into project runs when connected (or to a chosen file without a project). A direct Brain USB connection is preferred for high-rate captures. USB and SD can independently drop records under pressure; USB_GAP and SD_GAP indicate loss. A late connection cannot recover records already lost from the bounded USB queue. The live capture is not guaranteed to be a complete copy of the SD run. Copy the SD file to your computer for the fullest available recording. The standalone [Robot Hub](../../tools/log-replay/README.md) reads the versioned binary recordings directly, provides structured analysis, and supports JSONL and text export. Both sinks store the same binary schema. Standard hot records use fixed-order typed layouts without field IDs. Custom records use compact tagged fields, integers use unsigned or ZigZag varints, booleans are encoded in field tags, known enum strings use symbol IDs, and exactly representable floating-point values use f32 otherwise f64. Microsecond timestamps use unsigned varints. Each independent frame retains CRC protection. Native typed logging is available through Frame::typed; the Hub indexes numeric values directly without reparsing text.

## What is recorded

- An optional `BUILD` record contains the application name and version, application and Ozton Git revisions and tree states, compiler, Rust target, Cargo profile, and application configuration.
- MOTION_STEP and PATH_TICK: target wheel speeds, measured pose and motion timing.
- LOCALIZATION_POSE, LOCALIZATION_RANGE, TRACKING_INPUT and TRACKING_WHEEL: raw inputs, estimator output and correction decisions.
- MCL and DSR: particle or reset decisions.
- MOTOR, DRIVE and IMU: measured device values and requested motor control.
- LEGACY_MOTION_TICK and LEGACY_PURSUIT_TICK: normalized controller outputs.
- PROFILE: per-stage execution-time summaries.

Ozton starts the diagnostics task automatically when competition begins. It reads the Brain's smart-port device table once per sampling frame (nominally 25 ms) and records every connected motor, including raw vexide motors in your own mechanisms. No reporter or registration is required in application code. The task uses read-only SDK access: it does not create another motor handle, change device settings or issue commands.

Motor rows use the port number as the stable identifier. Shared Ozton motor groups also supply the exact software command (including voltage); for unregistered motors the SDK's available mode, brake, RPM and position target registers are recorded instead. Unknown requested values are NaN, not fabricated from measured voltage. Localization workers automatically supply pose, calibrated wheel feedback and IMU samples. During motion, a shared rate gate avoids duplicate drivetrain snapshots.

The scheduler may produce fewer samples; use actual timestamps. Serialization reuses a scratch buffer. `ozton::run` handles startup error and panic logging, SD writer lifetime and the startup duration. With logging disabled, no hardware-sampling task is started.

For a flat `#[vexide::main]`, return `Result<(), StartupError>` and bind
`let startup = Startup::with_metadata(metadata);` before constructing devices.
`StartupError` logs initialization errors propagated with `?`. Call
`startup.ready()` just before awaiting `runtime.compete()` to record initialization
time. Keep the guard in scope through competition so it owns the SD writer.
`Startup`, `StartupError`, and `BuildMetadata` are available in `ozton::runtime`.
Applications using an initialization future can use `ozton::run_with_metadata`.

The application supplies build-time information for the BUILD record.
Override captures both Git commits and reports each source tree
as `clean`, `dirty`, or `unknown` when repository information is unavailable.
A dirty commit identifies the base revision. Keep the build inputs or commit
the changes when exact reproduction matters. `configuration` is the selected
Override field profile. When no BUILD record is present, use the operator's
run notes to identify the firmware.

## Read profiling records

PROFILE rows summarize each active stage over a flush window (normally about one second). They include count, total_us, mean_us, max_us, p95_upper_us and over_budget. The p95 value is an upper histogram-bucket estimate, not an exact percentile. ControlInterval reports time between control ticks against the configured period plus 1 ms; other stages count samples exceeding the nominal 10 ms budget.

Tracking measures device sampling. Localization includes estimator work and its logging. MclPredict and MclObserve are nested inside Localization. MotionTick covers synchronous work in physical-velocity Seeking, Planner measures the synchronous path search, HardwareReport measures diagnostic snapshots, and SdFlush measures synchronous SD I/O. These timings are inclusive; do not add nested totals together as if they were independent CPU consumption.

A long flush or planning spike may delay the next control tick. A high average in localization may indicate expensive particle work. Use counts and timestamps to distinguish infrequent spikes from continuous load. SD_GAP reports rows dropped when the writer falls behind. Disable and allow the writer to flush before removing the card.

## Format

The first byte is the schema number. Every frame uses a two-byte synchronization marker (including the schema), a two-byte length and CRC-16. Each independent record contains the kind, a microsecond timestamp when available, typed fields, and a checksum. The Hub recovers valid records after damaged frames and reports truncated tails. The firmware keeps the file open, syncs about once a second, and resumes partial writes from the last confirmed byte. Optional hardware sampling pauses as the bounded queue fills. SD_QUEUE reports backlog.

Startup records enter the bounded memory buffer immediately. SD file opening
runs on the writer task after the hardware initialization future has yielded,
so synchronous card setup can overlap IMU calibration. The startup event reports
elapsed application initialization and the SD event reports card-open duration.
A failed card probe disables the SD sink; operational USB messages remain.

## Live over Controller USB

Pair the V5 Controller with the Brain and connect the Controller's USB cable to
your computer. Start firmware built with `logging` and open **Live Robot** in
the Hub. Select the Controller and click **Connect**. The inspector shows the
localization status, and the field displays the latest fresh, trusted pose.
An SD card is optional.
Firmware uploads and the live view share the Controller port, so disconnect the
live view before uploading. Live mode only reads the robot's console data.

Path execution assigns a process-local path ID shared by PATH_PLAN, PATH_SAMPLE, PATH_TICK, PATH_RESULT, PATH_TIMING and PATH_END. PATH_SAMPLE is a bounded reference preview (not measured motion). Hub summary exposes paths by ID, exact raw microsecond timestamps, typed fields and independent SD/USB loss counters. Hot motion and localization measurement values are explicitly f32; tuning coefficients and exact typed f64 values are preserved.
