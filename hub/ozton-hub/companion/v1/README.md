# Ozton Field Companion protocol v1

The desktop Hub is an opt-in server. For Wi-Fi, USB tethering, and verified
Tailscale IPv4 addresses, pair using the HTTPS origin, bearer token, and SHA-256
certificate fingerprint displayed by the listener. Loopback supports local HTTP
testing with manual credentials.

The pairing QR payload is UTF-8 JSON with `kind` set to
`ozton-hub-pairing` and `version` set to 1. The URL includes the port. The token
has 48 lowercase hex characters and the fingerprint has 64. Treat the QR as a
credential. Hub reuses the saved identity when reopening the same address.
The certificate lifetime is at most 825 days, including the clock skew allowance.
On reopening, Hub replaces expired or overlong certificates together with their
keys and tokens. Scan the new code once on each phone after replacement.
**Stop listener** pauses the saved address across restarts. **Revoke** removes
one paired phone and closes its streams. **Stop and forget** resets all access.
**Forget Hub** on iPhone removes one local entry. No Hub connects to another Hub.

Each **Pair iPhone** issues a separate bearer. Its first request must be
`GET /v1/status` within five minutes, before the user closes pairing.
The phone sends `X-Ozton-Phone` with its installation UUID on pinned status
requests. Hub binds that bearer to the phone and restricts camera uploads to
the same ID. Pairing the same ID again replaces its previous bearer. The QR
contains the credential itself, so keep it private even after pairing.
Older clients without the header can still pair with a dedicated bearer and
use session-specific publisher IDs. Pre-existing shared credentials remain
valid until **Stop and forget**. Reset those once and pair each phone again
for individual revocation. Mesh, playback and approval settings apply to all
phones on the listener.

Every request uses `Authorization: Bearer <token>`. Clients should accept
additive fields, surface non-2xx responses, and discard old observations.
Endpoints are read-only with respect to robot hardware.

| Method and route | Body | Success |
| --- | --- | --- |
| `GET /v1/status` | Empty | 200 with status JSON |
| `GET /v1/events` | Empty | Status stream |
| `POST /v1/live/{revision}` | Camera and source, up to 2 KiB | Frame stream |
| `POST /v1/feedback` | Stream ID, sequence and camera, up to 2 KiB | 204 |
| `POST /v1/control` | Replay or cancellation command, up to 512 bytes | 204 |
| `POST /v1/robot/{revision}` | JSON camera, optional pick, up to 2 KiB | 200 with JPEG or JSON hit |
| `GET /v1/jobs` | Empty | 200 with active and recent job reports |
| `GET /v1/jobs/{id}` | Empty | 200 with one job report |
| `GET /v1/sessions/{id}` | Empty | 200 with the current Field snapshot |
| `GET /v1/batches/{id}/{offset}` | Empty | 200 with up to 32 run results |
| `POST /v1/cameras/{id}/poses` | Raw OZLOG v6, 1–16 observations, up to 32 KiB | 204 |
| `POST /v1/cameras/{id}/frame` | Optional upright JPEG with `X-Ozton-Sequence` | 204 |
| `POST /v1/cameras/{id}/diagnostics` | JSON diagnostic batch up to 8 KiB | 204 |

## Monitoring

Use the IDs from `GET /v1/status`. Older servers may omit `batches`. A session
snapshot follows the desktop cursor and contains `seconds`, `duration`, and
nullable `pose` and `source`. A pose is `[x_m, y_m, heading_rad]`. A missing
pose means no sample is available at that time.

Batch summaries include `route`, `field`, `state`, `total`, `finished`, `passed`,
and `failed`. Start with offset zero and advance by the number of results
received. Each page lists runs in finish order. A null `success` means the
run has no pass/fail verdict. Results belong to the open project and are held
in memory. A missing batch, out-of-range offset, or unavailable session
snapshot returns 404.

Paired jobs may include `readiness` on job summaries and leaderboard entries.
The nullable `nominal_pass_rate` and `perturbed_pass_rate` use `graded_pairs`
with verdicts on both runs. `retention_rate` is `retained / nominal_passed`
or null with no nominal passes. Workers, completed runs and paged batch
results may carry `trial` with a job-local `pair_id`, `variant` (`nominal` or
`perturbed`), nullable `pose_jitter` in metres and radians, and sampled
`overrides` for perturbed runs. Each run has its own ID even when seeds repeat.

## Streaming

The iPhone keeps independent pinned sessions for saved Hubs. For each
unselected Hub, request `GET /v1/events` with `Ozton-Subscription: presence`.
Hub sends only an empty JSON object in the usual packet framing each second,
without building a workspace snapshot or preparing a robot view. Ignore the
metadata on these connections, including full status from older Hubs. Stop
publishing and discard the previous Hub’s state before switching.

When status includes `streaming: true`, use one foreground event stream and open a frame stream while viewing a source. Both return `application/vnd.ozton.stream`. Each packet starts with two unsigned 32-bit big-endian lengths for the UTF-8 JSON and binary payload, followed by those bytes in order. HTTP chunk boundaries are independent of packet boundaries. Event packets carry full status and no JPEG. Idle connections receive a heartbeat roughly once a second. Reconnect through status after a disconnect.

Use the robot camera parameters below with either a numeric `session` or a `job` and `worker` pair. Omit `pick`. The opening request fixes the source and format for the lifetime of the stream.

| `motion` | `Ozton-Subscription` | Binary payload |
| --- | --- | --- |
| `true` | `render/6` | Optional mesh batches followed by OZLOG v6 display poses. The iPhone requests this by default when motion is available. |
| `true` | Omitted | Original count-prefixed Metal poses followed by optional mesh batches for older clients. |
| `true` | `telemetry/6` | Original live simulator records for telemetry consumers. |
| `false` or omitted | Omitted | JPEG when motion is disabled or a mesh cannot be installed. |

For JPEG, metadata includes `projection`, `frame` (session snapshot), `stream` (opaque ID) and `sequence`. Consume only the newest complete frame. Acknowledge it with `{"stream":"…","sequence":1,"view":{"session":3,"yaw":0.65,"pitch":0.65,"zoom":1}}`. Use the same source and current camera. Acknowledgments are cumulative. Three outstanding images suspend rendering until feedback arrives. The stream closes on sustained backpressure or loss of the source. The JPEG mode has a 40 ms render interval. Network, GPU and simulator throughput determine actual delivery.

### Local Metal rendering

When status advertises `motion: true`, a trusted HTTPS pairing permits display mesh transfer. Set `motion: true` on the live view and its feedback. The mode and source are fixed for a stream. Replay controls and local connection approvals have independent permissions. Local HTTP listeners serve images. Status `paper: true` means project AprilTags already appear in rendered geometry.

Clients advertising gzip can receive one continuous gzip response with a sync flush after each packet. Decompress incrementally before parsing the same framing. Metadata carries `stream`, `sequence`, `frame`, `geometry`, robot `center` and `radius`, and `fieldRadius` in metres. Without a subscription header the binary payload uses the original little-endian layout with no padding.

1. A u32 pose count (2–8192) precedes absolute rigid poses. Each contains position XYZ then unit quaternion XYZW in right-handed Y-up coordinates. The default is seven f32 values. Request `compact: true` to accept seven signed i16 values when packet metadata has `compact: true`. Divide XYZ by 8192 for metres and XYZW by 32767, then normalize the quaternion. Layout changes and positions outside the compact range use f32 for the entire packet. Slot 0 is fixed and slot 1 follows the chassis.
2. Only when `geometry` is true, a u32 batch count follows. Each batch begins with four u32 values for vertex, index and instance counts and a translucent flag.
3. Each vertex holds XYZ f32 coordinates then four RGBA bytes. Next come u32 triangle indices. Each instance holds a u32 pose slot then 16 column-major f32 local matrix elements. Draw using camera × pose × local.

The first packet and layout changes include a `mesh` key (hex SHA-256 of the four pose count bytes followed by the geometry starting at the batch count). The phone caches the latest mesh in foreground memory. Send its key as `reuse` in the opening request. Only a matching first packet may omit geometry on installation. Check the key and pose count before reusing the cached buffer. Otherwise a new layout carries all geometry. Install it before acknowledging, including a cache hit.

Hub waits up to 60 seconds for that acknowledgment. The binary payload is capped at 48 MiB. Fall back to images when unavailable. Subsequent absolute snapshots can supersede one another and are sampled up to 60 Hz. Send cumulative feedback about every 40 ms. At 12 outstanding snapshots Hub pauses and samples fresh state after feedback. The stream ends after three seconds without progress at that limit.

### Negotiated OZLOG streams

To negotiate OZLOG, send one `Ozton-Subscription` header with `motion: true`. Hub echoes the selected value and returns 406 for unsupported versions. Duplicate headers or a subscription on an image request return 400. If an older Hub omits the echo, the iPhone decodes the original Metal layout above. It rejects any unexpected selection. A telemetry consumer must require the `telemetry/6` echo before interpreting the body as simulator records. The same authorization, source selection, gzip, frame limits and cumulative feedback apply throughout a stream.

- `render/6` carries a resolved display snapshot. JSON includes `ozlog: 6`, `mesh` and `geometryBytes`. The first `geometryBytes` bytes are the optional batch section above, starting at the batch count. The rest are complete OZLOG v6 records without a file header. The hash still includes the original four-byte pose count. A reconnect can reuse the same cached geometry across versions.
- `telemetry/6` carries a live simulation viewport sample from a session or job worker. Its entire binary payload consists of the original OZLOG v6 truth, object and body records for that sample. It does not include the periodic archive, firmware output or mesh assets. JSON carries `stream`, `sequence` and `ozlog: 6`. A replay without a live viewport returns 406.

Each `RENDER_POSES` event uses the requested robot revision as its stream ID and the displayed time in microseconds. Fields identify `scene_revision` (mesh hash), `provenance` (`derived_preview`), `source`, `first_entity` (zero-based pose slot), `entities` (total slots), `compact` and `xyz_xyzw` (whole poses in the format above). Require consecutive slots from zero through the full count at a single time and revision. Reject incomplete or corrupt snapshots. Never ingest these display events as measurements.

## Local connection approvals

The optional `mcp_requests` status field and `POST /v1/mcp/decision` cover one-time local IPC connections. Approval lasts until the connection closes. HTTP MCP client keys are created and revoked only on the desktop.

## Remote controls

Status includes `controls` and a `playing` flag per session. A private HTTPS pairing must opt in to playback and job controls separately from local connection approvals. Send an `action` of `play` or `pause` with `session`, `seek` with `session` and `seconds`, or `step` with `session` and boolean `forward`. Only open recordings accept these commands. Use `cancel` with `job` to request cancellation within the listener’s project. Acknowledgment means the command was accepted. Wait for terminal job status before assuming workers exited. A disabled permission returns 403, a missing job returns 404 and rejected or expired playback commands return 409. Never automatically retry a control request.

## Simulation jobs

[Example status](status.json) includes optional `jobs` for the listener’s project.
Use an opaque string ID. Older servers can omit this array. Job states are
`queued`, `running`, `completed`, `failed` and `cancelled`. The summary includes
a label, kind, total, completed count, active worker count, passed and failed
counts, optional start time (Unix milliseconds), ETA (seconds), best summary
and last error. The completed count includes all verdicts. The remainder after
subtracting passed and failed is ungraded. Cancellation can be pending until
the workers exit. Refresh status at most once a second.

Both job endpoints return the same summaries plus `workers`, `runs` in finish
order, `leaderboard`, `failure_counts` and `saved_logs` paths on the host.
Worker, route selection and candidate indices start at zero. The leaderboard
groups by selection and candidate so two starts for the same label stay
separate. Each entry includes the requested start pose and any explicit
setup, alliance and side. Runs include nullable points and per-seed
`pose_jitter` in metres, metres and radians. Each worker reports its
route, field, seed, candidate, elapsed simulated seconds and nullable pose.
Runs include the batch result fields plus route, field, candidate and nullable
log path. Counts by reason can overlap. No log bytes are served. Missing,
expired and unrelated job IDs return 404. Only GET is supported for jobs.

## Robot views

When Hub can render the open robot, status includes an optional unsigned
`robot_revision`. An absent or obsolete revision returns 404. Refresh status
and invalidate previous views when the revision changes. A busy renderer can
return 429. Release all cached views on disconnect.

Send a camera such as `{"yaw":0.65,"pitch":0.65,"zoom":1}`. Angles are in
radians, with yaw around the up axis from the rear and pitch above the horizon
(−1.57 to 1.57). Zoom ranges from 0.5 to 5. An optional `pose` in the same
format as the session snapshot puts the robot on the field. Set `follow` to
true for a close-up. A pose alone moves the rest assembly.

For a live simulation, add `job` (string) and `worker` (run index) to the
camera request. Omit `pick`. Hub requests a coherent robot and piece sample
from that simulator and renders its articulated assembly. A 404 can mean
the first sample is pending or the worker has finished. Refresh the worker list
and retry while active. Keep one render in flight and avoid caching live frames.
Sampling stops two seconds after the last request.

Hub returns a square JPEG rendered by the desktop GPU pipeline. The
`X-Ozton-Projection` header contains a JSON array of 16 numbers, a column-major
matrix from robot-local (right, up, negative forward) metres to clip space.
Use it to overlay tag and ruler annotations without sending local mounts.
The app may reuse compressed inspection frames for identical camera requests
within the current revision and connection. Network caches are disabled.

For a surface pick, repeat the displayed inspection camera with a `pick` field
containing normalized coordinates [x, y] from −1 to 1, positive right and up.
Omit `pose`. Hub returns a JSON point [right, forward, height] in metres or
`null` for a miss. Neither the request nor the response includes CAD, shaders,
material definitions or executable code.

## Camera publishers

Reuse the phone’s lowercase UUID across manual sends, scan restarts and
diagnostics. IDs accept 1–64 ASCII letters, digits, underscores or hyphens.
Sequence numbers strictly increase per endpoint and publisher. With the phone
header, status includes `camera_sequence`, the latest accepted pose sequence
or zero for a new source. Resume above both this value and any locally issued
sequence. Camera expiry never removes the pairing. Keep one pose request in flight with a
bounded queue. Drop expired observations and leave sequence gaps visible. The
listener returns 409 for stale uploads and 429 at
capacity. Each listener accepts up to eight publishers and expires an inactive one
after 30 seconds. Status also reports the map, sessions and project robot tag
configuration. Poll it at most once a second.

## Pose recording

Use `Content-Type: application/vnd.ozton.ozlog`. Each request starts with
the OZLOG v6 file header and an untimed `STREAM_SOURCE` record with
category `external_observation` for stream 0. Write each optics observation as
`CAMERA_POSE` with its exposure timestamp in Unix microseconds, sequence, field map
identity, planar pose, and any available projection or viewpoint.
Camera identity uses `field_map_id` and `field_map_revision`. Projection and
viewpoint use the prefixes `projection.` and `viewpoint.` on `height_m`,
`forward_x/y/z`, `up_x/y/z`, `fx`, `fy`, `cx`, and `cy`. Each may also
carry `sequence`, `aspect`, and its own pair of field map fields.
See [the wire format](../../../../crates/ozton-log/FORMAT.md). Send
observations in increasing sequence and exposure order. Hub validates the whole
batch before appending it. A resend with the same observation values as the
most recently accepted batch returns 204 without appending rows or refreshing
the live pose. Any other batch with a stale observation returns 409. A recording
write failure returns 503.
The position is the camera optical center projected onto the mapped field plane.
Heading is the camera's projected viewing direction. The origin is the field
center with +x right and +y forward. Positive heading turns left from forward.
The recording retains each accepted exposure timestamp. The live camera pose
shows the latest accepted observation and uses arrival time for freshness.

An optional `ROBOT_POSE` with method `observed` describes a chassis observed in
the same exposure. Its frame carries the same timestamp and sequence.
Use an independent `tag36h11` chassis tag ID in 200–255. The `lock_id` field
carries a lowercase UUID for the current set of tag mounts. The selected tag
can change within a batch or between batches under the same lock. Every
reference must still match its own camera exposure and sequence. Its position is the robot origin from the
surveyed tag mount. Heading is in [-π, π]. Confidence is a geometry quality
score in [0, 1] and reprojection RMS is in full capture pixels. Omit the reference
when a calibrated camera pose or matching tag pose is unavailable. During recording,
Hub interleaves accepted native frames with the other sources in the session’s single OZLOG file. Preview alone creates no file. The session ID in status and playback controls refers to the whole session, independent of the selected source tab.

Each Field session attaches a publisher at most once. Independent sessions can
record the same publisher. Revocation and listener pause remove live feeds.
Affected sessions flush accepted batches and pause recording until the operator
reconnects the sources and resumes the same file.

## Live field viewpoint

On a calibrated pose, include `viewpoint` to let Hub follow the camera through pose
updates alone. Use the projection geometry with
`image_aspect_ratio` (upright width divided by height) in place of
`frame_sequence`. The viewpoint uses the pose's position, capture time and
matching field map. Report the optical center's positive height in metres and
perpendicular unit forward/up vectors in field right, forward, up order.
Normalize intrinsics by upright image width or height with an upper-left origin
and image y down. Apply capture orientation and crop before publishing.

For optional video, upload the JPEG first and include `projection` with the
corresponding `frame_sequence` and map. Hub uses the exact pair to draw the
field alongside the image. Limit JPEGs to 1 MiB, 1,280 pixels per side, and aim
for at most five per second. Both forms expire after two seconds without updates.

## Diagnostics

The scanner keeps its target frame rate fixed for each scan. `requested_fps` identifies the selected mode and `target_fps` reflects the configured camera duration, including fractional rates.

Send an `events` array of 1–16 events. Each has `time_unix_ms`,
`level` (INFO, WARN, ERROR), `component` (scanner, connection, capture) and a
one-line `message` up to 256 characters. Batch and rate-limit events on the phone.
Hub appends them to its automatic local diagnostic journal.
The scanner sends separate counts and rates messages for each five-second window.
[Scanner diagnostics](../../../../ios/DIAGNOSTICS.md) explains the capture, analysis,
tag and robot pose rates and exposure latency.
