# Ozton Field Companion protocol v1

The desktop Hub is an opt-in server. For Wi-Fi, USB tethering, and verified
Tailscale IPv4 addresses, pair using the HTTPS origin, bearer token, and SHA-256
certificate fingerprint displayed by the listener. Loopback supports local HTTP
testing with manual credentials.

The [pairing QR payload](pairing-qr.json) is UTF-8 JSON with `kind` set to
`ozton-hub-pairing` and `version` set to 1. The URL includes the port. The token
has 48 lowercase hex characters and the fingerprint has 64. Treat the QR as a
credential. Hub reuses the saved identity when reopening the same address.
The certificate lifetime is at most 825 days, including the clock skew allowance.
On reopening, Hub replaces expired or overlong certificates together with their
keys and tokens. Scan the new code once on each phone after replacement.
**Stop and forget** revokes it for all clients. **Forget Hub** on an iPhone
removes only its local copy.

Every request uses `Authorization: Bearer <token>`. Clients should accept
additive fields, surface non-2xx responses, and discard old observations.
Endpoints are read-only with respect to robot hardware.

| Method and route | Body | Success |
| --- | --- | --- |
| `GET /v1/status` | Empty | 200 with [status JSON](status.json) |
| `GET /v1/robot/{revision}` | Empty | 200 with binary rest assembly |
| `GET /v1/sessions/{id}` | Empty | 200 with the current Field snapshot |
| `GET /v1/batches/{id}/{offset}` | Empty | 200 with up to 32 run results |
| `POST /v1/cameras/{id}/poses` | Raw OZLOG v5, 1–16 observations, up to 32 KiB | 204 |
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

## Robot geometry

When the project preview is loaded, status includes an optional unsigned
`robot_revision`. Fetch the model only when a viewer opens or the revision
changes. Discard it on disconnect. A revision is scoped to this server process.
An absent or stale revision returns 404, an export over 32 MiB returns 413,
and a concurrent export may return 429. Any paired client can read the
geometry. No file paths, credentials or project writes are involved.

The octet stream begins with ASCII `OZM1`. Each mesh group starts with three
little-endian u32 counts for vertices, indices and instances. Each vertex has
three f32 positions, three f32 normal components and four normalized RGBA
bytes. Triangle indices are u32. Each instance is a column-major 4×4 f32
matrix from mesh coordinates into Hub view coordinates (right, up, negative
forward) in metres. All numbers are little-endian. Repeat until end of file.
Clients validate lengths, indices and transforms before rendering. The phone
accepts up to 16,384 instances. The sample asset and live preview share this
encoding and use the existing simplified CAD meshes.

## Camera publishers

Use a fresh lowercase UUID for each publisher session. IDs accept 1–64 ASCII
letters, digits, underscores or hyphens. Sequence numbers start at 1 and strictly
increase per endpoint and publisher. Keep one pose request in flight with a
bounded queue. Drop expired observations and leave sequence gaps visible. The
listener returns 409 for stale uploads and 429 at
capacity. Each listener accepts up to eight publishers and expires an inactive one
after 30 seconds. Status also reports the map, sessions and project robot tag
configuration. Poll it at most once a second.

## Pose recording

Use `Content-Type: application/vnd.ozton.ozlog`. Each request starts with
the FlatBuffers OZLOG v5 file header and an untimed `StreamSource` record with
category `ExternalObservation` for stream 0. Write each optics observation as
`CameraPose` with its exposure timestamp in Unix microseconds, sequence, field map
identity, planar pose, and any available projection or viewpoint. Rust and Swift
use bindings generated from [the shared FlatBuffers schema](../../../../common/ozton-log/schema/ozlog.fbs). Send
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

An optional `RobotPose` with method `Observed` describes a chassis observed in
the same exposure. Its frame carries the same timestamp and sequence. See the
[robot reference fields](robot-reference.json) for the observation metadata.
Use an independent `tag36h11` chassis tag ID in 200–255. The `lock_id` field
carries a lowercase UUID for the current tag mount session. Its position is the robot origin from the
surveyed tag mount. Heading is in [-π, π]. Confidence is a geometry quality
score in [0, 1] and reprojection RMS is in full capture pixels. Omit the reference
when a calibrated camera pose or matching tag pose is unavailable. During recording,
Hub writes the accepted native frames to the project's `runs/`.

## Live field viewpoint

On a calibrated pose, include `viewpoint` to let Hub follow the camera through pose
updates alone. Use the [projection geometry](projection.json) with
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

Send an `events` array of 1–16 events. Each has `time_unix_ms`,
`level` (INFO, WARN, ERROR), `component` (scanner, connection, capture) and a
one-line `message` up to 256 characters. Batch and rate-limit events on the phone.
Hub appends them to its automatic local diagnostic journal.
