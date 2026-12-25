# Ozton Field Companion protocol v1

The desktop Hub is an opt-in server. Direct Wi-Fi and USB tether connections use
HTTPS on a specific private IPv4 address. Pair using the URL, bearer token and
SHA-256 certificate fingerprint displayed by that listener. A new listener
generates fresh pairing material. Loopback supports local HTTP testing. Tailscale
can carry HTTP inside its encrypted tunnel on a verified local Tailscale address.

The [pairing QR payload](pairing-qr.json) is UTF-8 JSON with `kind` set to
`ozton-hub-pairing` and `version` set to 1. The URL identifies the listener
origin and includes its port. The token has 48 lowercase hex characters. Private
HTTPS includes the listener’s 64-character lowercase hex fingerprint. The
fingerprint is omitted for verified Tailscale listeners. Loopback listeners
display manual details only. Treat the QR as a credential for the running listener.

Every request uses `Authorization: Bearer <token>`. Clients should accept
additive fields, surface non-2xx responses, and discard old observations.
Endpoints are read-only with respect to robot hardware.

| Method and route | Body | Success |
| --- | --- | --- |
| `GET /v1/status` | Empty | 200 with [status JSON](status.json) |
| `POST /v1/cameras/{id}/poses` | Raw OZLOG v5, 1–16 observations, up to 32 KiB | 204 |
| `POST /v1/cameras/{id}/frame` | Optional upright JPEG with `X-Ozton-Sequence` | 204 |
| `POST /v1/cameras/{id}/diagnostics` | JSON diagnostic batch up to 8 KiB | 204 |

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
use bindings generated from [the shared FlatBuffers schema](../../../common/ozton-log/schema/ozlog.fbs). Send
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
when a calibrated camera pose or matching tag pose is unavailable. Hub automatically
writes the accepted native frames to the project's `runs/`.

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
