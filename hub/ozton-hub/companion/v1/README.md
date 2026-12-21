# Ozton Field Companion protocol v1

The desktop Hub is an opt-in server. Direct Wi-Fi and USB tether connections use
HTTPS on a specific private IPv4 address. Pair using the URL, bearer token and
SHA-256 certificate fingerprint displayed by that listener. A new listener
generates fresh pairing material. Loopback supports local HTTP testing. Tailscale
can carry HTTP inside its encrypted tunnel on a verified local Tailscale address.

Every request uses `Authorization: Bearer <token>`. Clients should accept
additive fields, surface non-2xx responses, and discard old observations.
Endpoints are read-only with respect to robot hardware.

| Method and route | Body | Success |
| --- | --- | --- |
| `GET /v1/status` | Empty | 200 with [status JSON](status.json) |
| `POST /v1/cameras/{id}/pose` | JSON, up to the server's request size limit | 204 |
| `POST /v1/cameras/{id}/frame` | Optional upright JPEG with `X-Ozton-Sequence` | 204 |
| `POST /v1/cameras/{id}/diagnostics` | JSON diagnostic batch up to 8 KiB | 204 |

Use a fresh lowercase UUID for each publisher session. IDs accept 1–64 ASCII
letters, digits, underscores or hyphens. Sequence numbers start at 1 and strictly
increase per endpoint and publisher. Send sequentially and drop data while an
upload is in flight. The listener returns 409 for stale uploads and 429 at
capacity. Each listener accepts up to eight publishers and expires an inactive one
after 30 seconds. Status also reports the map, sessions and project robot tag
configuration. Poll it at most once a second.

## Pose recording

Send `sequence`, `capture_time_unix_us` (exposure time),
the exact `field_map` ID and revision, and `x_m`, `y_m`, `heading_rad`.
The position is the camera optical center projected onto the mapped field plane.
Heading is the camera's projected viewing direction. The origin is the field
center with +x right and +y forward. Positive heading turns left from forward.
The recording uses the exposure timestamp. Hub uses arrival time for freshness.

The optional [robot_reference](robot-reference.json) describes a chassis observed
in the same exposure. Its `capture_unix_us` equals the outer capture timestamp.
Use an independent `tag36h11` chassis tag ID in 200–255 and a new lowercase UUID
for each stationary tripod lock. Its position is the robot origin from the
surveyed tag mount. Heading is in [-π, π]. Confidence is a geometry quality
score in [0, 1] and reprojection RMS is in full capture pixels. Omit the reference
when the tripod lock, map or tag solution is unavailable. Hub automatically
writes `CAMERA_POSE` and camera-sourced `ROBOT_POSE` to the project's `runs/`.

## Optional video

JPEG previews are at most 1 MiB and 1,280 pixels per side. Aim for at most five
per second. To project the field next to the image, upload the JPEG first and
send the optional [projection](projection.json) with the same JPEG sequence and
map. Use the optical center's positive height in metres and perpendicular unit
forward/up vectors in field right, forward, up order. Intrinsics are fractions
of upright JPEG width or height with an upper-left origin and image y down.
Apply capture orientation and crop before publishing. The last aligned pair
remains fresh for two seconds.

## Diagnostics

Send an `events` array of 1–16 events. Each has `time_unix_ms`,
`level` (INFO, WARN, ERROR), `component` (scanner, connection, capture) and a
one-line `message` up to 256 characters. Batch and rate-limit events on the phone.
Hub appends them to its automatic local diagnostic journal.
