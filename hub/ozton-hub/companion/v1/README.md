# Ozton Field Companion protocol v1

The Hub is the HTTP server. Paste the Hub URL and pairing token into the companion. Use loopback for local testing or a private Tailscale link for devices. There is no discovery. The listener is opt-in and each start generates a fresh token. HTTP is carried inside the mesh tunnel. This protocol is for direct private use.

Every request uses `Authorization: Bearer <token>`. All routes are under `/v1`. Clients should accept additive JSON fields, surface non-2xx responses, and avoid retrying old camera data. No robot controls are exposed.

| Method and route | Format | Successful response |
| --- | --- | --- |
| `GET /v1/status` | No body | 200 JSON, see status.json |
| `POST /v1/cameras/{id}/frame` | `Content-Type: image/jpeg`, JPEG body, `X-Ozton-Sequence` unsigned decimal starting at 1 | 204 |
| `POST /v1/cameras/{id}/pose` | `Content-Type: application/json`, see pose.json | 204 |

Keep a stable UUID string per publisher, lowercased before use. IDs may contain 1–64 ASCII letters, digits, underscores or hyphens (case-sensitive). Send sequentially for each camera and discard frames while an upload is in flight. A sequence may skip values and must increase separately for frames and poses for the lifetime of that ID on a listener. On publisher restart, use a new UUID. A stale sequence returns 409. The Hub keeps the newest frame and newest pose, expires inactive publishers after 30 seconds and supports up to 8 concurrent publishers. Capacity returns 429.

Send upright, orientation-corrected JPEGs no larger than 1 MiB and at most 1280 pixels per side. Aim for 5 frames per second with a short request timeout. Hub rejects malformed JPEGs. The camera view marks old data stale after 2 seconds. The synthetic [frame.jpg](frame.jpg) fixture can be sent as a request body.

Pose upload is optional. Only send pose observations when field alignment is available. Use meters and radians, origin at field center, +x right, +y forward, heading zero forward and positive turning left. For optical camera localization, report the optical center projected onto the field plane and the heading of the projected viewing direction. Pose sequence reflects observation order. The Hub uses arrival time for freshness. Pose is external comparison data shown in a camera view, separate from robot localization. There is no pose fusion, clock synchronization, or field calibration in this protocol.

Add the optional `projection` object from [projection.json](projection.json) to render the field from the camera's viewpoint. Include the `field_map` ID and revision of the exact [field map](../field-map/README.md) used for the pose. Send the JPEG first, then its pose with `frame_sequence` equal to the JPEG's `X-Ozton-Sequence`. Omit the projection if the pose came from another capture or calibrated intrinsics are unavailable. The projection contains the optical center's positive height in meters, and perpendicular unit `forward` and `up` vectors in field (right, forward, up) order. Use the viewing direction and the direction toward the top of the upright JPEG. Express positive focal lengths `fx`, `fy` and the principal point `cx`, `cy` in fractions of the upright JPEG width and height respectively, with the origin at its top-left and image Y increasing downward. The principal point must be within the image. Apply capture orientation and image cropping to these intrinsics before publishing.

The Hub pairs this pose with the latest JPEG from the same publisher when the sequence and field map match. It keeps the last aligned pair visible for up to two seconds while newer video arrives. Following mode then shows live video and reports no fix until the next aligned pair. Invalid projection values or an explicit field map mismatch return 400. A well-formed pose can still update the pose inspector when it omits the field map or its JPEG is unavailable.

Status reports the Hub's field map ID and revision alongside current session IDs, display titles, and source kinds (`usb`, `replay`, `simulation`, `camera`). The session list may be empty. It is read-only and suitable for connection verification and a field-side session list. Poll no more than once per second.

## Optional tripod robot reference

A pose upload may include `robot_reference` alongside its normal camera pose and
projection. The object describes a robot measured in that same JPEG exposure.
The projection's current JPEG sequence and exact field map identity are required.
Publish the reference only for a valid, explicitly locked tripod calibration and
unique, valid chassis tag observation. Omit it on loss of tracking or lock.

See [robot-reference.json](robot-reference.json) for the object.

Use a new lowercase UUID for every lock. Tag IDs 200–255 use tag36h11.
Position is the Ozton robot origin in the mapped field, in meters. Heading
is in radians with zero along +y and positive left. Capture time is the
phone's exposure timestamp in Unix microseconds, increasing within a lock. Send
one reference per JPEG and express heading in `[-π, π]`.
Confidence is a bounded geometry quality score from 0 to 1. It is not a
probability or accuracy guarantee. Reprojection RMS is in full capture pixels.
The Hub keeps these observations separate from robot telemetry. Replay comparison
requires explicit clock alignment using shared events.
