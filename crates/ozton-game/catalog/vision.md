# Ozton VEX GPS field map

[`game.toml`](game.toml) under `[vision]` supplies the Hub comparison view and the iPhone Metal GPS localization map. `schema_version` defines the map schema. The pair `id` and `revision` identifies the exact field geometry (`ozton-vex-gps` revision 1). Increment `revision` when changing strip geometry or adding/removing fixed field landmarks. Hub and phone must agree before using a projected view.

After editing `[vision]`, regenerate the typed GPS and tag layout constants for the phone from the repository root. Commit the generated Swift file with the map. CI runs the same command with `--check` to detect drift. The iOS app uses these constants offline.

```sh
cargo run --locked -p ozton-scene --no-default-features --example field_swift -- --write
```

The origin is at the center of the floor. All points are in meters in the order `(right, forward, up)`. A horizontal field heading of zero faces forward. The four stock VEX GPS wall strips line the perimeter walls (`id` 1–4). Each strip's `start_top_corner_m` points to the top-left edge of column 0 when viewed from inside the field, and `column_tangent` runs to the right along the strip. The top and bottom rows have complementary polarity. To generate the top row, use 255 LFSR steps: for each step append the low bit then its complement, then shift right and insert the parity of `state & lfsr_tap_mask` at bit 7. Each strip begins at `phase` in that repeating sequence.

No custom field AprilTags are part of the active field map. Camera pose is solved solely from the stock VEX GPS wall strips.

The AprilTag settings define the `tag36h11` bit layout and reserves IDs `200–255` for separate robot-mounted tags. The phone can detect and outline robot tags on Metal without allowing them to affect field camera pose. The tag family data comes from the [AprilRobotics tag36h11 definition](https://github.com/AprilRobotics/apriltag/blob/v3.4.5/tag36h11.c), under the [bundled AprilTag license](../../../ios/OztonHub/Vision/AprilTag/apriltag-LICENSE.txt).
