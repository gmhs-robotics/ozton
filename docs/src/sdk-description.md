# Robot description (`robot.yaml`)

`sdk/ozton-robot` defines a lean YAML hardware schema (`robot.yaml`) shared between Ozton Hub's 3D preview, device configurator, and host tooling. It describes **physical geometry and smart devices** while keeping robot behavior, mechanisms, and control loops in Rust.

## Example `robot.yaml`

```yaml
schema_version: 1
name: MyRobot
geometry:
  left: !in 7.5
  right: !in 7.5
  rear: !in 7.25
  front: !in 7.75
  height: !mm 340.0
  tracking_origin:
    - !mm 0.0
    - !mm 0.0
    - !mm 0.0
devices:
  front_left:
    port: 1
    kind: motor
    gearset: blue
    reversed: true
    label: Front Left
  front_right:
    port: 2
    kind: motor
    gearset: blue
    label: Front Right
  imu:
    port: 10
    kind: inertial
    label: Chassis IMU
  front_range:
    port: 14
    kind: distance
    label: Front Range
    mount:
      right: !mm 0.0
      forward: !mm 155.0
      up: !mm 95.0
      yaw: !deg 0.0
  radio:
    port: 21
    kind: radio
    label: Radio
```

## Supported device kinds

Ozton intentionally models the smart devices used on competition robots:

| `kind` | Description | Options |
| --- | --- | --- |
| `motor` | V5 Smart Motor | `gearset` (`red`, `green`, `blue`, `exp`), `reversed`, optional `mount` |
| `rotation` | Rotation Sensor | `reversed`, optional `mount` |
| `inertial` | Inertial Sensor (IMU) | optional `mount` |
| `distance` | Distance Sensor (range) | optional `mount` |
| `radio` | V5 Radio | optional `mount` |

Each port `1`–`21` must be unique. Ozton Hub validates `robot.yaml` live and highlights any conflicts or missing extents immediately.

## Units

Length fields support `m`, `mm`, `cm`, `in`, and `ft`. Angle fields support `deg` and `rad`. The **Robot** tab in Ozton Hub lets you switch display units on the fly while preserving exact values.

## Geometry rules

- Extents (`left`, `right`, `rear`, `front`) are finite, non-negative distances from the survey origin and must produce a non-zero width and length.
- `tracking_origin` shifts the reported pose origin relative to the survey frame (with `up == 0`).
- `height`, when provided, must be finite and positive.
- Mount coordinates follow Ozton's standard frame: **right, forward, up**, with **yaw CCW from forward**. See [Coordinates and units](coordinates.md).
