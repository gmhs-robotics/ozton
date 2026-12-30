---
title: "Describe a robot without CAD"
description: "Use a measured footprint and named Smart Ports to generate typed Rust hardware from robot.yaml."
---

## Create the file

Start with a blank project. In **Robot**, choose **Create robot.yaml** or save the following as `robot.yaml` beside `Cargo.toml`. These are sample dimensions for a two-motor chassis with a forward-facing distance sensor.

```yaml
schema_version: 1
name: Practice chassis
geometry:
  left: 7 in
  right: 7 in
  front: 8 in
  rear: 6 in
  height: 180 mm
  tracking_origin: [0, 0, 0]
devices:
  left_motor:
    port: 1
    kind: motor
    gearset: green
    reversed: true
  right_motor:
    port: 2
    kind: motor
    gearset: green
  front_range:
    port: 3
    kind: distance
    mount:
      right: 0
      forward: 170 mm
      up: 90 mm
      yaw: 0 deg
```

Measure all four extents outward from one survey origin. This example is 14 inches wide and 14 inches long. Its centre sits one inch forward of the origin. `tracking_origin` is a right, forward, up offset from that same datum. Its Z value must be zero.

## Use the generated hardware

Keep the imports, `Robot` and its methods from [Your first robot](/docs/getting-started/). Replace the entire annotated `main` function with this one.

```rust
#[ozton::main("robot.yaml")]
async fn main(hw: Hardware) -> InitResult<Runtime<Robot>> {
    let model = Differential::new([hw.left_motor], [hw.right_motor]);
    let robot = Robot {
        drivetrain: Drivetrain::new(model, (), ()),
        controller: hw.controller,
    };
    Ok(Runtime::new(robot)
        .with_ui(Ui::builder(hw.display).build())
        .with_drivetrain(|robot| &mut robot.drivetrain)
        .driver(Robot::driver)
        .routes([Route::new("Forward", Robot::forward)]))
}
```

The entry point reads the file at compile time. This example uses the motors but leaves `hw.front_range` unused. A surveyed sensor is wrapped in `Mounted`. Add it to your tracking sources when you are ready to use its readings. YAML gives the firmware device and footprint information. A full rigid-body simulation still needs a [CAD assembly](/docs/sim-components/).

## Validate the survey

- Use `m`, `cm`, `mm`, `in` or `ft` for lengths and `deg` or `rad` for angles. Only numeric zero may omit a unit.
- Give each device a unique ID and a unique port from 1 through 21. Without a separate `wiring` section, IDs become Rust field names.
- Motor gearsets are `red`, `green`, `blue` and `exp`. A `rotation` sensor may be reversed. Omit gearset and reversal for `distance`, `inertial` and `radio`.
- A mount needs all four fields. Its height must be nonnegative. The survey’s optional chassis height must be positive.

If you group devices in Hub, use the saved names, such as `hw.intake.roller`. Each non-radio device then needs a wiring entry. Save and rebuild after renaming a field or moving a port.
