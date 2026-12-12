# Drivetrains and assists

Ozton separates **how your chassis moves** (`Drive`, `Differential`, `Mecanum`) from **how you track it** (`Tracking`, `Localization`) and **how driver inputs are shaped** (`DriveAssist`).

## Drivetrain models

### Differential (tank / arcade)

`Differential` owns left and right motor groups. Every motor on a side moves together:

```rust,ignore
use ozton::prelude::*;
use vexide::prelude::*;

let drive = Differential::new(
    [
        Motor::new(p.port_1, Gearset::Blue, Direction::Reverse),
        Motor::new(p.port_2, Gearset::Blue, Direction::Reverse),
        Motor::new(p.port_3, Gearset::Blue, Direction::Forward),
    ],
    [
        Motor::new(p.port_4, Gearset::Blue, Direction::Forward),
        Motor::new(p.port_5, Gearset::Blue, Direction::Forward),
        Motor::new(p.port_6, Gearset::Blue, Direction::Reverse),
    ],
);
```

When multiple subsystems share motors (for example, a PTO or shared gearbox), declare them with `shared_motors!` and pass gearing ratios in motor order.

### Mecanum (holonomic)

For X-drive or mecanum robots that support strafing, use `Mecanum`, which implements `LateralDrive` so lateral commands flow cleanly through both driver control and holonomic motion controllers.

## Driving commands

`Drive::drive_vector` is the core normalized interface:

```rust,ignore
// DVec2::new(strafe, forward), turn — each typically in -1.0..=1.0
drive.drive_vector(DVec2::new(0.0, forward), turn)?;
```

- On a `Differential` drive, `strafe` is ignored and only `forward` and `turn` apply.
- On a `LateralDrive` (`Mecanum`), `strafe` commands right/left velocity.
- Call `drive.stop_now()?` whenever input is unavailable or a route exits.

## Assembling a full `Drivetrain`

Once you have a drivetrain model, `Tracking`, and `Localization`, combine them into a single `Drivetrain`:

```rust,ignore
let tracking = Tracking::new((drive_encoders, tracking_wheel, imu, range_sensors)).await;
let localization = LocalizationBuilder::new()
    .surface_map(Field::PORTABLE.surface_map())
    .build();

let mut drivetrain = Drivetrain::new(drive, tracking, localization);
```

`Drivetrain` provides unified access to pose estimation, motion controllers, and safe stopping.

## Driver control and assists

Ozton's `motion` module provides ready-to-use input helpers and composable drive assists:

- **Input mapping:** `Arcade`, `Tank`, `Curvature`, `deadzone`, and `button_edge`.
- **Assist transforms:** `HeadingHold`, `AntiTip`, and `AssistedDriver`.

```rust,ignore
use ozton::prelude::*;

let deadband = 0.05;
let forward = deadzone(input.left_stick.y(), deadband);
let turn = deadzone(input.right_stick.x(), deadband);
drivetrain.drive_vector(DVec2::new(0.0, forward), turn)?;
```

Keep mechanism-specific assists (for example, slowing drive speed when a lift is raised) inside your robot crate next to the mechanism that owns the sensor.

## Braking modes

Use `BrakeMode` (`Coast`, `Brake`, `Hold`) via `BrakeMotors` / `HasBraking` to switch stopping behavior explicitly between autonomous routines and driver control.
