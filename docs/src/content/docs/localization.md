---
title: "Tracking and localization"
description: "Turn measured wheel and sensor changes into a field pose, then check that pose against an independent observation."
---

## Initialize the CAD drivetrain

In a project configured like the [28002A example](https://github.com/gmhs-robotics/ozton/blob/main/examples/drivetrain-28002a/src/main.rs), the entry point takes `hw: Hardware` with `#[ozton::main("cad/robot.ozcad")]`. Inside that function, initialize tracking before building the estimator.

```rust
let drive = hw.drivetrain;
let tracking = Tracking::new(drive.tracking).await?;
let localization = LocalizationBuilder::new()
    .with_velocity_estimator(drive.velocity)
    .build(&tracking)?;
localization.set_pose(position_xyh!(1.2 m, 0 m, 0 deg))?;
let drivetrain = Drivetrain::new(drive.model, tracking, localization);
```

This pose matches the starter’s default start. If you move the simulated chassis, update the initial estimate to match for a baseline run. For a deliberate localization test, record how far you offset it.

Store the drivetrain on the robot. `Runtime::with_drivetrain` registers its stop behavior and starts the configured localization worker. An additional loop updating the same estimator would count samples twice.

## Choose feedback

- **Wheel encoders** measure rotation. Converting turns to travel depends on wheel diameter, gearing and direction. Slip breaks the relationship between encoder travel and chassis travel.
- **Inertial heading** can help separate a pivot from unequal wheel slip. Check its sign through a known turn.
- **Distance sensors** need their own surveyed positions and bearings, plus physical surfaces at beam height. Supply a [surface map](/docs/surface-maps/) with `with_surface_map`.
- **Velocity estimation** provides rate feedback. A smooth rate trace alone cannot establish an absolute field position.

`localization.pose()` returns an `Option<Pose>`. Handle missing pose explicitly. Feedback motions also check trust. Assigning an arbitrary origin after lost feedback would give every later target the wrong frame.

## Trace a drifting turn

| Observation in replay | First check |
| --- | --- |
| Constant offset from the first sample | Start pose, registration and tracking origin |
| Error grows with straight travel | Wheel circumference and gear ratio |
| Error grows with each pivot | Effective track width, heading sign and slip |
| A single distance beam disagrees | That sensor’s yaw, height, timestamp and occlusion |
| All traces jump after a blank interval | Session clock, sample continuity and reset events |

Compare a straight drive, an in-place turn and a return drive. Use [replay](/docs/recording/) to find the first disagreement. A phone pose is useful only while the field and robot tag are both registered in the relevant frame. Keep camera observations independent of the estimator you are testing.
