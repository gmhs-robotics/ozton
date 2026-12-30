---
title: "Drivetrains and controls"
description: "Choose a drive model, map the sticks and isolate a wiring problem before tuning the robot."
---

## What the drivetrain owns

`Drivetrain::new(model, tracking, localization)` keeps the drive hardware and its feedback together. The model turns a chassis demand into wheel commands. Tracking reads sensors. Localization estimates a field pose. A controller creates an action and borrows this state while the action runs.

The [two-motor program](/docs/getting-started/) uses `Differential::new(left, right)` with one motor per side and `()` for each feedback argument. The [CAD starter](/docs/localization/) uses a generated model, encoder tracking and localization. Register either with `.with_drivetrain(|robot| &mut robot.drivetrain)` so the runtime can stop the chassis on mode changes.

## Choose a driver mapping

| Controller | Input fields | Response |
| --- | --- | --- |
| `Arcade` | `forward`, `turn` | Separate throttle and steering |
| `Tank` | `left`, `right` | Independent sides |
| `Curvature` | `throttle`, `turn` | Steering scales with throttle above the quick-turn threshold |
| `Holonomic` | `right`, `forward`, `turn` | Lateral and forward travel on a capable drive such as `Mecanum` |

`Holonomic::new().field_centric()` uses measured heading to rotate field inputs into the chassis frame. It requires heading feedback. Omni rollers on a differential chassis allow sideways slip but give you no commanded strafe axis.

## Try tank steering

Replace the body of `driver` in the first program. Keep the same motor setup and route.

```rust
const TANK: Tank = Tank::new().with_deadband(0.05);
TANK.drive(|| {
    self.controller.state().map(|input| TankInput {
        left: input.left_stick.y(),
        right: input.right_stick.y(),
    })
})
.run(&mut self.drivetrain)
.await?;
Ok(())
```

The closure runs once per control tick. Return the controller read result so a disconnect can end the drive and brake. The mixer clamps finite axes to −1 through +1. A deadband must be at least zero and less than one. Start small and check the sticks at rest.

## Diagnose one axis at a time

1. Command equal positive input. If the chassis pivots, check left and right assignments and which motor is reversed.
2. Compare wheel travel signs with physical forward motion. A reversed encoder can make an otherwise straight run look like a turn.
3. Try a turn with zero forward input. If it turns correctly under stick control but misses commanded headings, inspect [tracking and localization](/docs/localization/).
4. Add assists individually with `.with_assist(...)`. For example, `HeadingHold` needs heading feedback and `AntiTip` needs tilt. Repeat the same input before and after enabling each assist.
