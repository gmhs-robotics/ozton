---
title: "Autonomous motion"
description: "Choose between a timed input, a feedback target and a prepared path. Bound the run and check the first failed stage."
---

## Start with the measurement you have

`Arcade::hold` uses the driver mixer for a fixed duration. It works on the bare two-motor model. If you need to move a measured distance, use a differential model with wheel geometry and a trusted [localization estimate](/docs/localization/).

In the 28002A starter, add this method inside `impl Drivetrain28002A`. Register it as a [route](/docs/routes/) and try it in simulation with a clear path.

```rust
async fn corner(&mut self, _context: RunContext) -> ControlResult {
    const DRIVE: Basic = Basic::new();
    DRIVE.forward(qty!(30 cm))
        .then(DRIVE.turn_by(qty!(90 deg)))
        .within(Duration::from_secs(5))
        .run(&mut self.drivetrain)
        .await?;
    Ok(())
}
```

The first target is 30 cm ahead of the starting pose. The second requests a left quarter turn relative to the heading at that stage. The five-second budget covers the chain. The example uses the starter’s imports, including `Motion` and `MotionOps` through the prelude.

## Pick the target deliberately

| If the instruction is… | Use |
| --- | --- |
| Advance or retreat along the chassis axis | `Basic::forward` or `backward` with a positive length |
| Face a field heading regardless of start | `turn_to` |
| Rotate by a signed amount | `turn_by` |
| Look at a coordinate | `face` with a field point |
| Turn first, then drive straight to a point | `turn_then_drive_to` |
| Approach a position and finish at a heading | `Basic::go_to_pose` or `Boomerang::to_pose` |
| Track a prepared trajectory | `PurePursuit`, `Ramsete` or `LtvLqr` with `follow` |

These are direct commands. Check the route against your footprint and [motion exclusions](/docs/surface-maps/) before execution. A target across a goal will not cause an automatic detour.

## Finish a prepared path

By default, `follow(path)` keeps the selected follower in control through the endpoint. Pure Pursuit extends its steering preview along the final tangent. RAMSETE and LTV-LQR request zero speed when their timed reference ends. A rolling handoff still requires the configured position and heading tolerances. A stop also requires the velocity and settling tolerances. A miss can time out without advancing the route.

Use `LtvLqr::new().with_terminal_pose_correction(true).follow(path)` when there is room to turn or reverse near the endpoint. This allows a separate pose controller to finish within the original stage timeout. The same option works on `PurePursuit` and `Ramsete`.

For a tool that must land on a target, `with_arrival_reference(point)` checks the endpoint tolerance at the same robot-local point on both the measured and planned poses. Express the point in metres to the right and forward of the drive origin. Heading and settling checks still apply.

When a reversal delays a timed start, `LtvLqr::with_maximum_reference_lead` limits how far the reference can advance along the path ahead of measured progress. The reference and feedback gains slow together. The stage timeout still uses elapsed time.

## Tune one stage

Start with one straight segment and a turn from a repeatable pose. Record wheel travel, estimated pose and motion error. Compare the estimate with simulation truth before adjusting `DriveTuning`.

- **Unlocalized** means the controller could not use a trusted pose. Check initialization, registration and feedback gaps.
- **Timeout** means the command ran out of time. Look for saturated output, wheel slip or a target outside the reachable area. `with_timeout` sets the controller’s stage timeout. `within` bounds the whole operation.
- **Overshoot** with accurate tracking calls for checking approach speed, braking and settling together. Change one setting, repeat the run and compare the first crossing and final error.

Keep tuned gains in your robot project. When a motion returns an error, propagate it with `?` so the route stops before its next mechanism action.
