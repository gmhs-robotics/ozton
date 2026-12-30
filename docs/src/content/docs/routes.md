---
title: "Autonomous routes"
description: "Give each routine a name, choose the starting positions it supports and select it before autonomous begins."
---

## Add a second choice

A route is an async method on your robot. Add this one inside `impl Robot` in the [two-motor example](/docs/getting-started/). It uses the same arcade controller and a short reverse command.

```rust
async fn retreat(&mut self, _context: RunContext) -> ControlResult {
    let input = ArcadeInput { forward: -0.20, turn: 0.0 };
    ARCADE.hold(input, Duration::from_millis(300))
        .run(&mut self.drivetrain)
        .await?;
    Ok(())
}
```

Replace the existing `.routes(...)` call on `Runtime` with this list.

```rust
.routes([
    Route::new("Forward", Robot::forward),
    Route::new("Retreat", Robot::retreat).side(Side::Right),
])
```

Rebuild. Select the right side in the route selector and check that both labels appear. On the left, **Retreat** is filtered out. If no route is selected when autonomous begins, the runtime reports **Autonomous disabled**. Selection does not start the robot.

## Describe the start

`RunContext` carries the selected alliance, side, setup, perimeter, mode and field transform. Use `.setup(Setup::Match)` for a match-only routine, `.alliance(Alliance::Blue)` for a match alliance restriction, or `.starts(...)` for an explicit list of allowed alliance and side pairs.

`.base(Alliance::Blue, Side::Right)` describes the authored start. Set a transform with `.mirror_with(...)` or use `.mirror_override()` with the `override` feature. Apply the resulting transform to field-relative motions inside your routine.

```rust
Basic::new()
    .go_to(position_xy!(80 cm, 40 cm))
    .mirrored(context.mirror)
    .run(&mut self.drivetrain)
    .await?;
```

This fragment assumes a localized differential drive and a parameter named `context`. Mirroring transforms the point. A relative distance stays the same, while a reflection can reverse a signed turn. Transform each target once.

## Verify the selection

Use distinct labels so the Brain, simulation and recording all identify the same routine. In the [simulator](/docs/simulator/), check every allowed start and confirm that the first turn clears the field hardware. [Behavior profiles](/docs/testing/) can measure the result. Add or change routes in Rust and rebuild before looking for them in Hub.
