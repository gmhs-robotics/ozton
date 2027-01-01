---
title: "Surface maps"
description: "Describe what a range sensor can see separately from where the chassis is allowed to travel."
---

## Decide which map needs the shape

| Feature | Optical map | Motion map |
| --- | --- | --- |
| Measured wall | Include its real height | Include for clearance if needed |
| Raised rail | Include its lower edge and height | Include if the chassis cannot pass beneath it |
| Keep-out area with no physical wall | Omit | Include |
| Moving game piece | Avoid treating it as a fixed landmark | Evaluate the planned route and changing field separately |

`SurfaceMap` starts empty. It stores vertical faces in field metres with heights measured above the floor. `MotionMap` uses the XY footprint and ignores vertical clearance.

## Build a wall and a buffer

This example places a wall at Y = 1 m and keeps the last 20 cm of the approach clear. All measurements are illustrative. Replace them with your survey.

```rust
use ozton::prelude::*;

fn practice_maps() -> Option<(SurfaceMap, MotionMap)> {
    let mut optical = SurfaceMap::new();
    let wall = Surface::wall(
        position_xy!(0 m, 1 m),
        position_xy!(1 m, 1 m),
        qty!(30 cm),
    )?;
    if !optical.add(wall) {
        return None;
    }
    let mut motion = MotionMap::from_localization(&optical);
    motion.add(Surface::rectangle(
        position_xy!(0 m, 80 cm),
        position_xy!(1 m, 1 m),
        qty!(30 cm),
    )?);
    Some((optical, motion))
}
```

Pass the optical map to the localization builder. The range sensor should see the wall at 1 m, never an artificial return at 80 cm. `from_localization` takes a snapshot, so add shared surfaces before making the copy.

## Check limits and clearance

- `Surface::wall` contributes one face. A convex polygon contributes one per edge. `SurfaceMap` supports 128 faces. Check the Boolean from `add` or `add_perimeter`, which adds four walls together.
- Use `with_base_height` for a raised surface. For example, a rail beginning 20 cm above the floor with height 5 cm spans 20–25 cm.
- For host-side path checks, `MotionMap::clearance` takes the footprint, field half-extents and margin. Account for the robot’s width through a turn as well as along a straight.

The maps provide geometry. You still choose the waypoints and verify the [motion](/docs/motion/) in simulation.

Use clearance checks to evaluate routes before deployment. During execution, let the route run and record contacts for review. Route cancellation is for explicit operator stops and configured timeouts.
