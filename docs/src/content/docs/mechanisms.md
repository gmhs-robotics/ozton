---
title: "Mechanisms and tasks"
description: "Coordinate an intake, lift or other subsystem with a drive command and handle a mode change halfway through."
---

## Give each device one owner

Move the motor or pneumatic output into a mechanism struct during initialization. Store that struct alongside the drivetrain. With named wiring, a field such as `hw.intake.roller` moves once. A motor already claimed by the drivetrain cannot also serve as an independent mechanism handle.

Keep actuator writes in one place. A route and a driver callback can call the same mechanism methods in their respective modes. If a subsystem needs a continuous update loop, give the loop ownership of the device and send it requests. A second writer could immediately undo a stop.

## Choose when to run the action

| Timing | Motion operation |
| --- | --- |
| Issue a quick, fallible command between stages | `then_action` |
| Wait for a fallible operation with the drivetrain stopped | `then_async` |
| Continue into another drive stage | `then` |
| Limit the total time available | `within` |

For example, assume your robot defines a synchronous `intake.start()` returning a fallible result with a standard error. Borrow the intake separately from the drive. This fragment runs inside a localized route.

```rust
let intake = &mut self.intake;
Basic::new()
    .forward(qty!(20 cm))
    .then_action(|| intake.start())
    .then(Basic::new().backward(qty!(10 cm)))
    .within(Duration::from_secs(3))
    .run(&mut self.drivetrain)
    .await?;
```

Keep a synchronous action short. For an operation that waits on a limit switch, use an async action with a deadline and propagate a missing-switch error.

## Plan for interruption

A mode change can drop a route during any await. Code after that await may never run. Register application cleanup with `Runtime::on_stop` and use `on_fault_stop` if the mechanism needs different handling after a fault. The fault path falls back to the regular stop hook when no fault hook is installed. Both hooks receive `&mut Robot` and return immediately. Surface any device error from cleanup.

Test the normal finish, an early disable and a failed sensor read in simulation. Watch the mechanism command after each transition. Check that no background task resumes the previous request when driver control starts.
