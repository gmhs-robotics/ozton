---
title: "Build Rust-only firmware"
description: "Wire V5 hardware in Rust and build firmware with Cargo."
---

Use `#[ozton::main]` without a path to receive vexide's owned `Peripherals`. Declare ports, motor directions, chassis dimensions, and sensor mounts in your application code. Build and run the project with your V5 Cargo workflow. Hub projects use a [CAD model](/docs/hub/) for their hardware.

```rust
use ozton::{
    runtime::{InitResult, Runtime},
    vexide::{
        math::Direction,
        prelude::Peripherals,
        smart::motor::{Gearset, Motor},
    },
};

struct Robot {
    _drive_motor: Motor,
}

#[ozton::main]
async fn main(devices: Peripherals) -> InitResult<Runtime<Robot>> {
    let drive_motor = Motor::new(devices.port_1, Gearset::Green, Direction::Forward);
    Ok(Runtime::new(Robot { _drive_motor: drive_motor }))
}
```

For an existing YAML-based application, move device initialization and measurements into Rust for this workflow. To keep using Hub, import your CAD, recreate the wiring in the Robot workspace, and use `#[ozton::main("cad/robot.ozcad")]`.
