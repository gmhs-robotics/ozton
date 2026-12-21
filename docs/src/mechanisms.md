# Mechanisms and background work

Keep each lift, intake, or other subsystem in its own struct. A mechanism owns its motors, position references, and mechanical limits, allowing the robot to borrow the drivetrain and mechanisms independently when coordinating autonomous routines.

## Async coordination & event scoping

- Short synchronous commands or a scoped `TaskSlot` with an owned handle let scoring and driving run concurrently.
- Do **not** keep a mutable `RefCell` borrow alive across an `.await`.
- `TaskSlot` work is scoped to the current event activation and stops when modes change. Raw detached vexide tasks are **not** automatically scoped by Ozton.
- Use `stop` to define disabled/fault behavior and `mode_changed` to clear transient software state. Do not assume a latched motor command clears automatically when transitioning directly between enabled modes — driver control must take explicit ownership of its outputs.

## Hardware-agnostic device interfaces

Ozton separates actuation and sensing into composable traits under `ozton::drivetrain::device` (also re-exported via `ozton::runtime::device`):

| Trait | Role |
| --- | --- |
| `VoltageOutput` | Normalized/SI voltage command output |
| `ReadPosition` / `SetPosition` | SI-valued position read and tare/reset |
| `ReadVelocity` / `ReadTorque` | Measured velocity and torque feedback |
| `HasBraking` | Brake mode control (`Coast`, `Brake`, `Hold`) |
| `MotorOutput` | Combines `VoltageOutput` and `HasBraking` with matching error types |

`PidMotor::apply` accepts external feedback, while `PidMotor::update` reads position and velocity directly from the device. Neither requires a VEX motor, so tracking wheels, mechanism encoders, and simulated actuators share the exact same SI interfaces.

## Example pattern

```rust,ignore
use ozton::runtime::device::{HasBraking, VoltageOutput};

pub struct Intake<M> {
    motor: M,
}

impl<M: VoltageOutput + HasBraking> Intake<M> {
    pub fn set_percent(&mut self, effort: f64) -> Result<(), M::Error> {
        self.motor.set_voltage(qty!((12.0 * effort.clamp(-1.0, 1.0)) V))
    }

    pub fn stop(&mut self) -> Result<(), M::Error> {
        self.motor.set_voltage(qty!(0 V))
    }
}
```
