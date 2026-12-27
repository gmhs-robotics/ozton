//! Portable actuator adapter for a reusable Ozton control axis.

use std::time::Duration;

use ozton_drivetrain::BrakeMode;
use ozton_math::{
    control::axis::{AxisController, AxisSample, Target},
    uom::si::{electric_potential::volt, f64::ElectricPotential},
};

use crate::device::{MotorOutput, ReadPosition, ReadVelocity, VoltageOutput};

#[derive(thiserror::Error, Debug)]
pub enum MotorError<E> {
    #[error("motor fault: {0}")]
    Device(E),
    #[error("invalid motor feedback")]
    InvalidFeedback,
}

/// Controls a motor in output radians and radians per second.
pub struct PidMotor<M: MotorOutput> {
    pub motor: M,
    controller: AxisController,
    output_per_motor: f64,
    brake: BrakeMode,
}

impl<M: MotorOutput> PidMotor<M> {
    pub fn new(
        motor: M,
        controller: AxisController,
        output_per_motor: f64,
        brake: BrakeMode,
    ) -> Option<Self> {
        if !output_per_motor.is_finite() || output_per_motor <= 0.0 {
            return None;
        }
        Some(Self {
            motor,
            controller,
            output_per_motor,
            brake,
        })
    }

    /// Configures a mechanism with a 1:1 output ratio and active holding on stop.
    pub fn builder(motor: M, controller: AxisController) -> PidMotorBuilder<M> {
        PidMotorBuilder::new(motor, controller)
    }

    /// Use this with either the integrated encoder or an independently sampled joint encoder.
    pub fn apply(
        &mut self,
        sample: AxisSample,
        target: Target,
        dt: Duration,
    ) -> Result<ElectricPotential, MotorError<<M as VoltageOutput>::Error>> {
        let Some(volts) = self.controller.update(sample, target, dt) else {
            self.stop().map_err(MotorError::Device)?;
            return Err(MotorError::InvalidFeedback);
        };
        let maximum = self.motor.max_voltage();
        if !maximum.value.is_finite() || maximum.value <= 0.0 {
            self.stop().map_err(MotorError::Device)?;
            return Err(MotorError::InvalidFeedback);
        }
        let voltage =
            ElectricPotential::new::<volt>(volts.value.clamp(-maximum.value, maximum.value));
        if let Err(error) = self.motor.set_voltage(voltage) {
            let _ = self.stop();
            return Err(MotorError::Device(error));
        }
        Ok(voltage)
    }

    pub fn update(
        &mut self,
        target: Target,
        dt: Duration,
    ) -> Result<ElectricPotential, MotorError<<M as VoltageOutput>::Error>>
    where
        M: ReadPosition<Error = <M as VoltageOutput>::Error>
            + ReadVelocity<Error = <M as VoltageOutput>::Error>,
    {
        let sample = self.motor.position().and_then(|position| {
            self.motor.velocity().map(|velocity| AxisSample {
                position: position * self.output_per_motor,
                velocity: velocity * self.output_per_motor,
            })
        });
        match sample {
            Ok(sample) => self.apply(sample, target, dt),
            Err(error) => {
                let _ = self.stop();
                Err(MotorError::Device(error))
            }
        }
    }

    pub fn stop(&mut self) -> Result<(), <M as VoltageOutput>::Error> {
        self.controller.reset();
        self.motor.apply_brake(self.brake)
    }
}

/// Configures device gearing and stop behavior before creating an actuator.
/// Use Coast for mechanisms that must not actively press against a stowed stop.
pub struct PidMotorBuilder<M: MotorOutput> {
    motor: M,
    controller: AxisController,
    output_per_motor: f64,
    brake: BrakeMode,
}

impl<M: MotorOutput> PidMotorBuilder<M> {
    pub fn new(motor: M, controller: AxisController) -> Self {
        Self {
            motor,
            controller,
            output_per_motor: 1.0,
            brake: BrakeMode::Hold,
        }
    }

    /// Positive output revolutions per motor revolution.
    #[must_use]
    pub fn with_output_ratio(mut self, output_per_motor: f64) -> Self {
        self.output_per_motor = output_per_motor;
        self
    }

    #[must_use]
    pub fn with_brake(mut self, brake: BrakeMode) -> Self {
        self.brake = brake;
        self
    }

    pub fn build(self) -> Option<PidMotor<M>> {
        PidMotor::new(
            self.motor,
            self.controller,
            self.output_per_motor,
            self.brake,
        )
    }
}
