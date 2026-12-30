//! Drivetrain actuation models.

use glam::DVec2 as Vec2;
use ozton_math::desaturate;

mod command;
pub use command::{ChassisCommand, ChassisFault};

#[cfg(feature = "vex")]
pub(crate) mod actuation;
#[cfg(feature = "vex")]
mod differential;
#[cfg(feature = "vex")]
mod mecanum;

#[cfg(feature = "vex")]
pub use differential::{Differential, chassis_footprint};
#[cfg(feature = "vex")]
pub use mecanum::Mecanum;

pub use crate::WheelFeedback;
#[cfg(feature = "vex")]
pub use crate::{DriveConfigError, WheelGearing, WheelSpeedError};

/// Normalized robot-relative actuation. Positive Y drives forward, positive X
/// strafes right on holonomic drives, and positive turn rotates right.
pub trait Drive {
    type Error;

    fn drive_vector(&mut self, vector: Vec2, turn: f64) -> Result<(), Self::Error>;

    fn supports_lateral(&self) -> bool {
        false
    }

    fn apply_command(&mut self, command: ChassisCommand) -> Result<(), ChassisFault<Self::Error>> {
        match command {
            ChassisCommand::Effort { translation, yaw } => {
                command::apply_effort(self, translation, yaw)
            }
            ChassisCommand::Brake(crate::BrakeMode::Coast) => {
                self.stop_now().map_err(ChassisFault::Device)
            }
            _ => Err(ChassisFault::Unsupported),
        }
    }

    fn stop_now(&mut self) -> Result<(), Self::Error> {
        self.drive_vector(Vec2::ZERO, 0.0)
    }
}

pub use ozton_tracking::odometric::DriveEncoders;

/// Explicit geometry policy required by field-relative motion.
pub trait MotionGeometry {
    fn footprint(&self) -> Option<crate::Footprint>;
}

impl MotionGeometry for crate::Footprint {
    fn footprint(&self) -> Option<crate::Footprint> {
        Some(*self)
    }
}

/// Explicit permission to use pose motion without a configured footprint.
#[derive(Clone, Copy, Debug, Default)]
pub struct UnboundedMotion;

impl MotionGeometry for UnboundedMotion {
    fn footprint(&self) -> Option<crate::Footprint> {
        None
    }
}

/// A model capable of lateral motion.
pub trait LateralDrive: Drive {}

/// A model that can limit its own commands using its installed actuators' capacity.
pub trait Balancing: Drive {
    fn balance(&self, command: &mut [f64; 2]) -> Result<(), Self::Error>;
}

/// Mix normalized arcade axes into tank commands.
pub fn arcade_mix(throttle: f64, turn: f64) -> [f64; 2] {
    desaturate([throttle + turn, throttle - turn], 1.0)
}

/// Convert two differential wheel commands to forward and turn axes.
pub fn tank_axes([left, right]: [f64; 2]) -> (f64, f64) {
    (left * 0.5 + right * 0.5, left * 0.5 - right * 0.5)
}
