//! Chassis-level commands shared by operator and autonomous controllers.

use glam::DVec2;
use ozton_math::uom::si::f64::{AngularVelocity, Velocity};

use crate::{BrakeMode, Drive, WheelCommand};

/// Body axes: +X right, +Y forward; positive yaw is counterclockwise.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ChassisCommand {
    Effort {
        translation: DVec2,
        yaw: f64,
    },
    Velocity {
        lateral: Velocity,
        forward: Velocity,
        yaw: AngularVelocity,
    },
    /// Differential-specific independent actuation (e.g. swing turns).
    Wheels([WheelCommand; 2]),
    Brake(BrakeMode),
}

impl ChassisCommand {
    pub const fn effort(x: f64, y: f64, yaw: f64) -> Self {
        Self::Effort {
            translation: DVec2::new(x, y),
            yaw,
        }
    }
}

#[derive(thiserror::Error, Debug)]
pub enum ChassisFault<E> {
    #[error("Invalid chassis command or calibration")]
    InvalidCommand,
    #[error("Command is unsupported by this drivetrain")]
    Unsupported,
    #[error("{0}")]
    Device(E),
}

pub(super) fn apply_effort<D: Drive + ?Sized>(
    drive: &mut D,
    translation: DVec2,
    yaw: f64,
) -> Result<(), ChassisFault<D::Error>> {
    if !translation.is_finite() || !yaw.is_finite() {
        return Err(ChassisFault::InvalidCommand);
    }
    if translation.x != 0.0 && !drive.supports_lateral() {
        return Err(ChassisFault::Unsupported);
    }
    // Legacy normalized voltage mixing uses clockwise-positive steer.
    drive
        .drive_vector(translation, -yaw)
        .map_err(ChassisFault::Device)
}
