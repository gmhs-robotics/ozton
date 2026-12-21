//! Hardware-independent path tracking laws.
mod boomerang;
mod unicycle;
pub use boomerang::Boomerang;
pub use unicycle::{LqrSchedule, LtvLqr, Ramsete};

use crate::{
    geometry::{Pose, pursuit_curvature},
    uom::si::f64::Velocity,
};

/// Coulter's geometric pure pursuit controller. The target is in the
/// direction-of-travel frame, with +Y forward and +X right.
#[derive(Debug, Clone, Copy, Default)]
pub struct PurePursuit;

impl PurePursuit {
    pub const fn new() -> Self {
        Self
    }

    /// Curvature to a point in the forward half-plane of the travel frame.
    pub fn forward_curvature(self, pose: Pose, target: glam::DVec2) -> Option<f64> {
        let local = pose.to_local(target);
        if local.y > 0.0 && local.length_squared() > 1e-12 {
            Some(pursuit_curvature(local))
        } else {
            None
        }
    }

    /// Return forward velocity and yaw rate in SI units.
    pub fn twist(
        self,
        pose: Pose,
        target: glam::DVec2,
        speed: Velocity,
        reverse: bool,
    ) -> (f64, f64) {
        let local = pose.to_local(target);
        let v = if reverse { -speed.value } else { speed.value };
        (v, v * pursuit_curvature(local))
    }
}
