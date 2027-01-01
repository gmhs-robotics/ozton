//! Hardware-independent path tracking laws.
mod boomerang {
    //! Allocation-free carrot guidance for a desired final pose.
    use crate::geometry::{DVec2, Pose, direction};

    /// A target on the destination's travel axis that approaches the goal as
    /// the robot closes the distance. The lead fraction is dimensionless.
    #[derive(Debug, Clone, Copy)]
    pub struct Boomerang {
        lead: f64,
    }

    impl Boomerang {
        pub fn new(lead: f64) -> Option<Self> {
            (lead.is_finite() && (0.0..1.0).contains(&lead)).then_some(Self { lead })
        }

        pub fn carrot(self, current: DVec2, target: Pose, reverse: bool) -> DVec2 {
            let sign = if reverse { -1.0 } else { 1.0 };
            target.position
                - direction(target.heading) * (current.distance(target.position) * self.lead * sign)
        }
    }
}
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
