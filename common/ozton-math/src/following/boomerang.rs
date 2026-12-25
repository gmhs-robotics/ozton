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
