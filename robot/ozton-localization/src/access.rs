//! Read and update localization state without depending on a drivetrain.

use ozton_math::{geometry::Pose, path::clearance::WallContact};

use crate::{Fault, Feedback, Localization, field::Boundary};

/// Localization state required by field-relative motion.
pub trait LocalizationEstimate {
    fn is_active(&self) -> bool;
    fn pose(&self) -> Option<Pose>;
    fn pose_trusted(&self) -> bool;
    fn feedback(&self) -> Result<Option<Feedback>, Fault>;
    fn wall_contact(&self) -> Option<WallContact>;
    fn release_wall_contact(&self);
    fn request_distance_reset(&self);
    fn cancel_distance_reset(&self);
}

impl<B: Boundary> LocalizationEstimate for Localization<B> {
    fn is_active(&self) -> bool {
        Localization::is_active(self)
    }

    fn pose(&self) -> Option<Pose> {
        Localization::pose(self)
    }

    fn pose_trusted(&self) -> bool {
        Localization::pose_trusted(self)
    }

    fn feedback(&self) -> Result<Option<Feedback>, Fault> {
        Localization::feedback(self)
    }

    fn wall_contact(&self) -> Option<WallContact> {
        Localization::wall_contact(self)
    }

    fn release_wall_contact(&self) {
        Localization::release_wall_contact(self);
    }

    fn request_distance_reset(&self) {
        Localization::request_distance_reset(self);
    }

    fn cancel_distance_reset(&self) {
        Localization::cancel_distance_reset(self);
    }
}

/// Optional odometry for distance triggers. Manual driving can omit a localizer.
pub trait Travel {
    fn forward_meters(&self) -> Option<f64>;
}
impl Travel for () {
    fn forward_meters(&self) -> Option<f64> {
        None
    }
}
impl<L: LocalizationEstimate> Travel for L {
    fn forward_meters(&self) -> Option<f64> {
        self.feedback()
            .ok()
            .flatten()
            .map(|f| f.forward_travel.value)
    }
}
