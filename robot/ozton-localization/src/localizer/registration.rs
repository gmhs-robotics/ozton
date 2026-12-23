use super::*;

impl<'a, E: PoseEstimator> Localizer<'a, E> {
    /// Applies a known pose, e.g. after verified contact, and rebaselines odometry.
    pub fn set_pose(&mut self, pose: Pose) -> bool {
        if !pose.is_finite() {
            return false;
        }
        let pose = Pose {
            heading: wrap_heading(pose.heading),
            ..pose
        };
        self.trust = PoseTrust::Trusted;
        self.contact = None;
        self.pose = pose;
        self.odometry = pose;
        self.filter_pose = pose;
        self.filter.reset(pose);
        self.previous = None;
        self.history.clear();
        self.velocity.reset();
        self.forward_velocity = 0.0;
        self.angular_velocity = 0.0;
        self.reset = None;
        true
    }

    /// Register a verified flush-contact pose and condition the estimator's
    /// initial uncertainty. This is a physical observation, not a range-map
    /// exclusion or a permanent reduction of process noise.
    pub fn set_pose_at_contact(&mut self, pose: Pose, contact: WallContactConstraint) -> bool {
        if !self.set_pose(pose) {
            return false;
        }
        self.contact = Some(contact);
        self.filter.reset_at_contact(self.pose, contact);
        true
    }

    pub fn wall_contact(&self) -> Option<WallContact> {
        self.contact.map(WallContactConstraint::wall)
    }

    pub fn release_wall_contact(&mut self) {
        self.contact = None;
        self.filter.set_contact_constraint(None);
    }

    /// Attempt an immediate geometric DSR on the next fresh sample.
    pub fn request_distance_reset(&mut self) {
        if self.corrections_enabled && self.range_masks.reset() != 0 {
            self.reset.get_or_insert_with(ResetWindow::default);
        }
    }

    /// Request one or two independently observed translation axes. Requiring two
    /// waits for both, instead of publishing an earlier one-axis partial reset.
    /// A repeated ordinary reset request does not weaken this requirement.
    /// Rejected collections retry at rest until accepted or explicitly canceled;
    /// the caller must enforce a timeout, as the autonomous runner does.
    pub fn request_distance_reset_axes(&mut self, minimum_axes: u8) -> bool {
        if !self.corrections_enabled
            || self.range_masks.reset() == 0
            || !(1..=2).contains(&minimum_axes)
        {
            return false;
        }
        self.reset
            .get_or_insert_with(|| ResetWindow::new(minimum_axes))
            .require_axes(minimum_axes);
        true
    }

    /// Cancel a pending reset, e.g. after an optional DSR times out.
    pub fn cancel_distance_reset(&mut self) {
        self.reset = None;
    }
}
