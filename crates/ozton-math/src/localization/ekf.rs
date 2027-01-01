//! Planar EKF with signed travel and scalar measurement updates.

use glam::{DMat3, DVec2, DVec3};

use crate::{
    geometry::{BodyDelta, Pose, wrap_heading},
    path::clearance::WallContactConstraint,
};

/// Uncertainty is expressed in square meters and square radians.
#[derive(Debug, Clone, Copy)]
pub struct PoseEkf {
    pose: Pose,
    covariance: DMat3,
    // Travel is never observed independently. Only its cross-covariance
    // with pose enters the scalar update, so P_travel,travel is unnecessary.
    travel_covariance: DVec3,
    travel_error: f64,
}

impl PoseEkf {
    pub fn new(pose: Pose, variance: DVec3) -> Option<Self> {
        if !pose.is_finite() || !variance.is_finite() || variance.min_element() < 0.0 {
            return None;
        }
        Some(Self {
            pose,
            covariance: DMat3::from_diagonal(variance),
            travel_covariance: DVec3::ZERO,
            travel_error: 0.0,
        })
    }

    pub fn pose(&self) -> Pose {
        self.pose
    }

    /// Condition the mean on a surveyed physical contact plane without
    /// pretending that uncertainty after motion is zero.
    pub fn constrain_contact(&mut self, contact: WallContactConstraint) {
        self.pose = contact.project(self.pose);
    }

    pub fn covariance(&self) -> DMat3 {
        self.covariance
    }

    pub fn predict(&mut self, delta: BodyDelta, process_variance: DVec3) -> bool {
        self.predict_with_travel(delta, process_variance, 0.0)
    }

    pub fn travel_error(&self) -> f64 {
        self.travel_error
    }

    /// The same uncertain forward increment drives position and signed travel.
    pub fn predict_with_travel(
        &mut self,
        delta: BodyDelta,
        process_variance: DVec3,
        travel_variance: f64,
    ) -> bool {
        if !travel_variance.is_finite()
            || travel_variance < 0.0
            || !delta.is_finite()
            || !process_variance.is_finite()
            || process_variance.min_element() < 0.0
        {
            return false;
        }
        let pose = self.pose.integrate(delta);
        let travel = pose.position - self.pose.position;
        let forward = self
            .pose
            .integrate(BodyDelta {
                translation: DVec2::Y,
                heading: delta.heading,
            })
            .position
            - self.pose.position;
        let axis = forward.extend(0.0);
        let travel_covariance = self.travel_covariance
            + travel.perp().extend(0.0) * self.travel_covariance.z
            + axis * travel_variance
            + if delta.translation.y == 0.0 {
                DVec3::ZERO
            } else {
                process_variance * axis
            };
        let covariance = outer(axis, axis) * travel_variance
            + predict_covariance(self.covariance, travel)
            + DMat3::from_diagonal(process_variance);
        if !travel_covariance.is_finite() || !pose.is_finite() || !covariance.is_finite() {
            return false;
        }
        self.pose = pose;
        self.covariance = covariance;
        self.travel_covariance = travel_covariance;
        true
    }

    /// Applies a scalar innovation with observation Jacobian H and a squared sigma gate.
    /// A rejected observation leaves both the mean and covariance intact.
    pub fn correct(&mut self, innovation: f64, h: DVec3, variance: f64, gate_squared: f64) -> bool {
        self.correct_impl(innovation, h, variance, gate_squared, false)
    }

    /// Position-only Schmidt update: heading remains owned by the odometry/IMU
    /// prediction. H may include heading uncertainty, but sparse position
    /// measurements cannot invent a new yaw. Joseph covariance update is retained.
    pub fn correct_position(
        &mut self,
        innovation: f64,
        h: DVec3,
        variance: f64,
        gate_squared: f64,
    ) -> bool {
        self.correct_impl(innovation, h, variance, gate_squared, true)
    }

    fn correct_impl(
        &mut self,
        innovation: f64,
        h: DVec3,
        variance: f64,
        gate_squared: f64,
        preserve_heading: bool,
    ) -> bool {
        let pht = self.covariance * h;
        let innovation_variance = h.dot(pht) + variance;
        if !innovation.is_finite()
            || !variance.is_finite()
            || variance <= 0.0
            || !gate_squared.is_finite()
            || gate_squared <= 0.0
            || !innovation_variance.is_finite()
            || innovation_variance <= 0.0
            || innovation * innovation / innovation_variance > gate_squared
        {
            return false;
        }
        let mut gain = pht / innovation_variance;
        if preserve_heading {
            gain.z = 0.0;
        }
        let correction = gain * innovation;
        let residual = DMat3::IDENTITY - outer(gain, h);
        let covariance =
            residual * self.covariance * residual.transpose() + outer(gain, gain) * variance;
        let pose = Pose {
            position: self.pose.position + DVec2::new(correction.x, correction.y),
            heading: wrap_heading(self.pose.heading + crate::qty!((correction.z) rad)),
        };
        if !pose.is_finite() || !covariance.is_finite() {
            return false;
        }
        let travel_gain = self.travel_covariance.dot(h) / innovation_variance;
        let travel_error = self.travel_error + travel_gain * innovation;
        let travel_covariance = self.travel_covariance - pht * travel_gain;
        if !travel_error.is_finite() || !travel_covariance.is_finite() {
            return false;
        }
        self.travel_error = travel_error;
        self.travel_covariance = travel_covariance;
        self.pose = pose;
        self.covariance = (covariance + covariance.transpose()) * 0.5;
        true
    }
}

/// F = I + u e_z^T, where u = (-dy, dx, 0). Exploit its two off-diagonal
/// entries rather than evaluating two dense 3x3 matrix products.
fn predict_covariance(covariance: DMat3, travel: DVec2) -> DMat3 {
    let u = DVec3::new(-travel.y, travel.x, 0.0);
    let right_x = covariance.x_axis + covariance.z_axis * u.x;
    let right_y = covariance.y_axis + covariance.z_axis * u.y;
    let right_z = covariance.z_axis;
    let transform = |column: DVec3| column + u * column.z;
    DMat3::from_cols(transform(right_x), transform(right_y), transform(right_z))
}

fn outer(left: DVec3, right: DVec3) -> DMat3 {
    DMat3::from_cols(left * right.x, left * right.y, left * right.z)
}
