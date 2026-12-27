//! Offline covariance intersection on the matched planar poses.
use serde::{Deserialize, Serialize};

use super::{stream::Pose, wrap};

#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FusionOptions {
    /// Marginal variances in m², m², and rad² on the common field axes.
    pub left_variance: [f64; 3],
    pub right_variance: [f64; 3],
    pub left_weight: f64,
    pub offset: usize,
    pub limit: usize,
}

pub(super) const METHOD: &str = "diagonal_covariance_intersection";

#[derive(Clone, Copy, Serialize)]
pub(super) struct FusedPose {
    pub time_s: f64,
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub variance: [f64; 3],
}

pub(super) struct Fusion {
    options: FusionOptions,
    pub variance: [f64; 3],
    coefficients: [f64; 3],
    pub count: usize,
    pub rejected: usize,
    pub page: Vec<FusedPose>,
}

impl Fusion {
    pub(super) fn new(options: FusionOptions) -> Result<Self, crate::AnalysisError> {
        let weight = options.left_weight;
        if !weight.is_finite() || weight <= 0.0 || weight >= 1.0 {
            return Err("left_weight must be strictly between zero and one".into());
        }
        if !(1..=1000).contains(&options.limit) {
            return Err("Fusion page limit must be 1..1000".into());
        }
        let mut variance = [0.0; 3];
        let mut coefficients = [0.0; 3];
        for axis in 0..3 {
            let left = options.left_variance[axis];
            let right = options.right_variance[axis];
            let left_information = weight / left;
            let information = left_information + (1.0 - weight) / right;
            let combined = information.recip();
            if left <= 0.0
                || right <= 0.0
                || !left.is_finite()
                || !right.is_finite()
                || !combined.is_finite()
                || combined <= 0.0
            {
                return Err(
                    "Each diagonal variance and combined variance must be positive and finite"
                        .into(),
                );
            }
            variance[axis] = combined;
            coefficients[axis] = left_information / information;
        }
        Ok(Self {
            options,
            variance,
            coefficients,
            count: 0,
            rejected: 0,
            page: Vec::new(),
        })
    }

    pub(super) fn push(&mut self, time_s: f64, left: Pose, right: Pose) -> Option<FusedPose> {
        let angle = wrap(right.heading - left.heading);
        // A single linearized Gaussian heading is ambiguous at antipodal headings.
        if (angle.abs() - std::f64::consts::PI).abs() <= f64::EPSILON {
            self.rejected += 1;
            return None;
        }
        let pose = FusedPose {
            time_s,
            variance: self.variance,
            x_m: right.x * (1.0 - self.coefficients[0]) + left.x * self.coefficients[0],
            y_m: right.y * (1.0 - self.coefficients[1]) + left.y * self.coefficients[1],
            heading_rad: wrap(left.heading + angle * (1.0 - self.coefficients[2])),
        };
        if self.count >= self.options.offset && self.page.len() < self.options.limit {
            self.page.push(pose);
        }
        self.count += 1;
        Some(pose)
    }

    pub(super) fn next_offset(&self) -> Option<usize> {
        let next = self.options.offset.checked_add(self.page.len())?;
        (next < self.count).then_some(next)
    }

    pub(super) fn options(&self) -> FusionOptions {
        self.options
    }
}
