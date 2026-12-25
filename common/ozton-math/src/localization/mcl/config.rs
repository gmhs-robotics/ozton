use glam::DVec3;
use uom::si::f64::{Angle, AngularVelocity, Length};

use super::BeamModel;

#[derive(Debug, Clone, Copy)]
pub struct ParticleConfig {
    pub count: usize,
    pub seed: u64,
    /// Initial position and heading standard deviations.
    pub initial_spread: DVec3,
    /// Motion diffusion coefficients: variance grows with accumulated travel.
    pub motion_noise: DVec3,
    pub range_sigma: Length,
    pub outlier_weight: f64,
    pub beam_model: BeamModel,
    /// Maximum difference between a range reading and the predicted wall distance.
    pub max_range_residual: Option<Length>,
    /// Defer live range corrections above this yaw speed while still predicting pose.
    pub max_correction_yaw_rate: Option<AngularVelocity>,
}

/// Configuration of the Monte Carlo localizer.
pub type MclConfig = ParticleConfig;

impl Default for ParticleConfig {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl ParticleConfig {
    pub const DEFAULT: Self = Self {
        count: 64,
        seed: 1,
        initial_spread: DVec3::new(0.09, 0.09, 0.03),
        motion_noise: DVec3::new(0.04, 0.04, 0.03),
        range_sigma: crate::qty!(0.025 m),
        outlier_weight: 0.08,
        beam_model: BeamModel::DEFAULT,
        max_range_residual: None,
        max_correction_yaw_rate: None,
    };

    pub const fn new() -> Self {
        Self::DEFAULT
    }

    #[must_use]
    pub const fn with_particles(mut self, count: usize) -> Self {
        self.count = count;
        self
    }

    #[must_use]
    pub const fn with_seed(mut self, seed: u64) -> Self {
        self.seed = seed;
        self
    }

    #[must_use]
    pub const fn with_initial_spread(mut self, spread: DVec3) -> Self {
        self.initial_spread = spread;
        self
    }

    #[must_use]
    pub const fn with_initial_position_spread(mut self, xy: Length, heading: Angle) -> Self {
        self.initial_spread = DVec3::new(xy.value, xy.value, heading.value);
        self
    }

    #[must_use]
    pub const fn with_motion_noise(mut self, noise: DVec3) -> Self {
        self.motion_noise = noise;
        self
    }

    #[must_use]
    pub const fn with_range_sigma(mut self, sigma: Length) -> Self {
        self.range_sigma = sigma;
        self
    }

    #[must_use]
    pub const fn with_outlier_weight(mut self, weight: f64) -> Self {
        self.outlier_weight = weight;
        self
    }

    #[must_use]
    pub const fn with_beam_model(mut self, model: BeamModel) -> Self {
        self.beam_model = model;
        self
    }

    #[must_use]
    pub const fn with_max_range_residual(mut self, value: Length) -> Self {
        self.max_range_residual = Some(value);
        self
    }

    #[must_use]
    pub const fn with_max_correction_yaw_rate(mut self, value: AngularVelocity) -> Self {
        self.max_correction_yaw_rate = Some(value);
        self
    }
}
