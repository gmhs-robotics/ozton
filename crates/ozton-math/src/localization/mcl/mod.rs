//! Bounded Monte Carlo localization with a robust range beam model.

mod config {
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
        /// Position variance per second from unmeasured chassis motion (m²/s).
        pub position_variance_per_second: f64,
        pub range_sigma: Length,
        pub outlier_weight: f64,
        pub beam_model: BeamModel,
        /// Maximum difference for a wall hit at each particle. Outlier likelihood remains.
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
            position_variance_per_second: 0.002,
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
        pub const fn with_position_variance_per_second(mut self, variance: f64) -> Self {
            self.position_variance_per_second = variance;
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
}
mod observation;
mod sensor;

use alloc::vec::Vec;

pub use config::{MclConfig, ParticleConfig};
use glam::{DMat2, DVec2, DVec3};
use rand::{RngCore, SeedableRng, rngs::SmallRng};
pub use sensor::BeamModel;
use uom::si::f64::Length;

use super::range::{DirectedFace, RayFace, Surface};
use crate::{
    geometry::{BodyDelta, Pose, bearing, wrap_heading},
    path::clearance::WallContactConstraint,
};

const MAX_PARTICLES: usize = 128;

#[derive(Debug, Clone, Copy)]
struct Particle {
    travel_error: f64,
    pose: Pose,
    weight: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct Beam {
    pub mount: Pose,
    pub distance: Length,
    pub max_range: Length,
    /// Eligible surfaces for this beam, including mounting-height eligibility.
    pub surface_mask: u128,
}

/// Per-beam physical lower bound and range-dependent noise. The upper
/// bound remains in Beam. Legacy callers can use the filter-wide noise.
#[derive(Debug, Clone, Copy)]
pub struct BeamQuality {
    pub min_range: Length,
    pub sigma: Length,
}

#[derive(Debug, Clone, Copy)]
pub struct Estimate {
    pub pose: Pose,
    pub standard_deviation: DVec3,
}

/// Conventional short name for the Monte Carlo localizer.
pub type Mcl = ParticleFilter;

pub struct ParticleFilter {
    config: ParticleConfig,
    particles: Vec<Particle>,
    scratch: Vec<Particle>,
    random: Random,
    ray_map: Vec<Surface>,
    ray_faces: Vec<RayFace>,
    last_used_beams: u128,
    directed_faces: Vec<DirectedFace>,
    contact: Option<WallContactConstraint>,
}

impl Clone for ParticleFilter {
    fn clone(&self) -> Self {
        Self {
            config: self.config,
            particles: self.particles.clone(),
            scratch: Vec::with_capacity(self.config.count),
            random: self.random.clone(),
            ray_map: self.ray_map.clone(),
            ray_faces: self.ray_faces.clone(),
            last_used_beams: self.last_used_beams,
            directed_faces: Vec::with_capacity(self.directed_faces.capacity()),
            contact: self.contact,
        }
    }

    fn clone_from(&mut self, source: &Self) {
        self.config = source.config;
        self.particles.clone_from(&source.particles);
        // A new transaction has no resampling history.
        self.scratch.clear();
        self.scratch.reserve(source.config.count);
        self.random.clone_from(&source.random);
        self.contact = source.contact;
        self.last_used_beams = source.last_used_beams;
    }
}

impl ParticleFilter {
    pub fn new(pose: Pose, config: ParticleConfig) -> Option<Self> {
        if !(8..=MAX_PARTICLES).contains(&config.count)
            || !pose.is_finite()
            || !config.initial_spread.is_finite()
            || config.initial_spread.min_element() <= 0.0
            || !config.motion_noise.is_finite()
            || config.motion_noise.min_element() < 0.0
            || !config.position_variance_per_second.is_finite()
            || config.position_variance_per_second < 0.0
            || !config.range_sigma.value.is_finite()
            || config.range_sigma.value <= 0.0
            || !(0.001..=0.9).contains(&config.outlier_weight)
            || !config.beam_model.is_valid()
            || [
                config.max_range_residual.map(|limit| limit.value),
                config.max_correction_yaw_rate.map(|limit| limit.value),
            ]
            .into_iter()
            .flatten()
            .any(|limit| !limit.is_finite() || limit <= 0.0)
        {
            return None;
        }
        let mut filter = Self {
            config,
            particles: Vec::with_capacity(config.count),
            scratch: Vec::with_capacity(config.count),
            random: Random::seeded(config.seed),
            ray_map: Vec::new(),
            ray_faces: Vec::new(),
            last_used_beams: 0,
            directed_faces: Vec::new(),
            contact: None,
        };
        filter.reset(pose);
        Some(filter)
    }

    pub fn reset(&mut self, pose: Pose) {
        self.contact = None;
        self.reset_with_spread(pose, self.config.initial_spread);
    }

    /// A verified flush contact fixes wall-normal position and heading at
    /// initialization. Tangential placement retains its surveyed uncertainty.
    /// Normal prediction diffusion resumes with the next measured motion.
    pub fn reset_at_contact(&mut self, pose: Pose, contact: WallContactConstraint) {
        self.contact = Some(contact);
        let mut spread = self.config.initial_spread;
        let axis = contact.wall().axis();
        spread[axis] = 0.0;
        spread[1 - axis] = contact.tangential_sigma().value;
        spread.z = 0.0;
        self.reset_with_spread(pose, spread);
        self.set_contact_constraint(Some(contact));
    }

    pub fn set_contact_constraint(&mut self, contact: Option<WallContactConstraint>) {
        self.contact = contact;
        if let Some(contact) = contact {
            for particle in &mut self.particles {
                particle.pose = contact.project(particle.pose);
            }
        }
    }

    fn reset_with_spread(&mut self, pose: Pose, spread: DVec3) {
        if !pose.is_finite() {
            return;
        }
        self.particles.clear();
        let weight = 1.0 / self.config.count as f64;
        for _ in 0..self.config.count {
            let noise = self.random.normal3() * spread;
            self.particles.push(Particle {
                travel_error: 0.0,
                pose: Pose::new(
                    pose.position + noise.truncate(),
                    wrap_heading(pose.heading + crate::qty!((noise.z) rad)),
                ),
                weight,
            });
        }
    }

    pub fn predict(&mut self, delta: BodyDelta) {
        self.predict_with_travel(delta, 0.0, 0.0);
    }

    pub fn travel_error(&self) -> f64 {
        self.particles
            .iter()
            .map(|particle| particle.travel_error * particle.weight)
            .sum()
    }

    /// Sample each wheel error once, preserving its correlation with position
    /// through weighting and resampling. Placement noise never counts as travel.
    pub fn predict_with_travel(&mut self, delta: BodyDelta, travel_variance: f64, seconds: f64) {
        if !seconds.is_finite()
            || seconds < 0.0
            || !delta.is_finite()
            || !travel_variance.is_finite()
            || travel_variance < 0.0
        {
            return;
        }
        let magnitude =
            crate::numeric::sqrt(delta.translation.length_squared()) + delta.heading.value.abs();
        if !magnitude.is_finite() {
            return;
        }
        let mut spread = self.config.motion_noise * crate::numeric::sqrt(magnitude);
        let variance = self.config.position_variance_per_second * seconds;
        spread.x = crate::numeric::sqrt(spread.x * spread.x + variance);
        spread.y = crate::numeric::sqrt(spread.y * spread.y + variance + travel_variance);
        // Subtract the sample mean so finite Monte Carlo noise cannot move
        // an unobserved robot or create a systematic distance discrepancy.
        let mut errors = [DVec3::ZERO; MAX_PARTICLES];
        let mut mean = DVec3::ZERO;
        for (particle, error) in self.particles.iter().zip(&mut errors) {
            *error = self.random.normal3() * spread;
            mean += *error * particle.weight;
        }
        for (particle, error) in self.particles.iter_mut().zip(&errors) {
            let noise = *error - mean;
            if delta.translation.y != 0.0 {
                particle.travel_error += noise.y;
            }
            particle.pose = particle.pose.integrate(BodyDelta {
                translation: delta.translation + DVec2::new(noise.x, noise.y),
                heading: delta.heading + crate::qty!((noise.z) rad),
            });
            if let Some(contact) = self.contact {
                particle.pose = contact.project(particle.pose);
            }
        }
    }

    fn resample(&mut self) {
        let posterior_travel = self.travel_error();
        let step = 1.0 / self.config.count as f64;
        let start = self.random.uniform() * step;
        let mut index = 0;
        let mut cumulative = self.particles[0].weight;
        for slot in 0..self.config.count {
            let target = start + slot as f64 * step;
            while target > cumulative && index + 1 < self.config.count {
                index += 1;
                cumulative += self.particles[index].weight;
            }
            self.scratch.push(Particle {
                weight: step,
                ..self.particles[index]
            });
        }
        core::mem::swap(&mut self.particles, &mut self.scratch);
        // Motion consumes the posterior mean. Sampling error here would
        // otherwise accumulate in the distance counter at every resample.
        let shift = posterior_travel - self.travel_error();
        for particle in &mut self.particles {
            particle.travel_error += shift;
        }
    }
}

impl ParticleFilter {
    /// The population used for the next prediction, with normalized weights.
    pub fn particles(&self) -> impl ExactSizeIterator<Item = (Pose, f64)> {
        self.particles.iter().map(|p| (p.pose, p.weight))
    }

    /// Read immediately after a successful observation, before any further
    /// mutation or cloning, to inspect the weighted estimate before resampling.
    pub fn posterior(&self) -> impl ExactSizeIterator<Item = (Pose, f64)> {
        let particles = if self.scratch.is_empty() {
            &self.particles
        } else {
            &self.scratch
        };
        particles.iter().map(|p| (p.pose, p.weight))
    }

    /// Weighted posterior XY covariance in square metres.
    pub fn position_covariance(&self) -> DMat2 {
        let mean = self.position_mean();
        self.particles.iter().fold(DMat2::ZERO, |sum, p| {
            let d = p.pose.position - mean;
            sum + DMat2::from_cols(d * d.x, d * d.y) * p.weight
        })
    }

    fn position_mean(&self) -> DVec2 {
        self.particles.iter().fold(DVec2::ZERO, |sum, particle| {
            sum + particle.pose.position * particle.weight
        })
    }

    fn position_moments(&self) -> (DVec2, DVec2) {
        let position = self.position_mean();
        let variance = self.particles.iter().fold(DVec2::ZERO, |sum, particle| {
            let error = particle.pose.position - position;
            sum + error * error * particle.weight
        });
        (
            position,
            DVec2::new(
                crate::numeric::sqrt(variance.x),
                crate::numeric::sqrt(variance.y),
            ),
        )
    }

    fn estimate(&self, orientations: &[DVec2; MAX_PARTICLES]) -> Estimate {
        let mut position = DVec2::ZERO;
        let mut headings = DVec2::ZERO;
        for (particle, orientation) in self.particles.iter().zip(orientations) {
            position += particle.pose.position * particle.weight;
            headings += DVec2::new(-orientation.y, orientation.x) * particle.weight;
        }
        let heading = bearing(headings);
        let mut variance = DVec3::ZERO;
        for particle in &self.particles {
            let error = particle.pose.position - position;
            let difference = DVec3::new(
                error.x,
                error.y,
                wrap_heading(particle.pose.heading - heading).value,
            );
            variance += difference * difference * particle.weight;
        }
        Estimate {
            pose: Pose { position, heading },
            standard_deviation: DVec3::new(
                crate::numeric::sqrt(variance.x),
                crate::numeric::sqrt(variance.y),
                crate::numeric::sqrt(variance.z),
            ),
        }
    }
}

#[derive(Clone)]
struct Random(SmallRng, Option<f64>);

impl Random {
    fn seeded(seed: u64) -> Self {
        Self(SmallRng::seed_from_u64(seed), None)
    }

    fn uniform(&mut self) -> f64 {
        open_unit(self.0.next_u64())
    }

    fn normal_pair(&mut self) -> DVec2 {
        let radius = crate::numeric::sqrt(-2.0 * libm::log(self.uniform()));
        let angle = core::f64::consts::TAU * self.uniform();
        let (sin, cos) = libm::sincos(angle);
        DVec2::new(cos, sin) * radius
    }

    fn normal3(&mut self) -> DVec3 {
        let xy = self.normal_pair();
        let z = match self.1.take() {
            Some(value) => value,
            None => {
                let pair = self.normal_pair();
                self.1 = Some(pair.y);
                pair.x
            }
        };
        DVec3::new(xy.x, xy.y, z)
    }
}

/// Construct the same 52-bit midpoint uniform variate without converting a
/// 64-bit integer to a double. Both operands are within a factor of two,
/// so the subtraction is exact (Sterbenz's lemma).
#[inline]
fn open_unit(bits: u64) -> f64 {
    const BELOW_ONE: f64 = f64::from_bits(1.0_f64.to_bits() - 1);
    f64::from_bits(1.0_f64.to_bits() | (bits >> 12)) - BELOW_ONE
}
