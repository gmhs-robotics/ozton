//! Bounded Monte Carlo localization with a robust range beam model.

mod config;
mod estimate;
mod observation;
mod random;
mod sensor;
#[cfg(test)]
mod tests;

use alloc::vec::Vec;

pub use config::{MclConfig, ParticleConfig};
use glam::{DVec2, DVec3};
use random::Random;
pub use sensor::BeamModel;
use uom::si::f64::Length;

use super::range::{DirectedFace, RayFace, Surface};
use crate::{
    geometry::{BodyDelta, Pose, wrap_heading},
    path::clearance::WallContactConstraint,
};

const MAX_PARTICLES: usize = 128;

#[derive(Debug, Clone, Copy)]
struct Particle {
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
        // Resampling clears and overwrites scratch before reading it.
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
                pose: Pose::new(
                    pose.position + noise.truncate(),
                    wrap_heading(pose.heading + crate::qty!((noise.z) rad)),
                ),
                weight,
            });
        }
    }

    pub fn predict(&mut self, delta: BodyDelta) {
        if !delta.is_finite() {
            return;
        }
        let magnitude =
            crate::numeric::sqrt(delta.translation.length_squared()) + delta.heading.value.abs();
        if magnitude == 0.0 || !magnitude.is_finite() {
            return;
        }
        let spread = self.config.motion_noise * crate::numeric::sqrt(magnitude);
        for particle in &mut self.particles {
            let noise = self.random.normal3() * spread;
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
        let step = 1.0 / self.config.count as f64;
        let start = self.random.uniform() * step;
        let mut index = 0;
        let mut cumulative = self.particles[0].weight;
        self.scratch.clear();
        for slot in 0..self.config.count {
            let target = start + slot as f64 * step;
            while target > cumulative && index + 1 < self.config.count {
                index += 1;
                cumulative += self.particles[index].weight;
            }
            self.scratch.push(Particle {
                pose: self.particles[index].pose,
                weight: step,
            });
        }
        core::mem::swap(&mut self.particles, &mut self.scratch);
    }
}
