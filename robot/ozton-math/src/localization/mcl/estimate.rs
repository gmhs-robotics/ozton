use glam::{DMat2, DVec2, DVec3};

use super::{Estimate, MAX_PARTICLES, ParticleFilter};
use crate::geometry::{Pose, bearing, wrap_heading};

impl ParticleFilter {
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

    pub(super) fn position_moments(&self) -> (DVec2, DVec2) {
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

    pub(super) fn estimate(&self, orientations: &[DVec2; MAX_PARTICLES]) -> Estimate {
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
