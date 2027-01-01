use glam::DVec2;
use uom::si::f64::Angle;

use super::{
    super::{
        observation::PoseObservation,
        range::{
            Surface, directed_ray_distance, prepare_direction, prepare_faces, prepared_ray_distance,
        },
    },
    Beam, BeamQuality, Estimate, MAX_PARTICLES, ParticleFilter,
};
use crate::geometry::{Pose, direction, rotation, wrap_heading};

impl ParticleFilter {
    /// Conditions particle yaw on an independently tracked heading before a
    /// translation-only range update. Position-only output must not use particles
    /// whose yaw differs from the heading actually published to motion control.
    pub fn observe_position(
        &mut self,
        beams: &[Beam],
        map: &[Surface],
        heading: Angle,
    ) -> Option<Estimate> {
        self.observe_frame(beams, map, heading, None, &[])
    }

    /// Updates each beam once, returning the estimate before any resampling.
    pub fn observe(&mut self, beams: &[Beam], map: &[Surface]) -> Option<Estimate> {
        self.observe_beams(beams, map, None, None, &[])
    }

    /// Position update using independently calibrated quality for each beam.
    pub fn observe_position_with_quality(
        &mut self,
        beams: &[Beam],
        quality: &[BeamQuality],
        map: &[Surface],
        heading: Angle,
    ) -> Option<Estimate> {
        self.observe_frame(beams, map, heading, Some(quality), &[])
    }

    /// Apply the frame's independent fixes and ranges to one posterior.
    pub fn observe_frame(
        &mut self,
        beams: &[Beam],
        map: &[Surface],
        heading: Angle,
        quality: Option<&[BeamQuality]>,
        fixes: &[PoseObservation],
    ) -> Option<Estimate> {
        self.last_used_beams = 0;
        if !heading.value.is_finite() || quality.is_some_and(|q| beams.len() != q.len()) {
            return None;
        }
        if fixes.iter().any(|fix| fix.heading.is_some()) {
            return self.observe_beams(beams, map, None, quality, fixes);
        }
        let heading = wrap_heading(heading);
        for particle in &mut self.particles {
            particle.pose.heading = heading;
            if let Some(contact) = self.contact {
                particle.pose = contact.project(particle.pose);
            }
        }
        self.observe_beams(beams, map, Some(rotation(heading)), quality, fixes)
    }

    fn observe_beams(
        &mut self,
        beams: &[Beam],
        map: &[Surface],
        fixed_rotation: Option<DVec2>,
        quality: Option<&[BeamQuality]>,
        fixes: &[PoseObservation],
    ) -> Option<Estimate> {
        self.last_used_beams = 0;
        if fixes.is_empty() && (beams.is_empty() || map.is_empty()) {
            return None;
        }
        // The immutable field normally stays unchanged for the full run.
        // Compare values, not addresses: callers can edit a reused buffer.
        if self.ray_map.as_slice() != map {
            prepare_faces(map, &mut self.ray_faces);
            self.ray_map.clear();
            self.ray_map.extend_from_slice(map);
        }
        let mut orientations = [DVec2::ZERO; MAX_PARTICLES];
        if fixed_rotation.is_none() {
            for (orientation, particle) in orientations.iter_mut().zip(&self.particles) {
                *orientation = rotation(particle.pose.heading);
            }
        }
        let mut likelihoods = [f64::NAN; MAX_PARTICLES];
        let mut posterior = [0.0; MAX_PARTICLES];
        for (weight, particle) in posterior.iter_mut().zip(&self.particles) {
            *weight = particle.weight;
        }
        let posterior = &mut posterior[..self.particles.len()];
        let mut used = false;
        for (index, beam) in beams.iter().enumerate() {
            if !beam.distance.value.is_finite()
                || !beam.max_range.value.is_finite()
                || beam.distance.value <= 0.0
                || beam.distance > beam.max_range
                || !beam.mount.is_finite()
            {
                continue;
            }
            let (minimum, sigma) =
                quality.map_or((0.0, self.config.range_sigma.value), |quality| {
                    let q = quality[index];
                    (
                        q.min_range.value,
                        q.sigma.value.max(self.config.range_sigma.value),
                    )
                });
            if !minimum.is_finite()
                || minimum < 0.0
                || minimum >= beam.max_range.value
                || !sigma.is_finite()
                || sigma <= 0.0
                || beam.distance.value < minimum
                || quality.is_some_and(|q| {
                    !q[index].sigma.value.is_finite() || q[index].sigma.value <= 0.0
                })
            {
                continue;
            }
            let model = self.config.beam_model.prepare(
                beam.distance.value,
                minimum,
                beam.max_range.value,
                sigma,
                self.config.outlier_weight,
            );
            let body_direction = direction(beam.mount.heading);
            let fixed_ray =
                fixed_rotation.map(|r| (r.rotate(beam.mount.position), r.rotate(body_direction)));
            if let Some((_, direction)) = fixed_ray {
                prepare_direction(
                    direction,
                    &self.ray_faces,
                    beam.surface_mask,
                    &mut self.directed_faces,
                );
            }
            let mut modeled_weight = 0.0;
            let mut hit_evidence = 0.0;
            let mut outlier_evidence = 0.0;
            for (index, particle) in self.particles.iter().enumerate() {
                let distance = if let Some((offset, direction)) = fixed_ray {
                    directed_ray_distance(
                        particle.pose.position + offset,
                        direction,
                        &self.directed_faces,
                        beam.max_range.value,
                    )
                } else {
                    let r = orientations[index];
                    prepared_ray_distance(
                        particle.pose.position + r.rotate(beam.mount.position),
                        r.rotate(body_direction),
                        &self.ray_faces,
                        beam.surface_mask,
                        beam.max_range.value,
                    )
                };
                likelihoods[index] = f64::NAN;
                if let Some(distance) = distance.filter(|d| *d >= minimum) {
                    let (hit, outlier) = model.likelihood(distance);
                    if hit.is_finite() && outlier.is_finite() {
                        modeled_weight += particle.weight;
                        hit_evidence += particle.weight * hit;
                        outlier_evidence += particle.weight * outlier;
                        likelihoods[index] = hit;
                    }
                }
            }
            let evidence = hit_evidence + outlier_evidence;
            if modeled_weight <= 0.0 || !evidence.is_finite() || evidence == outlier_evidence {
                continue;
            }
            // Marginalize short and random returns over the prior. An unmapped
            // obstacle should dilute a wall observation without pulling the
            // robot toward it. Particles without a prediction stay neutral.
            let background = outlier_evidence / modeled_weight;
            let inverse_mean = modeled_weight / evidence;
            let mut total = 0.0;
            for (&weight, likelihood) in posterior.iter().zip(&mut likelihoods) {
                *likelihood = if likelihood.is_finite() {
                    weight * ((*likelihood + background) * inverse_mean)
                } else {
                    weight
                };
                total += *likelihood;
            }
            if !total.is_finite() || total <= 0.0 {
                continue;
            }
            let inverse = total.recip();
            for (weight, likelihood) in posterior.iter_mut().zip(&likelihoods) {
                *weight = likelihood * inverse;
            }
            self.last_used_beams |= 1u128.checked_shl(index as u32).unwrap_or(0);
            used = true;
        }
        for fix in fixes {
            let mut total = 0.0;
            for ((particle, weight), result) in self
                .particles
                .iter()
                .zip(posterior.iter())
                .zip(&mut likelihoods)
            {
                let angle = fix.heading.map_or(0.0, |heading| {
                    wrap_heading(heading - particle.pose.heading).value
                });
                let error =
                    (fix.position - particle.pose.position).extend(angle) / fix.standard_deviation;
                *result = weight * libm::exp(-0.5 * error.length_squared());
                total += *result;
            }
            if total.is_finite() && total > 0.0 {
                for (weight, result) in posterior.iter_mut().zip(&likelihoods) {
                    *weight = result / total;
                }
                used = true;
            }
        }
        if !used {
            return None;
        }
        for (particle, weight) in self.particles.iter_mut().zip(posterior) {
            particle.weight = *weight;
        }
        let mut estimate = if fixed_rotation.is_some() {
            let (position, deviation) = self.position_moments();
            Estimate {
                pose: Pose::new(position, self.particles[0].pose.heading),
                standard_deviation: deviation.extend(0.0),
            }
        } else {
            self.estimate(&orientations)
        };
        if let Some(contact) = self.contact {
            estimate.pose = contact.project(estimate.pose);
        }
        let squared_weight = self
            .particles
            .iter()
            .map(|p| p.weight * p.weight)
            .sum::<f64>();
        // After a resample the swap leaves this estimate's weighted input
        // in scratch. Otherwise the active population is already the posterior.
        self.scratch.clear();
        if squared_weight * self.config.count as f64 > 2.0 {
            self.resample();
        }
        Some(estimate)
    }

    /// Bit i identifies a submitted beam that actually updated particle weights.
    /// The mask reports up to 128 beams from the most recent observation.
    pub fn last_used_beams(&self) -> u128 {
        self.last_used_beams
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{localization::mcl::ParticleConfig, qty};

    fn correction(distance: f64, sigma: f64) -> f64 {
        let config = ParticleConfig::new()
            .with_particles(8)
            .with_outlier_weight(0.25);
        let mut filter = ParticleFilter::new(Pose::default(), config).unwrap();
        for (index, particle) in filter.particles.iter_mut().enumerate() {
            particle.pose.position = DVec2::Y * if index % 2 == 0 { 0.005 } else { -0.005 };
        }
        let wall = Surface::new(DVec2::new(-1., 1.), DVec2::ONE, qty!(1 m));
        let beam = Beam {
            mount: Pose::default(),
            distance: qty!((distance) m),
            max_range: qty!(2 m),
            surface_mask: 1,
        };
        let quality = BeamQuality {
            min_range: qty!(0.05 m),
            sigma: qty!((sigma) m),
        };
        filter
            .observe_position_with_quality(&[beam], &[quality], &[wall], qty!(0 deg))
            .map_or(0., |estimate| estimate.pose.position.y)
    }

    #[test]
    fn weak_wall_matches_taper_into_the_outlier_background() {
        // Both predictions are over 90 mm away. At 3.5 sigma most of the
        // evidence is clutter, but the closer prediction still gains weight.
        let weak = correction(0.86, 0.04);
        assert!(weak > 0. && weak < correction(0.90, 0.04));
        assert!(correction(0.86, 0.07) > weak);
        assert!(correction(0.2, 0.04).abs() < 1e-12);
        assert!(correction(1.14, 0.04) < 0.);
    }
}
