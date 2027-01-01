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
            let mut evidence = 0.0;
            let mut hit_evidence = 0.0;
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
                    let (mut hit, mut likelihood) = model.likelihood(distance);
                    // Gate the hit component at each hypothesis. A reading far
                    // from the mean can still be a good fit for other particles.
                    if self
                        .config
                        .max_range_residual
                        .is_some_and(|limit| (distance - beam.distance.value).abs() > limit.value)
                    {
                        likelihood -= hit;
                        hit = 0.0;
                    }
                    if hit.is_finite() && likelihood.is_finite() {
                        modeled_weight += particle.weight;
                        hit_evidence += particle.weight * hit;
                        evidence += particle.weight * likelihood;
                        likelihoods[index] = likelihood;
                    }
                }
            }
            if modeled_weight <= 0.0
                || evidence <= 0.0
                || !evidence.is_finite()
                || hit_evidence < evidence * self.config.beam_model.minimum_hit_probability
            {
                continue;
            }
            // Test every beam against the same prior. Missing geometry receives
            // the prior conditional mean and contributes a factor of one.
            let mean = evidence / modeled_weight;
            let mut total = 0.0;
            for (&weight, likelihood) in posterior.iter().zip(&mut likelihoods) {
                *likelihood = if likelihood.is_finite() {
                    weight * (*likelihood / mean)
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
