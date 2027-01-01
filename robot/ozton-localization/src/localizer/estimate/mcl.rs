//! Monte Carlo pose correction using timestamped, associated range observations.

use glam::DVec2;
use ozton_diagnostics::{channel_enabled, log_row};
use ozton_math::{
    geometry::{BodyDelta, Pose},
    localization::{
        mcl::{Beam, BeamQuality, ParticleConfig, ParticleFilter},
        range::{Constraint, Rejection, fit_consensus},
    },
    path::clearance::WallContactConstraint,
    uom::si::f64::Angle,
};

use super::{MAX_RANGES, Observations, PoseEstimator, RangeRoles};

/// Independent Monte Carlo pose correction with reusable transactional particle storage.
pub struct Mcl {
    filter: ParticleFilter,
    candidate: ParticleFilter,
    config: ParticleConfig,
    yaw_rate: f64,
    used_sensors: u8,
}

#[cfg(feature = "logging")]
impl crate::Localizer<'_> {
    pub(crate) fn mcl_used_sensors(&self) -> u8 {
        match &self.filter {
            crate::Filter::Mcl(mcl) if self.corrections_enabled() => mcl.used_sensors,
            _ => 0,
        }
    }

    pub(crate) fn mcl_filter(&self) -> Option<&ParticleFilter> {
        match &self.filter {
            crate::Filter::Mcl(mcl) if self.corrections_enabled() => Some(&mcl.filter),
            _ => None,
        }
    }
}

impl Mcl {
    pub fn new(pose: Pose, config: ParticleConfig) -> Option<Self> {
        let filter = ParticleFilter::new(pose, config)?;
        let candidate = filter.clone();
        Some(Self {
            filter,
            candidate,
            config,
            yaw_rate: 0.0,
            used_sensors: 0,
        })
    }
}

impl PoseEstimator for Mcl {
    fn range_roles(&self) -> RangeRoles {
        RangeRoles::MCL
    }

    fn name(&self, shadow: bool) -> &'static str {
        if shadow {
            "Odometry / MCL shadow"
        } else {
            "MCL"
        }
    }
    fn position_covariance(&self) -> Option<glam::DMat2> {
        Some(self.filter.position_covariance())
    }
    fn reset(&mut self, pose: Pose) {
        self.used_sensors = 0;
        self.filter.reset(pose);
        self.yaw_rate = 0.0;
    }
    fn reset_at_contact(&mut self, pose: Pose, contact: WallContactConstraint) {
        self.used_sensors = 0;
        self.filter.reset_at_contact(pose, contact);
        self.yaw_rate = 0.0;
    }
    fn set_contact_constraint(&mut self, contact: Option<WallContactConstraint>) {
        self.filter.set_contact_constraint(contact);
    }
    fn travel_error(&self) -> f64 {
        self.filter.travel_error()
    }
    fn predict(&mut self, delta: BodyDelta, seconds: f64) -> bool {
        self.predict_with_travel(delta, seconds, 0.0)
    }
    fn predict_with_travel(&mut self, delta: BodyDelta, seconds: f64, variance: f64) -> bool {
        self.yaw_rate = if seconds.is_finite() && seconds > 0.0 {
            delta.heading.value.abs() / seconds
        } else {
            0.0
        };
        let _span =
            ozton_diagnostics::profile::Span::new(ozton_diagnostics::profile::Stage::MclPredict);
        self.filter.predict_with_travel(delta, variance, seconds);
        true
    }
    fn observe(&mut self, observations: Observations<'_>) -> Option<Pose> {
        self.used_sensors = 0;
        let turning = self
            .config
            .max_correction_yaw_rate
            .is_some_and(|limit| self.yaw_rate > limit.value);
        if turning && observations.fixes.is_empty() {
            log_row!(
                Trace,
                "MCL",
                "status=turning,yaw_radps={:.5}",
                self.yaw_rate
            );
            return None;
        }
        let _span =
            ozton_diagnostics::profile::Span::new(ozton_diagnostics::profile::Stage::MclObserve);
        let Observations { predicted, map, .. } = observations;
        let empty = Beam {
            mount: Pose {
                position: DVec2::ZERO,
                heading: Angle::default(),
            },
            distance: ozton_math::qty!(0.0 m),
            max_range: ozton_math::qty!(0.0 m),
            surface_mask: u128::MAX,
        };
        let mut beams = [empty; MAX_RANGES];
        let mut qualities = [BeamQuality {
            min_range: ozton_math::qty!(0 m),
            sigma: self.config.range_sigma,
        }; MAX_RANGES];
        let mut constraints = [None; MAX_RANGES];
        let mut sensor_indices = [0; MAX_RANGES];
        let mut submitted_mask = 0u8;
        let mut geometry_rejected = 0u8;
        let mut count = 0;
        for (index, (sensor, report)) in observations
            .sensors
            .iter()
            .zip(observations.reports)
            .take(if turning { 0 } else { MAX_RANGES })
            .enumerate()
        {
            let Some(report) = report else { continue };
            let Some(distance) = report.calibrated_distance else {
                continue;
            };
            // A particle determines its own association. The central pose's
            // missed ray or edge rejection does not invalidate a fresh sample.
            match report.constraint {
                Ok(_) | Err(Rejection::NearEdge | Rejection::Grazing) => {}
                Err(Rejection::NoSurface) if sensor.surface.is_none() => {}
                Err(Rejection::NoSurface | Rejection::WrongSurface) => {
                    geometry_rejected |= 1 << index;
                    continue;
                }
                Err(_) => continue,
            }
            let range_sigma = sensor
                .range_sigma(distance)
                .max(self.config.range_sigma.value);
            let gate = sensor.effective_gate();
            qualities[count] = BeamQuality {
                min_range: gate.min_range,
                sigma: ozton_math::qty!((range_sigma) m),
            };
            if const { channel_enabled("MCL") }
                && let Ok(constraint) = report.constraint
            {
                constraints[count] =
                    Some((constraint, range_sigma * constraint.hit.incidence.abs()));
            }
            beams[count] = Beam {
                mount: sensor.mount,
                distance,
                max_range: gate.max_range,
                surface_mask: sensor.surface.map_or(sensor.surface_mask, |surface| {
                    sensor.surface_mask & 1u128.checked_shl(surface as u32).unwrap_or(0)
                }),
            };
            sensor_indices[count] = index;
            submitted_mask |= 1 << index;
            count += 1;
        }
        if count == 0 && observations.fixes.is_empty() {
            if !const { channel_enabled("MCL") } {
                return None;
            }
            if geometry_rejected != 0 {
                log_row!(
                    Trace,
                    "MCL_BEAMS",
                    "submitted=0,used=0,residual_rejected=0,geometry_rejected={geometry_rejected}"
                );
            }
            let mut no_surface = 0;
            let mut no_new_packet = 0;
            let mut residual = 0;
            let mut quality = 0;
            for report in observations.reports.iter().flatten() {
                match report.constraint {
                    Ok(_) => residual += 1,
                    Err(Rejection::NoSurface) => no_surface += 1,
                    Err(Rejection::Missing | Rejection::Duplicate) => no_new_packet += 1,
                    Err(_) => quality += 1,
                }
            }
            let status = if no_surface == 0 && residual == 0 && quality == 0 {
                "no_fresh_beams"
            } else {
                "no_consistent_beams"
            };
            log_row!(
                Trace,
                "MCL",
                "status={status},beams=0,no_surface={no_surface},no_new_packet={no_new_packet},residual_rejected={residual},quality_rejected={quality}"
            );
            return None;
        }
        self.candidate.clone_from(&self.filter);
        let estimate = self.candidate.observe_frame(
            &beams[..count],
            map,
            predicted.heading,
            Some(&qualities[..count]),
            observations.fixes,
        );
        let used = self.candidate.last_used_beams();
        let mut used_mask = 0u8;
        for (index, sensor) in sensor_indices[..count].iter().enumerate() {
            if used & (1 << index) != 0 {
                used_mask |= 1 << sensor;
            }
        }
        let rank = if const { channel_enabled("MCL") } {
            let mut used_constraints = [(Constraint::default(), 0.0); MAX_RANGES];
            let mut constraint_count = 0;
            for (index, constraint) in constraints[..count].iter().enumerate() {
                if used & (1 << index) != 0
                    && let Some(constraint) = constraint
                {
                    used_constraints[constraint_count] = *constraint;
                    constraint_count += 1;
                }
            }
            let residual_rejected = submitted_mask & !used_mask;
            log_row!(
                Trace,
                "MCL_BEAMS",
                "submitted={submitted_mask},used={used_mask},residual_rejected={residual_rejected},geometry_rejected={geometry_rejected}"
            );
            fit_consensus(&used_constraints[..constraint_count]).map_or(0, |fit| fit.axes)
        } else {
            0
        };
        let Some(estimate) = estimate else {
            log_row!(
                Trace,
                "MCL",
                "status=no_particle_estimate,beams={count},rank={rank}"
            );
            return None;
        };

        let pose = estimate.pose;
        if !pose.is_finite() {
            log_row!(
                Trace,
                "MCL",
                "status=invalid_candidate,beams={count},rank={rank}"
            );
            return None;
        }
        if const { channel_enabled("MCL") } {
            let correction = pose.position - predicted.position;
            let deviation = estimate.standard_deviation;
            log_row!(
                Trace,
                "MCL",
                "status=estimated,beams={count},rank={rank},particle_x_m={:.5},particle_y_m={:.5},particle_heading_rad={:.5},sigma_x_m={:.5},sigma_y_m={:.5},gain=1.00000,dx_m={:.5},dy_m={:.5},candidate_x_m={:.5},candidate_y_m={:.5}",
                estimate.pose.position.x,
                estimate.pose.position.y,
                estimate.pose.heading.value,
                deviation.x,
                deviation.y,
                correction.x,
                correction.y,
                pose.position.x,
                pose.position.y
            );
        }
        core::mem::swap(&mut self.filter, &mut self.candidate);
        self.used_sensors = used_mask;
        Some(pose)
    }
}
