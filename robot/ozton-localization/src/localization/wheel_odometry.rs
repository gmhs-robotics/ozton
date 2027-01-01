use glam::{DVec2, DVec3};
use ozton_math::{
    geometry::{BodyDelta, wrap_heading},
    localization::wheel_fit::fit_wheel_motion_with_process_noise,
    uom::si::f64::Length,
};

use crate::{Snapshot, VelocityConfig};

/// How paired drive encoder readings can constrain the pose.
#[derive(Clone, Copy)]
pub enum DriveWheels {
    Forward,
    ForwardAndHeading,
}

/// Fits body movement from cumulative pod readings and fresh drive/IMU data.
/// Geometry and baselines are stored here. Sensor ownership stays with tracking.
pub struct WheelOdometry {
    projections: Vec<DVec3>,
    previous: Vec<Option<Length>>,
    travel: Vec<Option<f64>>,
}

impl WheelOdometry {
    pub fn new(projections: impl IntoIterator<Item = DVec3>) -> Self {
        let projections: Vec<_> = projections.into_iter().collect();
        let previous = vec![None; projections.len()];
        let travel = vec![None; projections.len()];
        Self {
            projections,
            previous,
            travel,
        }
    }

    /// A projected pod with a forward component may be a better forward source
    /// than drive-wheel velocity. Do not overwrite its fitted velocity.
    pub fn has_forward_projection(&self) -> bool {
        self.projections
            .iter()
            .zip(&self.travel)
            .any(|(row, sample)| row.y.abs() > 1e-6 && sample.is_some())
    }

    pub fn observe(&mut self, positions: &[Option<Length>]) {
        for (index, (previous, travel)) in
            self.previous.iter_mut().zip(&mut self.travel).enumerate()
        {
            let position = positions
                .get(index)
                .copied()
                .flatten()
                .filter(|value| value.value.is_finite());
            *travel = std::mem::replace(previous, position)
                .zip(position)
                .map(|(before, after)| after.value - before.value)
                .filter(|value| value.is_finite());
        }
    }

    pub fn delta(
        &self,
        previous: Snapshot,
        next: Snapshot,
        drive: Option<DriveWheels>,
        track_width: Option<Length>,
        use_imu: bool,
        config: VelocityConfig,
    ) -> (BodyDelta, f64) {
        let yaw = if use_imu {
            previous
                .imu
                .zip(next.imu)
                .map(|(before, after)| wrap_heading(after - before))
                .filter(|yaw| yaw.is_finite())
        } else {
            None
        };
        let encoder_variance = 2.0 * config.travel_sigma.powi(2);
        // Adjacent increments share an encoder endpoint with opposite signs.
        // Its noise affects the fit, but only slip accumulates with travel.
        let weighted = |row: DVec3, value: f64, reading: f64, slip: f64| {
            let variance = reading + slip;
            let precision = variance.sqrt().recip();
            (row * precision, value * precision, slip / variance)
        };
        let pods = self
            .projections
            .iter()
            .copied()
            .zip(&self.travel)
            .filter_map(|(row, travel)| {
                let travel = (*travel)?;
                Some(weighted(
                    row,
                    travel,
                    encoder_variance,
                    config.pod_variance_per_meter * travel.abs(),
                ))
            });
        let width = track_width.filter(|width| width.value.is_finite() && width.value > 0.0);
        let drive = drive_rows(previous, next, drive, width);
        // Both drive encoders share traction uncertainty. Give their mean
        // the configured variance whether the pair also supplies yaw or not.
        let count = drive.iter().flatten().count() as f64;
        let distance = drive
            .iter()
            .flatten()
            .map(|(_, travel)| travel.abs())
            .sum::<f64>();
        let slip = config.drive_variance_per_meter * distance;
        let drive = drive
            .into_iter()
            .flatten()
            .map(|(row, value)| weighted(row, value, count * encoder_variance, slip));
        let imu = yaw.map(|angle| {
            weighted(
                DVec3::Z,
                angle.value,
                2.0 * config.heading_sigma.powi(2),
                0.0,
            )
        });
        fit_wheel_motion_with_process_noise(pods.chain(drive).chain(imu), None, true).unwrap_or((
            BodyDelta {
                translation: DVec2::ZERO,
                heading: yaw.unwrap_or_default(),
            },
            0.0,
        ))
    }
}

fn drive_rows(
    previous: Snapshot,
    next: Snapshot,
    drive: Option<DriveWheels>,
    width: Option<Length>,
) -> [Option<(DVec3, f64)>; 2] {
    if drive.is_none() {
        return [None; 2];
    }
    let [left, right] = [0, 1].map(|index| {
        let travel = next.drive[index]?.value - previous.drive[index]?.value;
        travel.is_finite().then_some(travel)
    });
    if matches!(drive, Some(DriveWheels::ForwardAndHeading))
        && let Some(width) = width
    {
        return [
            left.map(|travel| (DVec3::new(0.0, 1.0, -0.5 * width.value), travel)),
            right.map(|travel| (DVec3::new(0.0, 1.0, 0.5 * width.value), travel)),
        ];
    }
    let forward = match (left, right) {
        (Some(left), Some(right)) => Some((left + right) * 0.5),
        (left, right) => left.or(right),
    };
    [forward.map(|travel| (DVec3::Y, travel)), None]
}
