use glam::{DVec2, DVec3};
use ozton_math::{
    geometry::{BodyDelta, wrap_heading},
    localization::wheel_fit::fit_wheel_motion,
    uom::si::f64::Length,
};

use crate::Snapshot;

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
    has_forward_projection: bool,
    previous: Vec<Option<Length>>,
    travel: Vec<Option<f64>>,
}

impl WheelOdometry {
    pub fn new(projections: impl IntoIterator<Item = DVec3>) -> Self {
        let projections: Vec<_> = projections.into_iter().collect();
        let has_forward_projection = projections.iter().any(|row| row.y.abs() > 1e-6);
        let previous = vec![None; projections.len()];
        let travel = vec![None; projections.len()];
        Self {
            projections,
            has_forward_projection,
            previous,
            travel,
        }
    }

    /// A projected pod with a forward component may be a better forward source
    /// than drive-wheel velocity. Do not overwrite its fitted velocity.
    pub fn has_forward_projection(&self) -> bool {
        self.has_forward_projection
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
    ) -> BodyDelta {
        let yaw = if use_imu {
            previous
                .imu
                .zip(next.imu)
                .map(|(before, after)| wrap_heading(after - before))
                .filter(|yaw| yaw.is_finite())
        } else {
            None
        };
        let pods = self
            .projections
            .iter()
            .copied()
            .zip(&self.travel)
            .filter_map(|(row, travel)| Some((row, (*travel)?)));
        // A full-rank solution needs two independent rows with known yaw,
        // or three without it. Avoid solving an underdetermined pod-only fit.
        let required = if yaw.is_some() { 2 } else { 3 };
        if self.travel.iter().filter(|travel| travel.is_some()).count() >= required
            && let Some(movement) = fit_wheel_motion(pods.clone(), yaw, false)
        {
            return movement;
        }

        let width = track_width.filter(|width| width.value.is_finite() && width.value > 0.0);
        let drive = drive_rows(previous, next, drive, width)
            .into_iter()
            .flatten()
            .map(|(row, travel)| (row * 0.5, travel * 0.5));
        let observations = pods.chain(drive);
        // The partial-enabled solver already attempts the full-rank solution.
        fit_wheel_motion(observations, yaw, true).unwrap_or(BodyDelta {
            translation: DVec2::ZERO,
            heading: yaw.unwrap_or_default(),
        })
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
