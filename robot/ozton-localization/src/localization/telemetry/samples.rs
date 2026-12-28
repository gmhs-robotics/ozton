//! Prepare only the payloads selected for this localization frame.
use ozton_diagnostics::serial::{Frame, Level};
use ozton_log::Value;
use ozton_math::{geometry::Pose, localization::observation::RangeObservation};

use super::{Localizer, MAX_RANGES, Update, meters};
use crate::localizer::PoseTrust;

pub(super) fn pose(frame: Frame, update: &Update, localizer: &Localizer<'_>) {
    let pose = update.pose;
    let trust = localizer.pose_trust();
    use ozton_log::{PoseMethod, RobotPose};
    let mut robot_pose = RobotPose::new(
        PoseMethod::Estimated,
        [pose.position.x, pose.position.y, pose.heading.value],
    );
    if let Some(covariance) = localizer.position_covariance() {
        robot_pose.uncertainty.x_std_m = (covariance.x_axis.x >= 0.0)
            .then(|| covariance.x_axis.x.sqrt())
            .filter(|v| v.is_finite());
        robot_pose.uncertainty.y_std_m = (covariance.y_axis.y >= 0.0)
            .then(|| covariance.y_axis.y.sqrt())
            .filter(|v| v.is_finite());
    }
    ozton_diagnostics::serial::robot_pose(
        frame,
        robot_pose,
        trust != PoseTrust::Unregistered,
        trust == PoseTrust::Trusted,
    );
}

pub(super) fn details(frame: Frame, update: &Update, localizer: &Localizer<'_>) {
    let [lateral, forward, yaw] = localizer.velocity_uncertainty();
    let covariance = localizer.position_covariance();
    frame.record(
        Level::Trace,
        "VELOCITY_UNCERTAINTY",
        format_args!("lateral_sigma_mps={lateral:.4},forward_sigma_mps={forward:.4},yaw_sigma_radps={yaw:.4},cov_xx_m2={:.7},cov_xy_m2={:.7},cov_yy_m2={:.7}",
            covariance.map_or(f64::NAN, |p| p.x_axis.x),
            covariance.map_or(f64::NAN, |p| p.x_axis.y),
            covariance.map_or(f64::NAN, |p| p.y_axis.y)),
    );
    for (source, pose) in [
        ("odometry", Some(update.odometry)),
        ("prediction", Some(update.predicted)),
        ("candidate", update.candidate),
    ] {
        if let Some(Pose { position, heading }) = pose {
            frame.typed(
                Level::Trace,
                "LOCALIZATION_POSE",
                [
                    ("source", Value::Text(source)),
                    ("x_m", Value::measurement(position.x)),
                    ("y_m", Value::measurement(position.y)),
                    ("heading_rad", Value::measurement(heading.value)),
                ],
            );
        }
    }
}

pub(super) fn ranges(
    frame: Frame,
    update: &Update,
    localizer: &Localizer<'_>,
    readings: &[Option<RangeObservation>; MAX_RANGES],
) {
    for (index, &reading) in readings.iter().enumerate().take(localizer.range_count()) {
        let report = update.ranges[index];
        let reading = report.and_then(|report| report.observation).or(reading);
        let (verdict, reason, hit, residual) = match report.map(|report| report.constraint) {
            Some(Ok(constraint)) => (
                "accepted",
                None,
                Some(constraint.hit.surface),
                constraint.residual,
            ),
            Some(Err(rejection)) => ("rejected", Some(rejection), None, f64::NAN),
            None => ("inactive", None, None, f64::NAN),
        };
        let config = localizer.range_config(index);
        let constraint = report.and_then(|report| report.constraint.ok());
        let predicted_m = constraint.map_or(f64::NAN, |c| c.hit.distance);
        let sigma_m = config
            .zip(constraint)
            .zip(report.and_then(|r| r.calibrated_distance))
            .map_or(f64::NAN, |((sensor, c), distance)| {
                sensor.range_sigma(ozton_math::qty!((distance.value.max(c.hit.distance)) m))
            });
        frame.record(Level::Trace, "LOCALIZATION_RANGE", format_args!(
            "index={index},status={verdict},reason={reason:?},sample_ms={:.0},distance_m={:.4},calibrated_m={:.4},confidence={:.3},occluded={},surface={hit:?},residual_m={residual:.4},predicted_m={predicted_m:.4},range_sigma_m={sigma_m:.4}",
            reading.map_or(f64::NAN, |reading| reading.timestamp.as_secs_f64() * 1000.0),
            meters(reading.map(|reading| reading.distance)),
            meters(report.and_then(|report| report.calibrated_distance).or_else(|| {
                reading.zip(localizer.range_config(index)).map(|(sample, config)| sample.distance - config.bias)
            })),
            reading.map_or(f64::NAN, |reading| reading.confidence),
            reading.is_some_and(|reading| reading.occluded),
        ));
    }
}
