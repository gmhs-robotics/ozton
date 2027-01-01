use super::*;

impl DifferentialFeedback {
    /// Geometric arrival for a chained transition; no stationary dwell is required.
    pub(crate) fn transit_reached(
        &self,
        target: DifferentialTarget,
        feedback: Feedback,
        options: DriveOptions,
    ) -> bool {
        let pose = feedback.pose;
        let position = options.position_tolerance.value;
        let angle = options.heading_tolerance.value;
        let facing = |heading| wrap_heading(heading - pose.heading).value.abs() <= angle;
        match target {
            DifferentialTarget::TurnBy { sweep, .. } => self.remaining_turn(sweep).abs() <= angle,
            DifferentialTarget::Turn { heading } | DifferentialTarget::Swing { heading, .. } => {
                facing(heading)
            }
            DifferentialTarget::TurnToPoint { target, offset } => {
                let delta = target - pose.position;
                delta.length() <= position || facing(point_heading(delta, offset, false))
            }
            DifferentialTarget::DriveToPoint { target, offset, .. } => {
                pose.transform_point(offset).distance(target) <= position
            }
            DifferentialTarget::DriveToPose { target, .. } => {
                pose.position.distance(target.position) <= position && facing(target.heading)
            }
            DifferentialTarget::DriveDistance {
                meters, heading, ..
            } => {
                let travel = self
                    .start_travel
                    .map_or(0.0, |start| feedback.forward_travel.value - start);
                (meters.value - travel).abs() <= position
                    && heading.or(self.start_heading).is_none_or(facing)
            }
            DifferentialTarget::DriveArc { radius, sweep, .. } => {
                let travel = self
                    .start_travel
                    .map_or(0.0, |start| feedback.forward_travel.value - start);
                (radius.value * sweep.value.abs() - travel).abs() <= position
                    && self
                        .start_heading
                        .is_some_and(|start| facing(start + sweep))
            }
        }
    }
}

#[test]
fn settling_must_stay_inside_the_requested_pose_tolerance() {
    use ozton_math::qty;

    let mut controller = DifferentialFeedback::new(DriveTuning::new());
    let options = DriveOptions::differential(qty!(0.33 m), qty!(0.5 m/s));
    let target = DifferentialTarget::DriveToPose {
        target: Pose::new(DVec2::ZERO, qty!(0 rad)),
        reverse: false,
        maximum_speed: options.maximum_wheel_speed,
    };
    let mut ready = |position| {
        let feedback = Feedback {
            time: Duration::ZERO,
            pose: Pose::new(position, qty!(0 rad)),
            tilt: None,
            forward_travel: Length::ZERO,
            forward_velocity: Velocity::ZERO,
            lateral_velocity: Velocity::ZERO,
            angular_velocity: AngularVelocity::ZERO,
            ranges: [None; ozton_math::localization::observation::MAX_RANGES],
            reset_accepted: false,
        };
        controller
            .desired(target, feedback, Duration::from_millis(10), options)
            .1
    };
    assert!(ready(-DVec2::Y * 0.024));
    assert!(!ready(-DVec2::Y * 0.032));
    assert!(ready(-DVec2::Y * 0.020));
    assert!(!ready(DVec2::X * (options.position_tolerance.value * 1.05)));
    assert!(controller.pose_recentering);
}

#[test]
fn point_offset_follows_pose_updates_and_stops_at_the_tool() {
    use ozton_math::qty;

    let mut options = DriveOptions::differential(qty!(0.33 m), qty!(0.6 m/s));
    options.position_tolerance = qty!(6 mm);
    let mut controller = DifferentialFeedback::new(DriveTuning::new());
    let offset = DVec2::new(-0.02, 0.2);
    let aligned = Pose::new(DVec2::new(0.5, 0.3), qty!(90 deg));
    let target = DifferentialTarget::DriveToPoint {
        target: aligned.transform_point(offset),
        offset,
        reverse: false,
        maximum_speed: options.maximum_wheel_speed,
    };
    let mut step = |pose: Pose| {
        let feedback = Feedback {
            time: Duration::ZERO,
            pose,
            tilt: None,
            forward_travel: Length::ZERO,
            forward_velocity: Velocity::ZERO,
            lateral_velocity: Velocity::ZERO,
            angular_velocity: AngularVelocity::ZERO,
            ranges: [None; ozton_math::localization::observation::MAX_RANGES],
            reset_accepted: false,
        };
        controller.desired(target, feedback, Duration::from_millis(10), options)
    };
    let ([left, right], ready) = step(Pose {
        position: aligned.position + DVec2::X * 0.03,
        ..aligned
    });
    assert!(!ready && left + right > 0.);
    let ([left, right], ready) = step(Pose {
        position: aligned.position - DVec2::Y * 0.015,
        ..aligned
    });
    assert!(!ready && left > right);
    let ([left, right], ready) = step(Pose {
        position: aligned.position - DVec2::X * 0.01,
        ..aligned
    });
    assert!(!ready && left + right < 0.);
    assert_eq!(step(aligned), ([0., 0.], true));
}
