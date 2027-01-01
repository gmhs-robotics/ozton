use ozton_math::{localization::mcl::ParticleConfig, qty};

use super::*;

fn estimators() -> [Estimator; 2] {
    [
        ParticleConfig::new()
            .with_particles(128)
            .with_initial_position_spread(qty!(0.02 m), qty!(1 deg))
            .with_range_sigma(qty!(0.035 m))
            .with_outlier_weight(0.2)
            .with_max_correction_yaw_rate(qty!(0.8 rad/s))
            .into(),
        EkfConfig {
            initial_variance: glam::DVec3::new(
                0.02_f64.powi(2),
                0.02_f64.powi(2),
                qty!(1 deg).value.powi(2),
            ),
            ..EkfConfig::default()
        }
        .into(),
    ]
}

fn setup(estimator: Estimator, shadow: bool) -> Localizer<'static> {
    let corners = [
        DVec2::new(-1., 1.),
        DVec2::ONE,
        DVec2::new(1., -1.),
        -DVec2::ONE,
    ];
    let map = corners
        .iter()
        .zip(corners.iter().cycle().skip(1))
        .map(|(&start, &end)| Surface::new(start, end, qty!(1 m)))
        .collect();
    let mounts = [0., -90., 180., 90.]
        .map(|angle| RangeSensorConfig::new(Pose::new(DVec2::ZERO, qty!((angle) deg))));
    let mut localizer = Localizer::new_owned(
        Config::new(Duration::from_millis(100), estimator, shadow),
        Pose::default(),
        map,
        mounts.to_vec(),
    )
    .unwrap();
    assert!(localizer.set_pose(Pose::default()));
    assert!(matches!(
        localizer.update(
            Snapshot::default(),
            &[],
            MotionObservations::default(),
            |_, _| BodyDelta::default()
        ),
        Err(Fault::Initializing)
    ));
    localizer
}

fn tick(
    localizer: &mut Localizer<'_>,
    step: u64,
    travel: f64,
    distances: [Option<f64>; 4],
) -> Update {
    let time = Duration::from_millis(20 * step);
    let ranges = distances.map(|reading| {
        reading.map(|value| RangeObservation {
            timestamp: time,
            distance: qty!((value) m),
            confidence: 1.,
            occluded: false,
        })
    });
    localizer
        .update(
            Snapshot {
                time,
                ..Default::default()
            },
            &ranges,
            MotionObservations {
                forward_rate: Some(travel / 0.02),
                ..Default::default()
            },
            |_, _| BodyDelta {
                translation: DVec2::Y * travel,
                ..Default::default()
            },
        )
        .unwrap()
}

#[test]
fn corner_range_contributes_even_when_the_center_ray_is_ambiguous() {
    use ozton_math::localization::range::Rejection;

    let mut localizer = setup(estimators()[0], false);
    assert!(localizer.set_pose(Pose::new(DVec2::ZERO, qty!(45 deg))));
    assert!(matches!(
        localizer.update(
            Snapshot::default(),
            &[],
            MotionObservations::default(),
            |_, _| BodyDelta::default()
        ),
        Err(Fault::Initializing)
    ));
    // The right sensor points directly between the north and east walls.
    let update = tick(&mut localizer, 1, 0., [None, Some(1.36), None, None]);
    assert!(matches!(
        update.ranges[1].unwrap().constraint,
        Err(Rejection::NearEdge)
    ));
    assert!(matches!(update.correction, Correction::Accepted));
    assert!(update.pose.position.x + update.pose.position.y > 0.005);
    #[cfg(feature = "logging")]
    assert_eq!(localizer.mcl_used_sensors(), 0b0010);

    let duplicate = RangeObservation {
        timestamp: update.raw.time,
        distance: qty!(1.36 m),
        confidence: 1.,
        occluded: false,
    };
    let next = localizer
        .update(
            Snapshot {
                time: Duration::from_millis(40),
                ..Default::default()
            },
            &[None, Some(duplicate)],
            MotionObservations::default(),
            |_, _| BodyDelta::default(),
        )
        .unwrap();
    assert!(matches!(
        next.ranges[1].unwrap().constraint,
        Err(Rejection::Duplicate)
    ));
    assert!(matches!(next.correction, Correction::None));
    #[cfg(feature = "logging")]
    assert_eq!(localizer.mcl_used_sensors(), 0);
}

#[test]
fn stationary_placement_correction_does_not_create_travel() {
    for estimator in estimators() {
        let mut localizer = setup(estimator, false);
        for step in 1..=50 {
            tick(
                &mut localizer,
                step,
                0.,
                [None, Some(0.891), Some(0.728), Some(1.132)],
            );
        }
        let position = localizer.pose().position;
        assert!(
            (position.x - 0.12).abs() < 0.025,
            "{estimator:?} {position:?}"
        );
        assert!(position.y.abs() < 0.03, "{estimator:?} {position:?}");
        assert_eq!(localizer.forward_travel(), 0.);
    }
}

#[test]
fn sustained_spin_is_not_route_progress() {
    for estimator in estimators() {
        for rate in [0., 0.25, -0.25] {
            let mut localizer = setup(estimator, false);
            let wheel = if rate < 0. { -0.012 } else { 0.012 };
            for step in 1..=51 {
                let actual = (step - 1) as f64 * 0.02 * rate;
                let update = tick(
                    &mut localizer,
                    step,
                    if step == 1 { 0. } else { wheel },
                    [Some(1. - actual), None, Some(1. + actual), None],
                );
                if step == 51 {
                    assert!((update.odometry.position.y - wheel * 50.).abs() < 1e-6);
                    assert!(
                        (update.pose.position.y - actual).abs() < 0.035,
                        "{estimator:?} {actual} {:?}",
                        update.pose
                    );
                    assert!(
                        (update.forward_velocity - rate).abs() < 0.06,
                        "{}",
                        update.forward_velocity
                    );
                    assert!(
                        (localizer.forward_travel() - actual).abs() < 0.035,
                        "{}",
                        localizer.forward_travel()
                    );
                }
            }
        }
    }
}

#[test]
fn isolated_short_returns_and_transverse_beams_cannot_stop_forward_motion() {
    for estimator in estimators() {
        let mut localizer = setup(estimator, false);
        for step in 1..=30 {
            tick(
                &mut localizer,
                step,
                0.01,
                [Some(0.2), Some(1.), None, Some(1.)],
            );
        }
        assert!((localizer.forward_travel() - 0.3).abs() < 0.035);
        assert!((localizer.pose().position.y - 0.3).abs() < 0.035);
    }
}

#[test]
fn shadow_and_raw_odometry_preserve_encoder_motion() {
    for estimator in estimators().into_iter().chain([Estimator::Odometry]) {
        let mut localizer = setup(estimator, !matches!(estimator, Estimator::Odometry));
        for step in 1..=30 {
            tick(&mut localizer, step, 0.01, [Some(1.), None, Some(1.), None]);
        }
        assert!((localizer.forward_travel() - 0.3).abs() < 1e-6);
        assert!((localizer.pose().position.y - 0.3).abs() < 1e-6);
    }
}

#[test]
fn single_range_constrains_differential_wheel_travel() {
    use crate::localization::wheel_odometry::{DriveWheels, WheelOdometry};
    let wheels = WheelOdometry::new([]);
    let width = Some(qty!(0.3 m));
    for estimator in estimators() {
        for imu in [Some(qty!(0 deg)), None] {
            let mut localizer = setup(estimator, false);
            for step in 0..=140 {
                let time = Duration::from_millis(20 * (step + 1));
                let fraction = step as f64 / 140.;
                let drive = [0.978, 0.124].map(|total| Some(qty!((fraction * total) m)));
                let sample = RangeObservation {
                    timestamp: time,
                    distance: qty!(1 m),
                    confidence: 1.,
                    occluded: false,
                };
                localizer
                    .update_weighted(
                        Snapshot { time, drive, imu },
                        &[Some(sample)],
                        &[],
                        MotionObservations::default(),
                        |before, after, config| {
                            wheels.delta(
                                before,
                                after,
                                Some(DriveWheels::Forward),
                                width,
                                true,
                                config,
                            )
                        },
                    )
                    .unwrap();
            }
            assert!(
                localizer.forward_travel().abs() < 0.04,
                "{estimator:?} {}",
                localizer.forward_travel()
            );
            assert!(
                localizer.pose().position.y.abs() < 0.04,
                "{:?}",
                localizer.pose()
            );
        }
    }
}

#[test]
fn staggered_ranges_and_subsequent_dead_reckoning() {
    for estimator in estimators() {
        for reverse in [false, true] {
            let mut localizer = setup(estimator, false);
            for step in 1..=40 {
                let front = step % 2 == 0;
                tick(
                    &mut localizer,
                    step,
                    0.012,
                    [front.then_some(1.), None, (!front).then_some(1.), None],
                );
            }
            assert!(
                localizer.forward_travel().abs() < 0.045,
                "{}",
                localizer.forward_travel()
            );
            let prior = localizer.forward_travel();
            let movement = if reverse { -0.01 } else { 0.01 };
            for step in 41..=60 {
                tick(&mut localizer, step, movement, [None; 4]);
            }
            let gained = localizer.forward_travel() - prior;
            assert!((gained - 20. * movement).abs() <= 0.051, "{gained}");
        }
    }
}

#[test]
fn normal_traction_and_a_single_bad_packet_preserve_progress() {
    for estimator in estimators() {
        let mut localizer = setup(estimator, false);
        for step in 1..=50 {
            let distance = step as f64 * 0.01;
            let front = if step == 17 { 0.2 } else { 1. - distance };
            tick(
                &mut localizer,
                step,
                0.01,
                [Some(front), None, Some(1. + distance), None],
            );
        }
        assert!((localizer.forward_travel() - 0.5).abs() < 0.02);
        assert!((localizer.pose().position.y - 0.5).abs() < 0.025);
    }
}

#[test]
fn duplicate_packet_cannot_reduce_uncertainty_twice() {
    for estimator in estimators() {
        let mut localizer = setup(estimator, false);
        let first = tick(&mut localizer, 1, 0., [Some(0.98), None, None, None]);
        let duplicate = first
            .ranges
            .map(|report| report.and_then(|report| report.observation));
        let second = localizer
            .update(
                Snapshot {
                    time: Duration::from_millis(40),
                    ..Default::default()
                },
                &duplicate,
                MotionObservations::default(),
                |_, _| BodyDelta::default(),
            )
            .unwrap();
        assert_eq!(first.pose, second.pose);
        assert!(second.candidate.is_none());
        assert_eq!(localizer.forward_travel(), 0.);
    }
}

#[test]
fn delayed_packets_during_spin_and_return_to_traction() {
    for estimator in estimators() {
        let mut localizer = setup(estimator, false);
        for step in 1_u64..=80 {
            let capture = step - 1;
            let actual = capture.saturating_sub(40_u64) as f64 * 0.012;
            let time = Duration::from_millis(step * 20);
            let ranges = [1. - actual, 1. + actual].map(|distance| {
                Some(RangeObservation {
                    timestamp: Duration::from_millis(capture * 20),
                    distance: qty!((distance) m),
                    confidence: 1.,
                    occluded: false,
                })
            });
            let update = localizer
                .update(
                    Snapshot {
                        time,
                        ..Default::default()
                    },
                    &[ranges[0], None, ranges[1]],
                    MotionObservations::default(),
                    |_, _| BodyDelta {
                        translation: DVec2::Y * 0.012,
                        ..Default::default()
                    },
                )
                .unwrap();
            if step == 40 || step == 80 {
                let expected = (step - 40) as f64 * 0.012;
                assert!(
                    (update.pose.position.y - expected).abs() < 0.04,
                    "{estimator:?} {step} {:?}",
                    update.pose
                );
                assert!(
                    (localizer.forward_travel() - expected).abs() < 0.04,
                    "{step} {}",
                    localizer.forward_travel()
                );
            }
        }
    }
}

#[test]
fn cumulative_encoder_noise_does_not_accumulate_with_poll_rate() {
    use crate::localization::wheel_odometry::{DriveWheels, WheelOdometry};

    let wheels = WheelOdometry::new([]);
    let config = VelocityConfig::default();
    let before = Snapshot {
        drive: [Some(qty!(0 m)); 2],
        imu: Some(qty!(0 deg)),
        ..Default::default()
    };
    for mode in [DriveWheels::Forward, DriveWheels::ForwardAndHeading] {
        let variance = |distance: f64| {
            let after = Snapshot {
                drive: [Some(qty!((distance) m)); 2],
                ..before
            };
            wheels
                .delta(before, after, Some(mode), Some(qty!(0.3 m)), true, config)
                .1
        };
        assert_eq!(variance(0.0), 0.0);
        assert!((variance(1.0) - config.drive_variance_per_meter).abs() < 1e-12);
        assert!((variance(1.0) - 100.0 * variance(0.01)).abs() < 1e-12);
    }
}

#[test]
fn independent_sources_contribute_in_proportion_to_precision() {
    use glam::DVec3;

    use crate::localization::wheel_odometry::{DriveWheels, WheelOdometry};

    let mut wheels = WheelOdometry::new([DVec3::Y, DVec3::X]);
    wheels.observe(&[Some(qty!(0 m)); 2]);
    wheels.observe(&[Some(qty!(0.01 m)), Some(qty!(0.003 m))]);
    let before = Snapshot {
        drive: [Some(qty!(0 m)); 2],
        imu: Some(qty!(0 deg)),
        ..Default::default()
    };
    let after = Snapshot {
        drive: [Some(qty!(0.03 m)), Some(qty!(0.05 m))],
        ..before
    };
    let fit = |wheels: &WheelOdometry, config| {
        wheels.delta(
            before,
            after,
            Some(DriveWheels::ForwardAndHeading),
            Some(qty!(0.3 m)),
            true,
            config,
        )
    };
    let config = VelocityConfig::default();
    let (passive, variance) = fit(&wheels, config);
    assert!((0.01..0.011).contains(&passive.translation.y));
    assert!((passive.translation.x - 0.003).abs() < 1e-8);
    assert!(passive.heading.value.abs() < 0.001);
    let (equal, _) = fit(&wheels, config.with_wheel_variances(0., 0.));
    assert!((equal.translation.y - 0.025).abs() < 1e-8);
    wheels.observe(&[None; 2]);
    let (drive, drive_variance) = fit(&wheels, config);
    assert!((drive.translation.y - 0.04).abs() < 1e-8);
    assert!(drive_variance > variance);
    let (turn, _) = fit(&wheels, config.with_heading_sigma(1.));
    assert!(turn.heading.value > 0.06);
}

#[test]
fn field_fixes_and_wheels_update_the_same_motion_state() {
    use ozton_math::localization::observation::{
        DisplacementObservation, Measurement, Observation, ObservationLayout, PoseObservation,
        SensorSample,
    };
    for estimator in estimators() {
        let localization = crate::Localization::builder()
            .build(&ObservationLayout::default())
            .unwrap();
        assert!(localization.set_estimator(estimator, false));
        localization.set_pose(Pose::default()).unwrap();
        for step in 0..=60 {
            let time = Duration::from_millis(20 * step);
            let distance = qty!((0.01 * step as f64) m);
            let measurements = [
                Measurement::Displacement(DisplacementObservation::Differential(
                    [Some(distance); 2],
                )),
                Measurement::AbsolutePose(PoseObservation {
                    time,
                    position: DVec2::ZERO,
                    heading: Some(qty!(0 deg)),
                    standard_deviation: glam::DVec3::splat(0.02),
                }),
            ];
            let observations = [0, 1].map(|source| Observation {
                source,
                time,
                measurement: measurements[source],
            });
            localization
                .update(
                    SensorSample {
                        time,
                        observations: &observations,
                    },
                    Some(qty!(0.3 m)),
                )
                .unwrap();
        }
        let feedback = localization.feedback().unwrap().unwrap();
        assert!(
            feedback.pose.position.length() < 0.025,
            "{estimator:?} {:?}",
            feedback.pose
        );
        assert!(
            feedback.forward_travel.value.abs() < 0.035,
            "{estimator:?} {:?}",
            feedback.forward_travel
        );
    }
}

#[test]
fn faster_encoder_frames_do_not_dilute_sparse_range_updates() {
    for estimator in estimators().into_iter().chain([
        Estimator::Ekf(EkfConfig::default()),
        ParticleConfig::default().into(),
    ]) {
        let mut localizer = setup(estimator, false);
        let mut speed = 0.0;
        for index in 1..=200 {
            let time = Duration::from_millis(index * 5);
            let reading = (index % 8 == 0).then_some(RangeObservation {
                timestamp: time,
                distance: qty!(1 m),
                confidence: 1.,
                occluded: false,
            });
            let update = localizer
                .update(
                    Snapshot {
                        time,
                        ..Default::default()
                    },
                    &[reading, None, reading],
                    MotionObservations {
                        forward_rate: Some(0.6),
                        ..Default::default()
                    },
                    |_, _| BodyDelta {
                        translation: DVec2::Y * 0.003,
                        ..Default::default()
                    },
                )
                .unwrap();
            if index > 160 {
                speed += update.forward_velocity / 40.;
            }
        }
        assert!(localizer.pose().position.y.abs() < 0.04);
        assert!(localizer.forward_travel().abs() < 0.06);
        assert!(speed.abs() < 0.10);
    }
}

#[test]
fn a_delayed_fix_at_rest_corrects_travel_without_a_speed_spike() {
    for estimator in estimators() {
        let mut localizer = setup(estimator, false);
        for step in 1..=30 {
            tick(&mut localizer, step, 0.01, [None; 4]);
        }
        for step in 31..=45 {
            tick(&mut localizer, step, 0., [None; 4]);
        }
        let before = localizer.forward_travel();
        for step in 46..=55 {
            let update = tick(
                &mut localizer,
                step,
                0.,
                [Some(0.78), None, Some(1.22), None],
            );
            assert!(
                update.forward_velocity.abs() < 0.08,
                "{estimator:?} {}",
                update.forward_velocity
            );
        }
        assert!(localizer.forward_travel() < before - 0.03);
    }
}
