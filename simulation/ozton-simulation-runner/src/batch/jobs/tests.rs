use super::*;

mod frozen;

pub(super) fn plan(root: &Path) -> Plan {
    Plan::batch(BatchRolloutConfig {
        project_root: root.into(),
        field_id: "empty".into(),
        route: "test".into(),
        duration_s: 1.,
        seeds: vec![1],
        pose_jitter_m: 0.,
        heading_jitter_rad: 0.,
        mode: None,
        timing: None,
        workers: 1,
    })
}

#[test]
fn queue_is_scoped_and_finished_jobs_are_bounded() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path().canonicalize().unwrap();
    let plan = plan(&root);
    let first = Job::register(&plan).unwrap();
    assert!(status(&first.id, Some(Path::new("unrelated"))).is_none());
    assert!(list(Some(&root), false)[0].get("runs").is_none());
    assert_eq!(cancel(&first.id).unwrap()["state"], "cancelled");
    assert!(check(&first.cancel).is_err());
    first.finish(None);
    let pending = Job::register(&plan).unwrap();
    for _ in 0..10 {
        let job = Job::register(&plan).unwrap();
        job.finish(Some("build error".into()));
        assert_eq!(cancel(&job.id).unwrap()["state"], "failed");
    }
    assert!(status(&first.id, None).is_none());
    assert_eq!(list(Some(&root), false).len(), 9);
    assert_eq!(status(&pending.id, None).unwrap()["state"], "queued");
    pending.finish(None);
}

#[test]
fn ranking_preserves_unknown_verdicts_and_stopped_runs() {
    let mut results = results::Results::default();
    let mut plan = plan(Path::new("."));
    plan.routes.push(plan.routes[0].clone());
    plan.routes[1].binding = Some(Choice {
        setup: "match".into(),
        alliance: "red".into(),
        side: "left".into(),
    });
    plan.candidates.push(BTreeMap::new());
    let mut outcome: RolloutOutcome = serde_json::from_value(json!({
        "seed":1,"completed":true,"duration_s":1.,"collision_time_s":0.
    }))
    .unwrap();
    results.record(0, 0, 0, &plan, None, &outcome);
    outcome.success = Some(true);
    outcome.score = Some(ScoreRecord {
        mode: ozton_simulator::MatchMode::HeadToHead,
        blue_score: 10,
        red_score: 2,
        ..Default::default()
    });
    results.record(1, 1, 0, &plan, None, &outcome);
    outcome.success = None;
    outcome.completed = false;
    outcome.stop_reason = Some("deadline".into());
    outcome.log_path = Some("failed.log".into());
    results.record(2, 0, 1, &plan, None, &outcome);
    assert_eq!(results.best()["selection"], 1);
    assert_eq!(results.best()["mean_score"], 2.0);
    let mut detail = json!({});
    results.detail(&mut detail);
    assert_eq!((results.passed, results.failed), (1, 1));
    assert_eq!(detail["leaderboard"][0]["alliance"], "red");
    assert_eq!(detail["leaderboard"].as_array().unwrap().len(), 3);
    assert_eq!(detail["failure_counts"]["deadline"], 1);
    assert_eq!(detail["saved_logs"][0], "failed.log");
    assert!(detail["runs"][0]["success"].is_null());
}

#[test]
fn product_is_bounded_before_launch() {
    let mut plan = plan(Path::new("."));
    plan.cfg.seeds = vec![1; MAX_SEEDS];
    assert!(plan.validate().is_ok());
    plan.routes.push(plan.routes[0].clone());
    assert!(plan.validate().is_err());
}

#[test]
fn project_sd_mount_is_restricted_to_synchronous_single_runs() {
    let dir = tempfile::tempdir().unwrap();
    let root = dir.path();
    let mut single = plan(root);
    assert_eq!(single.project_card(root), None);

    single.single_log = Some(root.join("runs/sim-1.log"));
    assert_eq!(single.project_card(root), Some(root));
    assert!(single.validate().is_ok());

    let mut multi = plan(root);
    multi.cfg.seeds = vec![1, 2];
    multi.single_log = Some(root.join("runs/sim-1.log"));
    assert!(multi.validate().is_err());

    let err = single.submit().unwrap_err().to_string();
    assert!(err.contains("isolated storage"), "{err}");
}

#[test]
fn readiness_pairs_share_samples_across_routes_and_candidates() {
    let mut plan = plan(Path::new("."));
    plan.cfg.seeds = vec![17, 18];
    plan.cfg.pose_jitter_m = 0.0127;
    plan.cfg.heading_jitter_rad = 3_f64.to_radians();
    let ordinary = plan.run_inputs(0);
    assert!(ordinary.trial.is_none());
    assert!(ordinary.jitter.is_some());

    plan.uncertainty = Some(crate::UncertaintyConfig::default());
    plan.routes.push(plan.routes[0].clone());
    plan.candidates.push(BTreeMap::new());
    assert_eq!(plan.total(), 16);
    for pair in 0..8 {
        let nominal = plan.run_inputs(pair * 2);
        let varied = plan.run_inputs(pair * 2 + 1);
        assert_eq!(nominal.seed, varied.seed);
        assert_eq!(nominal.selection, varied.selection);
        assert_eq!(nominal.candidate, varied.candidate);
        assert!(nominal.jitter.is_none());
        assert!(!nominal.trial.unwrap().perturbed());
        assert_eq!(nominal.trial.unwrap().pair_id, pair);
        assert_eq!(varied.trial.unwrap().pair_id, pair);
        let reference = plan.run_inputs(if pair < 4 { 1 } else { 9 });
        assert_eq!(varied.jitter, reference.jitter);
        assert_eq!(
            varied.trial.unwrap().condition,
            reference.trial.unwrap().condition
        );
        let (x, y, heading) = varied.jitter.unwrap();
        assert!(x.abs() <= 0.0127 && y.abs() <= 0.0127 && heading.abs() <= 3_f64.to_radians());
    }
    assert_eq!(ordinary.jitter, plan.run_inputs(1).jitter);
    assert_ne!(
        plan.run_inputs(1).trial.unwrap().condition,
        plan.run_inputs(9).trial.unwrap().condition
    );
    plan.cfg.seeds = vec![17; 65];
    assert!(plan.validate().is_err());
}

#[test]
fn retention_counts_only_matching_graded_pairs_in_any_finish_order() {
    let mut plan = plan(Path::new("."));
    plan.cfg.seeds = vec![42; 4];
    plan.uncertainty = Some(Default::default());
    let evaluate = |order: &[usize]| {
        let mut results = results::Results::default();
        let mut run: RolloutOutcome = serde_json::from_value(json!({
            "seed":42,"completed":true,"duration_s":1.,"collision_time_s":0.
        }))
        .unwrap();
        for &index in order {
            run.trial = plan.run_inputs(index).trial;
            run.completed = index != 3;
            run.success = match index {
                3 | 6 => None,
                4 => Some(false),
                _ => Some(true),
            };
            results.record(index, 0, 0, &plan, None, &run);
        }
        let mut detail = json!({});
        results.detail(&mut detail);
        for run in detail["runs"].as_array().unwrap() {
            let index = run["id"].as_u64().unwrap() as usize;
            let expected = plan.run_inputs(index).trial.unwrap();
            assert_eq!(run["trial"]["pair_id"], index / 2);
            assert_eq!(
                run["trial"]["variant"],
                if expected.perturbed() {
                    "perturbed"
                } else {
                    "nominal"
                }
            );
            assert_eq!(
                run["trial"].get("overrides").is_some(),
                expected.perturbed()
            );
            assert_eq!(
                serde_json::from_value::<crate::Trial>(run["trial"].clone()).unwrap(),
                expected
            );
        }
        assert_eq!(
            detail["leaderboard"][0]["readiness"],
            json!(results.readiness)
        );
        results.readiness.unwrap()
    };
    let summary = evaluate(&[3, 6, 0, 5, 2, 4, 1, 7]);
    assert_eq!(summary, evaluate(&[0, 1, 2, 3, 4, 5, 6, 7]));
    assert_eq!(summary.graded_pairs, 3);
    assert_eq!(summary.nominal_pass_rate, Some(2. / 3.));
    assert_eq!(summary.perturbed_pass_rate, Some(2. / 3.));
    assert_eq!(summary.retention_rate, Some(0.5));
    assert_eq!(evaluate(&[4, 5]).retention_rate, None);
    assert_eq!(evaluate(&[6, 7]).nominal_pass_rate, None);
}

#[test]
fn sampled_launch_reproduces_robot_and_world_without_mutating_the_snapshot() {
    use ozton_simulator::{PhysicsWorld, launch::SimLaunchOverrides};
    let project = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let mut spec = SimRobotSpec::discover(&project).unwrap();
    spec.battery.as_mut().unwrap().model.internal_resistance_ohm = 0.093;
    for (motor, seconds) in spec.motors.iter().zip([0.025, 0.062]) {
        spec.components
            .motors
            .entry(motor.id.clone())
            .or_default()
            .velocity_response_s = Some(seconds);
    }
    let config = crate::UncertaintyConfig::default();
    let sample = config.sample(41);
    let simulate = || {
        let mut robot = spec.clone();
        let bytes = serde_json::to_vec(&SimLaunchOverrides {
            physics: spec.physics,
            perturbation: Some(config.sample(41)),
        })
        .unwrap();
        serde_json::from_slice::<SimLaunchOverrides>(&bytes)
            .unwrap()
            .apply(&mut robot);
        assert!(!robot.components.wheels.is_empty());
        assert!(
            robot
                .components
                .wheels
                .values()
                .all(|wheel| wheel.foam_grip_scale == Some(sample.grip_scale))
        );
        assert!(
            robot
                .components
                .imus
                .values()
                .all(|imu| imu.scale_error == Some(sample.imu_scale_error))
        );
        assert_eq!(
            robot
                .battery
                .as_ref()
                .unwrap()
                .model
                .internal_resistance_ohm,
            0.093 * sample.battery_resistance_scale
        );
        let motor = &robot.motors[0];
        let profile = robot.components.motors[&motor.id];
        for (device, baseline) in robot.motors.iter().zip([0.025, 0.062]) {
            assert_eq!(
                robot.components.motors[&device.id].velocity_response_s,
                Some(baseline + sample.velocity_response_delta_s)
            );
        }
        let base = spec
            .components
            .motors
            .get(&motor.id)
            .and_then(|profile| profile.friction_current_a)
            .unwrap_or_else(|| motor.gearset.no_load_current_a());
        assert_eq!(
            profile.friction_current_a,
            Some(base * sample.motor_friction_scale)
        );
        let mut world = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 41).unwrap();
        for motor in &world.robot.motors {
            let drive = &mut world.motors[usize::from(motor.port - 1)];
            drive.mode = ozton_simulator::motor::MotorControlMode::Velocity;
            drive.target_velocity_rpm = 80;
        }
        world.step(0.15, false);
        world.finish_step();
        (bytes, serde_json::to_vec(&world.chassis).unwrap())
    };
    assert_eq!(simulate(), simulate());
    assert!(
        spec.components
            .wheels
            .values()
            .all(|wheel| wheel.foam_grip_scale.is_none())
    );
}

#[test]
fn relative_imu_variation_preserves_polarity_for_slow_sensors() {
    use ozton_simulator::launch::SimLaunchOverrides;
    let project = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let mut spec = SimRobotSpec::discover(&project).unwrap();
    let config = crate::UncertaintyConfig {
        imu_scale_error: [-0.5; 2],
        grip_scale: [0.; 2],
        battery_resistance_scale: [0.; 2],
        motor_friction_scale: [0.; 2],
        ..Default::default()
    };
    config.validate().unwrap();
    let id = spec
        .sensors
        .iter()
        .find(|sensor| sensor.kind == SensorKind::Imu)
        .unwrap()
        .id
        .clone();
    spec.components
        .imus
        .entry(id.clone())
        .or_default()
        .scale_error = Some(-0.875);
    SimLaunchOverrides {
        physics: spec.physics,
        perturbation: Some(config.sample(1)),
    }
    .apply(&mut spec);
    assert_eq!(spec.components.imus[&id].scale_error, Some(-0.9375));
}
