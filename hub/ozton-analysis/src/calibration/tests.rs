use std::time::Duration;

use ozton_log::{PoseMethod, RobotPose, Source};

use super::{fixtures::fixture, *};
use crate::log::RecordingFile;

#[test]
fn calibration_uses_recorded_samples_when_autonomous_ends_early() {
    let tmp = tempfile::tempdir().unwrap();
    let path = tmp.path().join("partial.log");
    fixture(&path, Source::PhysicalHardware, 0., 0.32, "Straight");
    let (mut session, digest) = Run::recording(&path).unwrap();
    session
        .rows
        .retain(|row| !row.text("message").starts_with("Completed route"));
    let run = Run::from_session(&path, session, digest).unwrap();
    assert_eq!(run.samples("TRACKING_INPUT", None).count(), 100);
    assert!((run.duration - 1.98).abs() < 1e-6);
}

#[test]
fn truncated_tail_and_mixed_revisions_keep_device_samples() {
    use std::io::Write;
    let tmp = tempfile::tempdir().unwrap();
    let mut data = Dataset::default();
    for name in ["first", "second"] {
        let path = tmp.path().join(name);
        fixture(&path, Source::PhysicalHardware, 0., 0.32, "Straight");
        std::fs::OpenOptions::new()
            .append(true)
            .open(&path)
            .unwrap()
            .write_all(name.as_bytes())
            .unwrap();
        let mut run = Run::read(&path).unwrap();
        assert!(run.damaged);
        run.build[1] = name.to_owned();
        assert_eq!(run.samples("TRACKING_INPUT", None).count(), 100);
        data.add(run).unwrap();
    }
    assert!(comparison::session_errors(data.runs()).is_empty());
}

#[test]
fn paired_recordings_fit_and_reject_incompatible_evidence() {
    let tmp = tempfile::tempdir().unwrap();
    let root = tmp.path();
    let mut data = Dataset::default();
    let robot = serde_json::from_str::<Robot>(
        r#"
{
  "name": "Rig",
  "geometry": {
    "left": "6 in",
    "right": "6 in",
    "front": "6 in",
    "rear": "6 in",
    "tracking_origin": [
      "0 m",
      "0 m",
      "0 m"
    ]
  },
  "devices": {
    "lift": {
      "port": 4,
      "kind": "motor",
      "gearset": "green"
    },
    "intake": {
      "port": 5,
      "kind": "motor",
      "gearset": "green"
    },
    "range": {
      "port": 6,
      "kind": "distance",
      "mount": {
        "right": "0 m",
        "forward": "0 m",
        "up": "0 m",
        "yaw": "0 deg"
      }
    },
    "imu": {
      "port": 7,
      "kind": "inertial",
      "mount": {
        "right": "0 m",
        "forward": "0 m",
        "up": "0 m",
        "yaw": "0 deg"
      }
    }
  }
}
"#,
    )
    .unwrap();
    for (name, source, x, width, route) in [
        ("sim", Source::Simulation, 0., 0.3, "Left"),
        ("wrong", Source::PhysicalHardware, 0., 0.32, "Right"),
        ("distant", Source::PhysicalHardware, 0.2, 0.32, "Left"),
        ("real", Source::PhysicalHardware, 0.01, 0.32, "Left"),
        ("holdout", Source::PhysicalHardware, 0.02, 0.32, "Left"),
        ("worse", Source::PhysicalHardware, 0., 0.30, "Left"),
    ] {
        let path = root.join(format!("{name}.log"));
        fixture(&path, source, x, width, route);
        let result = data.add(Run::read(&path).unwrap());
        if name == "wrong" {
            assert!(result.is_err());
            continue;
        }
        result.unwrap();
        if name == "distant" {
            assert!(comparison::session_errors(data.runs()).is_empty());
            data.remove(1);
            continue;
        }
        assert!(data.add(Run::read(&path).unwrap()).is_err());
        let copy = root.join("copy.log");
        std::fs::copy(&path, &copy).unwrap();
        assert!(data.add(Run::read(&copy).unwrap()).is_err());
        let report = data.solve(&robot);
        if name == "sim" {
            assert!(report.is_err());
            continue;
        }
        let profile = report.unwrap().profile;
        if name == "worse" {
            assert_eq!(profile.battery_resistance_ohm, None);
            continue;
        }
        assert!((profile.battery_resistance_ohm.unwrap() - 0.08).abs() < 1e-8);
        assert!((profile.motors[&4].electrical.unwrap().resistance_ohm - 4.).abs() < 1e-8);
        assert!(profile.ranges[&6].sigma_m > 0.001);
        assert!(profile.gyro_sigma_rad_s[&7] > 0.001);
        let ff = profile.motors[&5].feedforward.unwrap();
        assert!((ff.ks_v - 0.32).abs() < 1e-8 && (ff.load_v - 0.12).abs() < 1e-8);
        assert!((ff.kv_v_s_rad - 0.4).abs() < 1e-8 && (ff.ka_v_s2_rad - 0.02).abs() < 1e-8);
        profile.check_hardware(&robot).unwrap();
    }
}

#[test]
fn mixed_recordings_keep_the_operator_field_and_route() {
    use crate::{
        recording::{save_mixed, MixedInput},
        synchronized::ClockMap,
    };
    let directory = tempfile::tempdir().unwrap();
    let source = directory.path().join("robot.log");
    fixture(&source, Source::PhysicalHardware, 0., 0.32, "Left");
    let (session, _) = Run::recording(&source).unwrap();
    let mut input = MixedInput::new("brain", "robot", ClockMap::identity(), &session);
    input
        .info
        .references
        .insert("operator_field".into(), "skills".into());
    let path = directory.path().join("mixed.log");
    save_mixed(&path, &[input]).unwrap();
    let run = Run::read(&path).unwrap();
    assert_eq!(run.field_id, Some("override_skills"));
    assert_eq!(crate::log::recorded_routes(&path).unwrap(), "Left");
    assert_eq!(Run::read(&source).unwrap().field_id, None);
}

#[test]
fn registered_method_receives_route_channels_and_the_shared_holdout() {
    fn measure(context: &FitContext<'_>) -> MethodResult {
        let data = context.data;
        assert_eq!(
            (data.sim.len(), data.train.len(), data.test.len()),
            (1, 1, 1)
        );
        let held = data.test[0];
        assert!(held.path.ends_with("held"));
        let samples = held.samples("DRIVE", None).count();
        MethodResult {
            update: Calibration {
                battery_resistance_ohm: Some(0.123),
                ..Calibration::default()
            },
            sections: vec![("Coverage".into(), vec![samples.to_string()])],
        }
    }

    let directory = tempfile::tempdir().unwrap();
    let mut paths = Vec::new();
    for (name, source, x) in [
        ("sim", Source::Simulation, 0.),
        ("real", Source::PhysicalHardware, 0.01),
        ("held", Source::PhysicalHardware, 0.02),
    ] {
        let path = directory.path().join(name);
        fixture(&path, source, x, 0.32, "Left");
        paths.push(path);
    }
    let project =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    fn check_previous_fit(context: &FitContext<'_>) -> MethodResult {
        assert_eq!(context.current.battery_resistance_ohm, Some(0.123));
        MethodResult::default()
    }

    let current = Calibration {
        battery_resistance_ohm: Some(0.1),
        ..Calibration::default()
    };
    let result =
        fit_sessions_with_methods(&paths, &project, &current, &[measure, check_previous_fit]);
    assert!(result.issues.is_empty(), "{:?}", result.issues);
    assert_eq!(result.routes[&paths[1]], "Left");
    assert_eq!(crate::log::recorded_routes(&paths[1]).unwrap(), "Left");
    let report = result.report.unwrap();
    let proposal = report.proposal(Some(&current)).unwrap();
    assert_eq!(proposal.changes.len(), 1);
    assert_eq!(proposal.changes[0].path, "/battery_resistance_ohm");
    assert_eq!(proposal.changes[0].before, Some(serde_json::json!(0.1)));
    assert_eq!(proposal.changes[0].after, Some(serde_json::json!(0.123)));
    assert!(report
        .sections
        .iter()
        .any(|(title, lines)| title == "Coverage" && lines == &["100"]));
}

#[test]
fn rank_deficient_and_outlier_contaminated_runs() {
    assert!(solve(&[([1., 2.], 4.); 10]).is_none());
    let mut rows: Vec<_> = (1..100)
        .map(|i| ([1., i as f64], 1. + 2. * i as f64))
        .collect();
    rows[30].1 = 1000.;
    let result = solve(&rows).unwrap();
    assert!((result.coefficients[1] - 2.).abs() < 1e-6);
}

#[test]
fn phone_time_offset_and_turns_are_independent_of_imu() {
    let tmp = tempfile::tempdir().unwrap();
    let mut data = Dataset::default();
    for (name, source, width) in [
        ("sim", Source::Simulation, 0.30),
        ("real", Source::PhysicalHardware, 0.32),
    ] {
        let path = tmp.path().join(name);
        fixture(&path, source, 0., width, "Left");
        data.add(Run::read(&path).unwrap()).unwrap();
    }
    let phone = tmp.path().join("phone.log");
    let mut frame = Vec::new();
    Source::ExternalObservation.encode(&mut frame, 0).unwrap();
    let mut file = RecordingFile::compact(&phone, &frame).unwrap();
    for i in 0..160 {
        let angle = (i as f64 - 50.).max(0.) * 0.0396;
        RobotPose::new(PoseMethod::Observed, [0.01 * angle, 0., angle])
            .encode(
                &mut frame,
                Duration::from_millis(1700000000000 + i * 20),
                [],
            )
            .unwrap();
        file.append(&frame).unwrap();
    }
    file.sync().unwrap();
    let robot = Run::recording(&data.runs()[1].path).unwrap().0;
    let observations = Run::recording(&phone).unwrap().0;
    let reference =
        phone::Reference::align(&data.runs()[1], &robot, &observations, &phone).unwrap();
    data.runs[1].references.push(reference);
    let fit = fit_sessions(
        &[phone.clone(), data.runs()[1].path.clone()],
        tmp.path(),
        &Default::default(),
    );
    assert!(fit.report.is_some(), "{:?}", fit.issues);
    let run = &data.runs()[1];
    let camera = run.references.first().unwrap();
    assert!(camera.summary.contains("1.010 s"), "{}", camera.summary);
    assert!(camera.disagreement(&data.runs()[0]).is_some());
    let [right, forward, turn] = run.observed_motion(0.5, 1.).unwrap();
    let heading = 1.98_f64 * 0.51;
    assert!((right - 0.0099 * heading.cos()).abs() < 1e-6);
    assert!((forward + 0.0099 * heading.sin()).abs() < 1e-6);
    assert!((turn - 0.99).abs() < 1e-6);
}

#[test]
fn observed_forward_motion_preserves_independent_travel() {
    let tmp = tempfile::tempdir().unwrap();
    let mut dataset = Dataset::default();
    for (name, source) in [
        ("sim", Source::Simulation),
        ("real", Source::PhysicalHardware),
    ] {
        let path = tmp.path().join(name);
        fixture(&path, source, 0., 0.32, "Straight");
        dataset.add(Run::read(&path).unwrap()).unwrap();
    }
    let phone = tmp.path().join("camera.log");
    let mut frame = Vec::new();
    Source::ExternalObservation.encode(&mut frame, 0).unwrap();
    let mut file = RecordingFile::compact(&phone, &frame).unwrap();
    for i in 0..100 {
        RobotPose::new(PoseMethod::Observed, [0., i as f64 * 0.012 * 0.98, 0.])
            .encode(&mut frame, Duration::from_millis(i * 20), [])
            .unwrap();
        file.append(&frame).unwrap();
    }
    file.sync().unwrap();
    let robot = Run::recording(&dataset.runs()[1].path).unwrap().0;
    let observations = Run::recording(&phone).unwrap().0;
    let reference =
        phone::Reference::align(&dataset.runs()[1], &robot, &observations, &phone).unwrap();
    dataset.runs[1].references.push(reference);
    let [right, forward, turn] = dataset.runs()[1].observed_motion(0., 0.5).unwrap();
    assert!((forward - 0.3 * 0.98).abs() < 1e-8);
    assert_eq!((right, turn), (0., 0.));
}

#[test]
fn independent_observation_sessions_align_without_route_events_or_a_project() {
    let tmp = tempfile::tempdir().unwrap();
    let mut paths = Vec::new();
    for delay in [0, 10, 25] {
        let path = tmp.path().join(format!("camera-{delay}.log"));
        let mut frame = Vec::new();
        Source::ExternalObservation.encode(&mut frame, 0).unwrap();
        let mut file = RecordingFile::compact(&path, &frame).unwrap();
        for index in 0u64..100 + delay {
            let elapsed = index.saturating_sub(delay) as f64;
            RobotPose::new(PoseMethod::Observed, [0., elapsed * 0.01, elapsed * 0.005])
                .encode(&mut frame, Duration::from_millis(index * 20), [])
                .unwrap();
            file.append(&frame).unwrap();
        }
        file.sync().unwrap();
        paths.push(path);
    }
    let fit = fit_sessions(&paths, tmp.path(), &Default::default());
    assert_eq!(fit.sessions, paths);
    let report = fit.report.unwrap();
    assert_eq!(report.sections[0].1.len(), 3, "{:?}", fit.issues);
    assert!(report.sections[0]
        .1
        .iter()
        .any(|line| line.contains("+0.500 s")));
    assert_eq!(report.profile, Default::default());
}

#[test]
fn physical_recordings_generate_one_baseline_and_keep_it_out_of_the_selection() {
    let directory = tempfile::tempdir().unwrap();
    let sim = directory.path().join("generated.log");
    let real = directory.path().join("physical.log");
    let held = directory.path().join("holdout.log");
    fixture(&sim, Source::Simulation, 0., 0.30, "Straight");
    fixture(&real, Source::PhysicalHardware, 0.01, 0.32, "Straight");
    fixture(&held, Source::PhysicalHardware, 0.02, 0.32, "Straight");
    let project =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let paths = [real, held];
    let fit = fit_recordings(&paths, &project, &Calibration::default(), |runs| {
        assert_eq!(runs.len(), 2);
        assert!(runs.iter().all(|run| !run.simulation));
        assert_eq!(runs[0].label, "Straight");
        assert_eq!(runs[0].alliance.as_deref(), Some("blue"));
        assert_eq!(runs[0].side.as_deref(), Some("left"));
        assert_eq!(runs[1].path, paths[1]);
        Ok(sim.clone())
    });
    assert!(fit.issues.is_empty(), "{:?}", fit.issues);
    assert_eq!(fit.baseline, Some(sim));
    assert_eq!(fit.sessions, paths);
    assert!(fit.report.is_some());
}
