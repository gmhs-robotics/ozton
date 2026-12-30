use std::time::Duration;

use ozton_log::{PoseMethod, RobotPose, Source};

use super::{fixtures::fixture, *};
use crate::log::RecordingFile;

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
        if matches!(name, "wrong" | "distant") {
            assert!(result.is_err());
            continue;
        }
        result.unwrap();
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
            assert_eq!(profile.track_width_m, None);
            continue;
        }
        assert!((profile.track_width_m.unwrap() - 0.32).abs() < 1e-8);
        assert!((profile.wheel_lever_m[&0] + 0.032).abs() < 1e-8);
        assert!((profile.battery_resistance_ohm.unwrap() - 0.08).abs() < 1e-8);
        assert!((profile.motors[&4].electrical.unwrap().resistance_ohm - 4.).abs() < 1e-8);
        assert!(profile.ranges[&6].sigma_m > 0.001);
        assert!(profile.gyro_sigma_rad_s[&7] > 0.001);
        let ff = profile.motors[&5].feedforward.unwrap();
        assert!((ff.ks_v - 0.32).abs() < 1e-8 && (ff.load_v - 0.12).abs() < 1e-8);
        assert!((ff.kv_v_s_rad - 0.4).abs() < 1e-8 && (ff.ka_v_s2_rad - 0.02).abs() < 1e-8);
        let mut project = crate::project::Project::new("Rig".into());
        project.calibration = Some(profile.clone());
        let path = root.join("ozton.json");
        std::fs::write(
            &path,
            crate::project::metadata_value(&project, &path)
                .unwrap()
                .to_string(),
        )
        .unwrap();
        assert_eq!(Calibration::read(root).unwrap().unwrap().motors.len(), 2);
    }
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
        RobotPose::new(PoseMethod::Observed, [0., 0., angle])
            .encode(
                &mut frame,
                Duration::from_millis(1700000000000 + i * 20),
                [],
            )
            .unwrap();
        file.append(&frame).unwrap();
    }
    file.sync().unwrap();
    assert!(data.attach_camera(0, &phone, None).is_err());
    assert!(data
        .attach_camera(1, &tmp.path().join("sim"), None)
        .is_err());
    data.import(&phone).unwrap();
    assert_eq!(data.pending_cameras(), std::slice::from_ref(&phone));
    data.attach_camera(1, &phone, None).unwrap();
    assert!(data.pending_cameras().is_empty());
    let run = &data.runs()[1];
    let camera = run.camera.as_ref().unwrap();
    assert!(camera.summary.contains("1.010 s"), "{}", camera.summary);
    assert!(camera.disagreement(&data.runs()[0]).is_some());
    let width = solve(&tracking::Tracking::collect(&[run], None).turns)
        .unwrap()
        .coefficients[0];
    assert!((width - 0.32 / 0.99).abs() < 1e-6);
    data.detach_camera(1);
    assert!(data.runs()[1].camera_path().is_none());
}

#[test]
fn observed_forward_motion_identifies_absolute_diameter() {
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
    dataset.attach_camera(1, &phone, None).unwrap();
    let data = Data {
        sim: vec![&dataset.runs()[0]],
        train: vec![&dataset.runs()[1]],
        test: vec![],
    };
    let diameter = data.fit_diameter(&mut vec![]).unwrap();
    assert!((diameter - 0.0686).abs() < 1e-8);
}
