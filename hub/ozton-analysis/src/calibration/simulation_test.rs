use std::path::Path;

use ozton_log::Source;
use ozton_robot::calibration::{Calibration, Electrical, Feedforward, Motor};
use ozton_simulator::{PhysicsWorld, RobotCadBundle};

#[test]
fn project_calibration_reaches_physics_and_rejects_rewired_ports() {
    let mut bundle = RobotCadBundle::load_file(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a/robot.ozton"),
        None,
    )
    .unwrap();
    let base = bundle.compile().unwrap();
    let motor = &base.motors[0];
    let gear = motor.gearset;
    bundle
        .overrides
        .components
        .motors
        .entry(motor.id.clone())
        .or_default()
        .friction_current_a = Some(0.1);
    let mut calibration = Calibration {
        battery_resistance_ohm: Some(0.093),
        ..Calibration::default()
    };
    let wheel = wheel_ids(&base).next().unwrap();
    calibration.wheels.insert(
        wheel.clone(),
        ozton_robot::calibration::WheelFit {
            foam_grip_scale: Some(0.86),
            roller_resistance_coeff: Some(0.081),
            rolling_resistance_coeff: Some(0.042),
        },
    );
    let joint = &base.joints[0];
    calibration
        .joint_damping_nm_s_rad
        .insert(joint.id.clone(), 0.0011);
    calibration.motors.insert(
        motor.port,
        Motor {
            gearset: gear.robot_kind(),
            velocity_response_s: Some(0.042),
            feedforward: None,
            electrical: Some(Electrical {
                emf_v_per_rpm: gear.nominal_emf_v_per_rpm() / 0.93,
                resistance_ohm: gear.armature_resistance_ohm() + 0.2,
            }),
        },
    );
    let dir = tempfile::tempdir().unwrap();
    bundle.calibration = Some(calibration.clone());
    let calibrated = bundle.compile_for_project(dir.path()).unwrap();
    let profile = calibrated.components.motors[&motor.id];
    assert_eq!(profile.velocity_response_s, Some(0.042));
    let installed = calibrated.components.wheels[&wheel];
    assert_eq!(installed.foam_grip_scale, Some(0.86));
    assert_eq!(installed.roller_resistance_coeff, Some(0.081));
    assert_eq!(installed.rolling_resistance_coeff, Some(0.042));
    assert_eq!(calibrated.joints[0].damping, 0.0011);
    assert_eq!(
        calibrated.components.joint_damping_nm_s_rad[&joint.id],
        0.0011
    );
    assert!((profile.series_resistance_ohm - 0.2).abs() < 1e-10);
    assert!((profile.speed_scale - 0.93).abs() < 1e-10);
    assert_eq!(
        calibrated
            .battery
            .as_ref()
            .unwrap()
            .model
            .internal_resistance_ohm,
        0.093
    );
    assert_eq!(profile.friction_current_a, Some(0.1));
    let fit = calibration.motors.get_mut(&motor.port).unwrap();
    fit.feedforward = Some(Feedforward {
        ks_v: 0.5,
        load_v: 0.25,
        kv_v_s_rad: 0.4,
        ka_v_s2_rad: 0.01,
    });
    for electrical in [fit.electrical, None] {
        calibration.motors.get_mut(&motor.port).unwrap().electrical = electrical;
        bundle.calibration = Some(calibration.clone());
        let calibrated = bundle.compile_for_project(dir.path()).unwrap();
        let resistance = electrical.map_or(gear.armature_resistance_ohm(), |e| e.resistance_ohm);
        let loss = calibrated.components.motors[&motor.id]
            .friction_current_a
            .unwrap();
        assert!((loss * resistance - 0.5).abs() < 1e-10);
        assert_eq!(
            bundle.overrides.components.motors[&motor.id].friction_current_a,
            Some(0.1)
        );
    }
    let mut world = PhysicsWorld::new(calibrated, "override_match", (0., -1.2, 0.), 42).unwrap();
    world.step(0.005, true);
    let mut stale = calibration.clone();
    stale.joint_damping_nm_s_rad.insert("missing".into(), 0.001);
    bundle.calibration = Some(stale.clone());
    assert!(bundle.compile_for_project(dir.path()).is_err());
    let mut update = Calibration::default();
    update.motors.insert(
        motor.port,
        Motor {
            velocity_response_s: None,
            ..calibration.motors[&motor.port]
        },
    );
    calibration.merge(&update);
    assert_eq!(
        calibration.motors[&motor.port].velocity_response_s,
        Some(0.042)
    );
    calibration
        .motors
        .insert(21, calibration.motors[&motor.port]);
    bundle.calibration = Some(calibration.clone());
    assert!(bundle.compile_for_project(dir.path()).is_err());
}

fn wheel_ids(spec: &ozton_simulator::SimRobotSpec) -> impl Iterator<Item = String> + '_ {
    spec.bodies
        .iter()
        .flat_map(|body| body.wheel_contacts())
        .map(|(id, ..)| id)
}

fn record_slice(
    spec: &ozton_simulator::SimRobotSpec,
    demand: f64,
    left_scale: f64,
    source: Source,
    path: &Path,
) -> super::Run {
    record_on_field(spec, demand, left_scale, source, path, "empty", [0.; 3])
}

fn record_on_field(
    spec: &ozton_simulator::SimRobotSpec,
    demand: f64,
    left_scale: f64,
    source: Source,
    path: &Path,
    field: &str,
    start: [f64; 3],
) -> super::Run {
    use std::time::Duration;

    use ozton_log::{encode, shaft, PoseMethod, RobotPose, Value};
    use ozton_simulator::MotorControlMode;

    let mut world = PhysicsWorld::new(spec.clone(), field, start.into(), 0).unwrap();
    let mut buffer = Vec::new();
    source.encode(&mut buffer, 0).unwrap();
    let mut file = crate::log::RecordingFile::compact(path, &buffer).unwrap();
    encode(
        &mut buffer,
        "STREAM_CONTEXT",
        None,
        [("field", Value::Text(field))],
    )
    .unwrap();
    file.append(&buffer).unwrap();
    let event = |buffer: &mut Vec<u8>, verb: &str, millis| {
        encode(
            buffer,
            "EVENT",
            Some(Duration::from_millis(millis)),
            [
                ("source", Value::Text("autonomous")),
                ("message", Value::Text(&format!("{verb} route \"Pulse\""))),
            ],
        )
        .unwrap();
    };
    event(&mut buffer, "Starting", 0);
    file.append(&buffer).unwrap();
    RobotPose::new(PoseMethod::Estimated, start)
        .encode(
            &mut buffer,
            Duration::ZERO,
            [("registered", Value::Bool(true))],
        )
        .unwrap();
    file.append(&buffer).unwrap();
    for index in 0..=35 {
        let time = Some(Duration::from_millis(index * 20));
        let mut shafts = Vec::new();
        encode(
            &mut buffer,
            "TRACKING_INPUT",
            time,
            [("imu_rad", Value::Number(world.chassis.heading_rad))],
        )
        .unwrap();
        file.append(&buffer).unwrap();
        for device in &spec.motors {
            let motor = &mut world.motors[usize::from(device.port - 1)];
            let sign = if device.name.contains("Left") {
                left_scale
            } else {
                1.
            };
            let target = if index < 10 {
                (motor.max_rpm() * 0.15 * demand * sign).round() as i32
            } else {
                0
            };
            let voltage = if (10..20).contains(&index) {
                (motor.max_voltage_v() * demand * sign * 1000.).round() as i32
            } else {
                0
            };
            let encoder = world
                .sensors
                .encoders
                .get(&device.port)
                .copied()
                .unwrap_or_default();
            let rpm = motor.encoder_rpm(encoder);
            shaft::Sample {
                port: device.port,
                rotation_sensor: false,
                reversed: motor.reverse,
                position: (motor.encoder_position(encoder) * std::f64::consts::TAU) as f32,
                velocity: (rpm * std::f64::consts::TAU / 60.) as f32,
                voltage: motor.applied_voltage_v as f32,
            }
            .append(&mut shafts);
            if index % 5 == 0 {
                encode(
                    &mut buffer,
                    "MOTOR",
                    time,
                    [
                        ("port", Value::Unsigned(device.port.into())),
                        ("rpm", Value::Number(rpm)),
                        (
                            "position_deg",
                            Value::Number(motor.encoder_position(encoder) * 360.),
                        ),
                        ("measured_v", Value::Number(motor.applied_voltage_v)),
                        (
                            "command_mode",
                            Value::Text(if index < 10 { "velocity" } else { "voltage" }),
                        ),
                        ("brake_mode", Value::Text("sdk_0")),
                        ("request_rpm", Value::Number(target.into())),
                        ("request_v", Value::Number(f64::from(voltage) / 1000.)),
                    ],
                )
                .unwrap();
                file.append(&buffer).unwrap();
            }
            motor.mode = if index < 10 {
                MotorControlMode::Velocity
            } else {
                MotorControlMode::Voltage
            };
            motor.target_voltage_mv = voltage;
            motor.target_velocity_rpm = target;
        }
        encode(
            &mut buffer,
            shaft::KIND,
            time,
            [(shaft::FIELD, Value::Bytes(&shafts))],
        )
        .unwrap();
        file.append(&buffer).unwrap();
        world.step(0.02, false);
    }
    event(&mut buffer, "Completed", 720);
    file.append(&buffer).unwrap();
    file.sync().unwrap();
    super::Run::read(path).unwrap()
}

#[test]
fn replay_uses_the_recorded_layout_and_takeoff_frame() {
    let project = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let spec = ozton_simulator::SimRobotSpec::discover(&project).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let mut data = super::Dataset::default();
    for field in ["override_match", "override_skills"] {
        let path = dir.path().join(format!("{field}.log"));
        let run = record_on_field(
            &spec,
            0.3,
            -0.5,
            Source::PhysicalHardware,
            &path,
            field,
            [1.2, 0., 0.4],
        );
        assert_eq!(run.field_id, Some(field));
        let replay = super::replay::Replay::collect(&[&run], &spec, field);
        assert_eq!(replay.count(), 1);
        let residual = replay.residuals(&spec).unwrap();
        assert!(residual.amax() < 1e-4, "{}", residual.amax());
        if data.runs().is_empty() {
            data.add(run).unwrap();
        } else {
            assert!(data.runs()[0]
                .compatible(&run)
                .unwrap_err()
                .contains("same field"));
        }
    }
}

#[test]
fn replay_recovers_installed_dynamics_on_a_different_command() {
    let bundle = RobotCadBundle::load_file(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a/robot.ozton"),
        None,
    )
    .unwrap();
    let base = bundle.compile().unwrap();
    let mut injected = base.clone();
    for motor in &injected.motors {
        injected
            .components
            .motors
            .entry(motor.id.clone())
            .or_default()
            .velocity_response_s = Some(0.045);
    }
    for joint in &mut injected.joints {
        joint.damping = 0.0016;
    }
    for id in wheel_ids(&base) {
        let wheel = injected.components.wheels.entry(id).or_default();
        wheel.foam_grip_scale = Some(0.8);
        wheel.roller_resistance_coeff = Some(0.0875);
        wheel.rolling_resistance_coeff = Some(0.042);
    }
    let dir = tempfile::tempdir().unwrap();
    let mut dataset = super::Dataset::default();
    let project = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    dataset
        .add(record_slice(
            &base,
            0.95,
            -1.,
            Source::Simulation,
            &dir.path().join("sim.log"),
        ))
        .unwrap();
    for (name, demand, left_scale) in [
        ("train", 0.95, -1.),
        ("straight", 0.7, 1.),
        ("slow", 0.3, 1.),
        ("held-out arc", 0.8, -0.55),
    ] {
        dataset
            .add(record_slice(
                &injected,
                demand,
                left_scale,
                Source::PhysicalHardware,
                &dir.path().join(name),
            ))
            .unwrap();
        if name == "train" {
            let report = dataset
                .solve_project(&project, &Calibration::default())
                .unwrap();
            assert!(report
                .sections
                .iter()
                .flat_map(|(_, lines)| lines)
                .any(|line| line.contains("second physical run")));
            assert!(report.profile.joint_damping_nm_s_rad.is_empty());
        }
    }
    let report = dataset
        .solve_project(&project, &Calibration::default())
        .unwrap();
    let fit = report.profile;
    let mut bundle = bundle;
    bundle.calibration = Some(fit.clone());
    let calibrated = bundle.compile_for_project(dir.path()).unwrap();
    for motor in &calibrated.motors {
        assert!(
            calibrated
                .components
                .motors
                .get(&motor.id)
                .and_then(|profile| profile.velocity_response_s)
                .is_some_and(|seconds| (seconds - 0.045).abs() < 0.01),
            "{:?}",
            report.sections.last()
        );
    }
    for joint in &calibrated.joints {
        assert!(
            (joint.damping - 0.0016).abs() < 0.00035,
            "{:?}",
            report.sections.last()
        );
    }
    for id in wheel_ids(&base) {
        let wheel = calibrated
            .components
            .wheels
            .get(&id)
            .copied()
            .unwrap_or_default();
        for (actual, expected, tolerance) in [
            (wheel.foam_grip_scale, 0.8, 0.1),
            (wheel.roller_resistance_coeff, 0.0875, 0.0105),
            (wheel.rolling_resistance_coeff, 0.042, 0.006),
        ] {
            assert!(
                actual.is_some_and(|value| (value - expected).abs() < tolerance),
                "{id} {actual:?} vs {expected} · {:?}",
                report.sections.last()
            );
        }
    }
}

#[test]
fn replay_requires_complete_requests_and_a_stationary_start() {
    let bundle = RobotCadBundle::load_file(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a/robot.ozton"),
        None,
    )
    .unwrap();
    let spec = bundle.compile().unwrap();
    let dir = tempfile::tempdir().unwrap();
    let mut run = record_slice(
        &spec,
        0.9,
        -1.,
        Source::PhysicalHardware,
        &dir.path().join("gaps.log"),
    );
    let count = |run: &super::Run| super::replay::Replay::collect(&[run], &spec, "empty").count();
    assert_eq!(count(&run), 1);
    let rows = run.rows.clone();
    run.rows
        .retain(|row| row.time.is_some_and(|time| time > 0.05));
    assert_eq!(count(&run), 0);
    run.rows = rows;
    run.rows.retain(|row| {
        row.kind != "MOTOR" || row.num("port") != Some(f64::from(spec.motors[0].port))
    });
    assert_eq!(count(&run), 0);
}

#[test]
fn smart_port_receipts_fit_independent_delays_and_source_loss() {
    use ozton_log::{encode, Packet, Value};
    use ozton_robot::DeviceKind;

    use crate::log::Row;
    let project = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let mut spec = ozton_simulator::SimRobotSpec::discover(&project).unwrap();
    let motor = spec.motors[0].clone();
    let directory = tempfile::tempdir().unwrap();
    let run = |name: &str, demand: f64, first: u32| {
        let mut run = record_slice(
            &spec,
            demand,
            1.,
            Source::PhysicalHardware,
            &directory.path().join(name),
        );
        for (ordinal, sequence) in [0, 1, 3, 4, 5].into_iter().enumerate() {
            let mut buffer = Vec::new();
            let sampled = f64::from(sequence) * 10_000.;
            encode(
                &mut buffer,
                "SMART_PORT",
                None,
                [
                    ("port", Value::Number(motor.port.into())),
                    ("sample_us", Value::Number(sampled)),
                    (
                        "delivery_us",
                        Value::Number(sampled + 3000. + f64::from(sequence % 3) * 1000.),
                    ),
                    (
                        "packet_sequence",
                        Value::Number(f64::from(first + sequence)),
                    ),
                ],
            )
            .unwrap();
            run.rows.push(Row::from_packet(
                &Packet::from_frame(&buffer).unwrap(),
                ordinal,
            ));
        }
        run
    };
    let train = run("train", 0.7, 100);
    let mut held = run("held", 0.8, 200);
    let fit = |held: &super::Run| {
        super::Data {
            sim: vec![],
            train: vec![&train],
            test: vec![held],
        }
        .smart_port(motor.port, DeviceKind::Motor, &mut Vec::new())
    };
    let mut profile = Calibration::default();
    profile.smart_ports.insert(motor.port, fit(&held).unwrap());
    let mut buffer = Vec::new();
    encode(
        &mut buffer,
        "TELEMETRY_GAP",
        None,
        [("dropped", Value::Number(1.))],
    )
    .unwrap();
    held.rows
        .push(Row::from_packet(&Packet::from_frame(&buffer).unwrap(), 0));
    assert!(fit(&held).unwrap().loss_probability.is_none());
    held.rows.retain(|row| row.kind != "SMART_PORT");
    assert!(fit(&held).is_none());
    spec.apply_calibration(&profile).unwrap();
    let link = spec.components.smart_ports[&motor.id];
    assert_eq!((link.latency_ms, link.jitter_ms), (3, 2));
    assert_eq!(link.loss_probability, 0.2);
}
