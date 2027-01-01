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

#[test]
fn smart_port_receipts_fit_independent_delays_and_source_loss() {
    use ozton_log::{Packet, Value, encode};
    use ozton_robot::DeviceKind;

    use crate::log::Row;
    let project = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let mut spec = ozton_simulator::SimRobotSpec::discover(&project).unwrap();
    let motor = spec.motors[0].clone();
    let directory = tempfile::tempdir().unwrap();
    let run = |name: &str, first: u32| {
        let path = directory.path().join(name);
        super::fixtures::fixture(&path, Source::PhysicalHardware, 0., 0.3, "Straight");
        let mut run = super::Run::read(&path).unwrap();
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
    let train = run("train", 100);
    let mut held = run("held", 200);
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
