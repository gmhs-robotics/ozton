use std::path::Path;

use ozton_robot::calibration::{Calibration, Electrical, Feedforward, Motor};
use ozton_simulator::{PhysicsWorld, RobotCadBundle};

#[test]
fn project_calibration_reaches_physics_and_rejects_rewired_ports() {
    let mut bundle = RobotCadBundle::load_from_dir(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad"),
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
    calibration.motors.insert(
        motor.port,
        Motor {
            gearset: gear.robot_kind(),
            feedforward: None,
            electrical: Some(Electrical {
                emf_v_per_rpm: gear.nominal_emf_v_per_rpm() / 0.93,
                resistance_ohm: gear.armature_resistance_ohm() + 0.2,
            }),
        },
    );
    let dir = tempfile::tempdir().unwrap();
    let write = |profile: &Calibration| {
        std::fs::write(
            dir.path().join("ozton.json"),
            serde_json::json!({"calibration":profile}).to_string(),
        )
        .unwrap();
    };
    write(&calibration);
    let calibrated = bundle.compile_for_project(dir.path()).unwrap();
    let profile = calibrated.components.motors[&motor.id];
    assert!((profile.series_resistance_ohm - 0.2).abs() < 1e-10);
    assert!((profile.speed_scale * calibrated.physics.motor_speed_scale - 0.93).abs() < 1e-10);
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
        write(&calibration);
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
    calibration
        .motors
        .insert(21, calibration.motors[&motor.port]);
    write(&calibration);
    assert!(bundle.compile_for_project(dir.path()).is_err());
}
