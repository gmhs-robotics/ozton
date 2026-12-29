use std::path::Path;

use ozton_robot::calibration::{Calibration, Electrical, Motor};
use ozton_simulator::{PhysicsWorld, RobotCadBundle};

#[test]
fn project_calibration_reaches_physics_and_rejects_rewired_ports() {
    let bundle = RobotCadBundle::load_from_dir(
        &Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad"),
        None,
    )
    .unwrap();
    let base = bundle.compile().unwrap();
    let motor = &base.motors[0];
    let gear = motor.gearset;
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
    let mut world = PhysicsWorld::new(calibrated, "override_match", (0., -1.2, 0.), 42).unwrap();
    world.step(0.005, true);
    calibration
        .motors
        .insert(21, calibration.motors[&motor.port]);
    write(&calibration);
    assert!(bundle.compile_for_project(dir.path()).is_err());
}
