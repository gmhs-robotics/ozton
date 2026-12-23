//! Physics unit tests: explicit gear relations, omniwheel roller lateral glide, traction vs.
//! omni friction, real V5 battery discharge/brownout, shared motor+rotation shaft, and origin frames.

mod cables;

use core::f64::consts::TAU;
use std::collections::BTreeMap;

use super::PhysicsWorld;
use crate::{
    BatteryDeviceSpec, BatteryModelSpec, BodySpec, BrainDeviceSpec, ColliderShape, ColliderSpec,
    ColliderSurface, ConnectionKind, DrivetrainOrigin, FootprintSpec, JointKind, JointSpec,
    MechanicalConnectionSpec, MotorBrakeMode, MotorControlMode, MotorGearset, MotorSpec,
    PhysicsParams, SIM_SPEC_SCHEMA_VERSION, SensorKind, SensorSpec, SimRobotSpec, SpecSource,
    WheelSurfaceKind, add_wheel_assembly,
};

#[test]
fn robot_bindings_use_distinct_handles_in_one_scene() {
    use super::{robot::RobotPhysics, world::PhysicsScene};
    use crate::field::FieldRegistry;

    let (_, field) = FieldRegistry::resolve("empty").unwrap();
    let mut scene = PhysicsScene::new(&field, None);
    let spec = build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());
    let field_colliders = scene.sim.colliders.len();
    let first = RobotPhysics::insert(&mut scene.sim, &spec, (-1.0, 0.0, 0.0));
    let robot_colliders = scene.sim.colliders.len() - field_colliders;
    let second = RobotPhysics::insert(&mut scene.sim, &spec, (1.0, 0.0, 0.0));

    assert_eq!(
        scene.sim.colliders.len(),
        field_colliders + 2 * robot_colliders
    );
    assert!(
        first
            .links
            .values()
            .all(|handle| !second.links.values().any(|other| other == handle))
    );
    assert_eq!(scene.sim.bodies[first.chassis].translation().x, -1.0);
    assert_eq!(scene.sim.bodies[second.chassis].translation().x, 1.0);
}

fn build_geared_drivetrain(
    wheel_kind: WheelSurfaceKind,
    battery_model: BatteryModelSpec,
) -> SimRobotSpec {
    let r = 1.375 * crate::spec::INCH_M; // 2.75" wheel
    let mut bodies = vec![BodySpec {
        id: "chassis".into(),
        name: "Chassis".into(),
        is_chassis: true,
        mass_kg: 2.2,
        com_local_m: [0.0, 0.0, 0.05],
        inertia_diag_kg_m2: [0.03, 0.05, 0.07],
        initial_pos_local_m: [0.0; 3],
        initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
        colliders: vec![ColliderSpec {
            local_pos_m: [0.0, 0.0, 0.06],
            local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            shape: ColliderShape::Box {
                half_extents_m: [0.14, 0.16, 0.03],
            },
            material: None,
            restitution: 0.1,
            is_sensor: false,
            surface: ColliderSurface::Standard,
            occurrence: Vec::new(),
            optically_clear: false,
        }],
        mesh_node: None,
    }];
    let mut joints = Vec::new();
    let mut connections = Vec::new();
    let mut motors = Vec::new();

    for (side, x, port) in [("left", -0.164, 1u8), ("right", 0.164, 2u8)] {
        // Explicit motor pinion body + revolute joint (does not touch floor)
        let pinion_body = format!("{side}_pinion");
        let pinion_joint = format!("{side}_motor_rev");
        bodies.push(BodySpec {
            id: pinion_body.clone(),
            name: format!("{side} pinion"),
            is_chassis: false,
            mass_kg: 0.05,
            com_local_m: [0.0; 3],
            inertia_diag_kg_m2: [0.0004; 3],
            initial_pos_local_m: [x, 0.0, 0.06],
            initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            colliders: Vec::new(),
            mesh_node: None,
        });
        joints.push(JointSpec {
            id: pinion_joint.clone(),
            name: format!("{side} motor rev"),
            onshape_feature_id: None,
            parent_body: "chassis".into(),
            child_body: pinion_body,
            kind: JointKind::Revolute {
                axis: [-1.0, 0.0, 0.0],
                limits_rad: None,
            },
            parent_anchor_m: [x, 0.0, 0.06],
            child_anchor_m: [0.0; 3],
            damping: 0.0005,
            stiffness: 0.0,
            home_position: 0.0,
        });
        motors.push(MotorSpec {
            id: format!("{side}_motor"),
            name: format!("{side} motor"),
            port,
            gearset: MotorGearset::Blue,
            reversed: false,
            firmware_reversed: false,
            joint_id: Some(pinion_joint.clone()),
        });

        for (tag, y) in [("front", 0.13), ("rear", -0.12)] {
            let wj = add_wheel_assembly(
                &mut bodies,
                &mut joints,
                &format!("{side}_{tag}"),
                &format!("{side} {tag} wheel"),
                "chassis",
                [x, y, r],
                [-1.0, 0.0, 0.0],
                r,
                0.023,
                0.09,
                ColliderSurface::AnisotropicWheel {
                    kind: wheel_kind,
                    spin_axis_local: [-1.0, 0.0, 0.0],
                    radius_m: r,
                },
            );
            // Explicit Onshape GEAR relation: 36T pinion -> 48T wheel (ratio 0.75, reverse_direction = false -> opposite)
            connections.push(MechanicalConnectionSpec {
                id: format!("gear_{side}_{tag}"),
                name: format!("{side} {tag} 36:48"),
                onshape_feature_id: None,
                joint_a: pinion_joint.clone(),
                joint_b: wj,
                kind: ConnectionKind::GearRelation {
                    ratio_b_per_a: 0.75,
                    reverse_direction: false,
                },
                efficiency: 0.92,
            });
        }
    }

    SimRobotSpec {
        components: Default::default(),
        schema_version: SIM_SPEC_SCHEMA_VERSION,
        name: "Geared Omni Test Bot".into(),
        source: SpecSource::Custom,
        drivetrain_origin: DrivetrainOrigin::default(),
        footprint: FootprintSpec::default(),
        physics: PhysicsParams {
            mass_kg: 2.66,
            com_offset_m: [0.0, 0.0, 0.045],
            inertia_diag_kg_m2: [0.03, 0.05, 0.07],
            ..PhysicsParams::default()
        },
        brain: Some(BrainDeviceSpec::default()),
        battery: Some(BatteryDeviceSpec {
            model: battery_model,
            ..Default::default()
        }),
        bodies,
        joints,
        motors,
        connections,
        sensors: vec![
            SensorSpec {
                id: "imu".into(),
                name: "IMU".into(),
                port: 10,
                body_id: "chassis".into(),
                mount_m: [0.0, 0.0, 0.05],
                mount_rpy_rad: [0.0; 3],
                reversed: false,
                kind: SensorKind::Imu,
            },
            // Rotation sensor sharing the EXACT same revolute joint as the left motor!
            SensorSpec {
                id: "left_rot".into(),
                name: "Left Shaft Rotation".into(),
                port: 11,
                body_id: "chassis".into(),
                mount_m: [-0.164, 0.0, 0.06],
                mount_rpy_rad: [0.0; 3],
                reversed: false,
                kind: SensorKind::Rotation {
                    joint_id: "left_motor_rev".into(),
                    revs_per_rad: 1.0 / TAU,
                },
            },
        ],
        cad: None,
        start_poses: BTreeMap::new(),
    }
}

#[test]
fn requires_brain_and_battery_to_validate() {
    let mut spec = build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());
    assert!(spec.validate().is_ok());

    spec.brain = None;
    assert!(
        spec.validate().is_err(),
        "missing Brain must fail validation"
    );

    spec.brain = Some(BrainDeviceSpec::default());
    spec.battery = None;
    assert!(
        spec.validate().is_err(),
        "missing Battery must fail validation"
    );
}

#[test]
fn motor_drives_explicit_gear_relations_wheels_and_shared_rotation_sensor() {
    check_drivetrain(super::PhysicsBackend::Cpu);
}

#[cfg(feature = "gpu")]
#[test]
#[ignore = "requires a hardware compute adapter"]
fn gpu_drivetrain() {
    check_drivetrain(super::PhysicsBackend::Gpu);
}

fn check_drivetrain(backend: super::PhysicsBackend) {
    let spec = build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());
    let mut world = PhysicsWorld::new(spec, "empty", (0.0, 0.0, 0.0), 7)
        .unwrap()
        .with_backend(backend)
        .unwrap();

    for _ in 0..80 {
        world.step(0.001, true);
    }
    // Pinion -> wheel has `reverse_direction = false` (external gear flips sign), so -9V on motor
    // spins wheels positively around `-X`, rolling the robot FORWARD (+Y)!
    for port in [0usize, 1] {
        world.motors[port].mode = MotorControlMode::Voltage;
        world.motors[port].target_voltage_mv = -9000;
    }
    for _ in 0..700 {
        world.step(0.001, false);
    }

    assert!(
        world.chassis.y_m > 0.35,
        "robot must propel forward via explicit gear relations and wheel friction, y={:.4}",
        world.chassis.y_m
    );
    assert!(
        world.chassis.x_m.abs() < 0.04,
        "symmetric straight drive should stay centered, x={:.4}",
        world.chassis.x_m
    );

    // Verify motor shaft & coupled wheel maintain exact -0.75 gear relation ratio!
    let pinion = world
        .joints
        .iter()
        .find(|j| j.id == "left_motor_rev")
        .unwrap();
    let wheel = world
        .joints
        .iter()
        .find(|j| j.id == "left_front_joint")
        .unwrap();
    assert!(pinion.position < -5.0, "pinion must rotate");
    let ratio = wheel.position / pinion.position;
    assert!(
        (ratio - (-0.75)).abs() < 0.06,
        "expected wheel/pinion ratio -0.75, got {ratio:.4}"
    );

    // Let the drivetrain brake to a stop so the 100 Hz rotation sensor latches a settled reading.
    for port in [0usize, 1] {
        world.motors[port].mode = MotorControlMode::Off;
        world.motors[port].brake_mode = MotorBrakeMode::Brake;
    }
    for _ in 0..700 {
        world.step(0.001, false);
    }
    let pinion = world
        .joints
        .iter()
        .find(|j| j.id == "left_motor_rev")
        .unwrap();
    let rot = world.sensors.rotations.get(&11).unwrap();
    let expected_cdeg = (pinion.position / TAU) * 36_000.0;
    assert!(
        (f64::from(rot.position_cdeg) - expected_cdeg).abs() < 20.0,
        "rotation sensor on shared motor shaft should track angle precisely: got {} vs expected {expected_cdeg:.1}",
        rot.position_cdeg
    );
}

#[test]
fn omniwheel_rollers_glide_laterally_much_easier_than_traction_wheels() {
    let omni_spec = build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());
    let traction_spec =
        build_geared_drivetrain(WheelSurfaceKind::Traction, BatteryModelSpec::default());

    let mut omni = PhysicsWorld::new(omni_spec, "empty", (0.0, 0.0, 0.0), 1).unwrap();
    let mut traction = PhysicsWorld::new(traction_spec, "empty", (0.0, 0.0, 0.0), 1).unwrap();

    for _ in 0..80 {
        omni.step(0.001, true);
        traction.step(0.001, true);
    }
    // Hold wheel brakes so wheels cannot roll forward/back; push sideways (+X) with 8 N for 0.4 s!
    for w in [&mut omni, &mut traction] {
        for p in [0usize, 1] {
            w.motors[p].brake_mode = MotorBrakeMode::Hold;
        }
    }
    for _ in 0..400 {
        omni.apply_chassis_impulse_world([8.0 * 0.001, 0.0, 0.0]);
        traction.apply_chassis_impulse_world([8.0 * 0.001, 0.0, 0.0]);
        omni.step(0.001, false);
        traction.step(0.001, false);
    }

    assert!(
        omni.chassis.x_m > 0.15,
        "omniwheels must glide smoothly under lateral push, x={:.4}",
        omni.chassis.x_m
    );
    assert!(
        omni.chassis.x_m > traction.chassis.x_m * 5.0,
        "omni lateral glide ({:.4} m) must be far greater than traction ({:.4} m)",
        omni.chassis.x_m,
        traction.chassis.x_m
    );
}

#[test]
fn dead_battery_cuts_motor_power_and_stops_propulsion() {
    let tiny_battery = BatteryModelSpec {
        capacity_wh: 0.002,
        initial_soc: 0.15,
        ..BatteryModelSpec::default()
    };
    let spec = build_geared_drivetrain(WheelSurfaceKind::Omni, tiny_battery);
    let mut world = PhysicsWorld::new(spec, "empty", (0.0, 0.0, 0.0), 2).unwrap();

    for port in [0usize, 1] {
        world.motors[port].mode = MotorControlMode::Voltage;
        world.motors[port].target_voltage_mv = -12000;
    }
    for _ in 0..1500 {
        world.step(0.001, false);
        if world.battery.is_dead {
            break;
        }
    }
    assert!(
        world.battery.is_dead,
        "low-capacity battery should deplete under motor load"
    );
    assert_eq!(world.battery.terminal_v, 0.0);

    // Step further after battery death: motors must produce zero torque and robot must coast to stop.
    for port in [0usize, 1] {
        world.motors[port].mode = MotorControlMode::Voltage;
        world.motors[port].target_voltage_mv = -12000;
    }
    for _ in 0..600 {
        world.step(0.001, false);
    }
    assert!(
        world.motors[0].torque_nm.abs() < 1e-9 && world.motors[1].torque_nm.abs() < 1e-9,
        "dead battery must deliver zero motor torque"
    );
}

#[test]
fn drivetrain_origin_roundtrips_relative_to_onshape_origin() {
    let origin = DrivetrainOrigin {
        position_in_onshape_m: [0.02, -0.05, 0.0005],
        yaw_in_onshape_rad: core::f64::consts::FRAC_PI_2,
        manual_override: true,
    };
    let p_onshape = [0.164, 0.133, 0.035];
    let p_drive = origin.point_to_drivetrain(p_onshape);
    let p_back = origin.point_to_onshape(p_drive);
    for k in 0..3 {
        assert!((p_back[k] - p_onshape[k]).abs() < 1e-12);
    }
}

mod tracking;

#[test]
fn battery_recharge_recovers_dead_battery_and_repowers_brain() {
    let tiny = BatteryModelSpec {
        capacity_wh: 0.002,
        initial_soc: 0.10,
        ..BatteryModelSpec::default()
    };
    let spec = build_geared_drivetrain(WheelSurfaceKind::Omni, tiny);
    let mut world = PhysicsWorld::new(spec, "empty", (0.0, 0.0, 0.0), 3).unwrap();
    for port in [0usize, 1] {
        world.motors[port].mode = MotorControlMode::Voltage;
        world.motors[port].target_voltage_mv = -12_000;
    }
    for _ in 0..1500 {
        world.step(0.001, false);
        if world.battery.is_dead {
            break;
        }
    }
    assert!(world.battery.is_dead);
    assert!(!world.brain.is_powered);

    world.recharge_battery();
    assert!(!world.battery.is_dead);
    assert!(world.brain.is_powered);
    assert!((world.battery.capacity_pct() - 100.0).abs() < 1e-6);
    assert!(world.battery.terminal_v > 12.5);
}
mod components;
mod rollers;
