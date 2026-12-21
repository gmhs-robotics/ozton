use core::f64::consts::{FRAC_PI_2, TAU};
use std::collections::BTreeMap;

use crate::{
    BodySpec, ColliderShape, ColliderSpec, ColliderSurface, ConnectionKind, FootprintSpec,
    JointKind, JointSpec, MechanicalConnectionSpec, MechanicalNode, MotorBrakeMode,
    MotorControlMode, MotorGearset, MotorSpec, PhysicsParams, PhysicsWorld, PneumaticSystemSpec,
    RotationTarget, SensorKind, SensorSpec, ShaftSpec, SimRobotSpec, SpecSource,
    SIM_SPEC_SCHEMA_VERSION,
};

fn workbench_assembly() -> SimRobotSpec {
    SimRobotSpec {
        schema_version: SIM_SPEC_SCHEMA_VERSION,
        name: "Workbench".into(),
        source: SpecSource::Custom,
        footprint: FootprintSpec::default(),
        physics: PhysicsParams::default(),
        bodies: vec![
            BodySpec {
                id: "chassis".into(),
                name: "Base".into(),
                is_chassis: true,
                mass_kg: 5.0,
                com_local_m: [0.0, 0.0, 0.1],
                inertia_diag_kg_m2: [0.2, 0.2, 0.2],
                initial_pos_local_m: [0.0; 3],
                initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                colliders: vec![ColliderSpec {
                    local_pos_m: [0.0, 0.0, 0.1],
                    local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                    shape: ColliderShape::Box { half_extents_m: [0.18, 0.18, 0.10] },
                    friction: 0.5,
                    restitution: 0.1,
                    is_sensor: false,
                    surface: ColliderSurface::Standard,
                }],
                mesh_node: None,
            },
            BodySpec {
                id: "carriage".into(),
                name: "Carriage".into(),
                is_chassis: false,
                mass_kg: 0.75,
                com_local_m: [0.0; 3],
                inertia_diag_kg_m2: [0.008; 3],
                initial_pos_local_m: [0.0, 0.06, 0.14],
                initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                colliders: vec![ColliderSpec {
                    local_pos_m: [0.0; 3],
                    local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                    shape: ColliderShape::Box { half_extents_m: [0.06, 0.04, 0.04] },
                    friction: 0.3,
                    restitution: 0.1,
                    is_sensor: false,
                    surface: ColliderSurface::Standard,
                }],
                mesh_node: None,
            },
            BodySpec {
                id: "arm".into(),
                name: "Arm".into(),
                is_chassis: false,
                mass_kg: 0.45,
                com_local_m: [0.0, 0.05, 0.0],
                inertia_diag_kg_m2: [0.004; 3],
                initial_pos_local_m: [0.0, 0.12, 0.18],
                initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                colliders: vec![ColliderSpec {
                    local_pos_m: [0.0, 0.04, 0.0],
                    local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                    shape: ColliderShape::Box { half_extents_m: [0.05, 0.05, 0.03] },
                    friction: 0.35,
                    restitution: 0.1,
                    is_sensor: false,
                    surface: ColliderSurface::Standard,
                }],
                mesh_node: None,
            },
        ],
        joints: vec![
            JointSpec {
                id: "carriage_joint".into(),
                name: "Carriage Prismatic".into(),
                parent_body: "chassis".into(),
                child_body: "carriage".into(),
                kind: JointKind::Prismatic { axis: [0.0, 0.0, 1.0], limits_m: Some([0.0, 0.43]) },
                parent_anchor_m: [0.0, 0.06, 0.14],
                child_anchor_m: [0.0; 3],
                damping: 6.0,
                stiffness: 0.0,
                home_position: 0.0,
            },
            JointSpec {
                id: "arm_joint".into(),
                name: "Arm Revolute".into(),
                parent_body: "carriage".into(),
                child_body: "arm".into(),
                kind: JointKind::Revolute { axis: [1.0, 0.0, 0.0], limits_rad: Some([0.0, FRAC_PI_2]) },
                parent_anchor_m: [0.0, 0.06, 0.04],
                child_anchor_m: [0.0; 3],
                damping: 0.6,
                stiffness: 0.0,
                home_position: 0.0,
            },
        ],
        shafts: vec![
            ShaftSpec { id: "arm_shaft".into(), name: "Arm Input".into(), inertia_kg_m2: 0.0004, damping_nm_s_per_rad: 0.001, stiction_nm: 0.005 },
            ShaftSpec { id: "winch_shaft".into(), name: "Winch".into(), inertia_kg_m2: 0.0005, damping_nm_s_per_rad: 0.001, stiction_nm: 0.005 },
            ShaftSpec { id: "spindle_shaft".into(), name: "Spindle".into(), inertia_kg_m2: 0.0004, damping_nm_s_per_rad: 0.001, stiction_nm: 0.004 },
        ],
        motors: vec![
            MotorSpec { id: "arm_m".into(), name: "Arm Motor".into(), port: 1, gearset: MotorGearset::Exp, reversed: false, node: MechanicalNode::Shaft { id: "arm_shaft".into() } },
            MotorSpec { id: "winch_m".into(), name: "Winch Motor".into(), port: 3, gearset: MotorGearset::Green, reversed: false, node: MechanicalNode::Shaft { id: "winch_shaft".into() } },
            MotorSpec { id: "spindle_m".into(), name: "Spindle Motor".into(), port: 4, gearset: MotorGearset::Green, reversed: false, node: MechanicalNode::Shaft { id: "spindle_shaft".into() } },
        ],
        connections: vec![
            MechanicalConnectionSpec {
                id: "arm_gear".into(),
                name: "12T->48T Chain".into(),
                node_a: MechanicalNode::Shaft { id: "arm_shaft".into() },
                node_b: MechanicalNode::Joint { id: "arm_joint".into() },
                kind: ConnectionKind::ChainSprocket { teeth_a: 12, teeth_b: 48 },
                efficiency: 0.88,
            },
            MechanicalConnectionSpec {
                id: "winch_cable".into(),
                name: "Winch Cable".into(),
                node_a: MechanicalNode::Shaft { id: "winch_shaft".into() },
                node_b: MechanicalNode::Joint { id: "carriage_joint".into() },
                kind: ConnectionKind::Cable { ratio_b_per_a: 0.10 / TAU, tension_only: false, stiffness: 4000.0, damping: 40.0 },
                efficiency: 0.88,
            },
        ],
        pneumatics: PneumaticSystemSpec::default(),
        sensors: vec![
            SensorSpec {
                id: "arm_enc".into(),
                name: "Arm Encoder".into(),
                port: 2,
                adi_port: None,
                body_id: "carriage".into(),
                mount_m: [0.0; 3],
                mount_rpy_rad: [0.0; 3],
                reversed: false,
                kind: SensorKind::Rotation {
                    target: RotationTarget::Node {
                        node: MechanicalNode::Shaft { id: "arm_shaft".into() },
                        revs_per_unit: 1.0 / TAU,
                    },
                },
            },
            SensorSpec {
                id: "upper_limit".into(),
                name: "Upper Limit".into(),
                port: 0,
                adi_port: Some(2),
                body_id: "carriage".into(),
                mount_m: [0.0; 3],
                mount_rpy_rad: [0.0; 3],
                reversed: false,
                kind: SensorKind::AdiLimit {
                    joint_id: Some("arm_joint".into()),
                    trigger_position: 1.56,
                },
            },
        ],
        device_bindings: Default::default(),
        cad: None,
        brain_screen: None,
        start_poses: BTreeMap::new(),
    }
}

#[test]
fn geared_arm_has_stops_stall_current_and_independent_encoder() {
    let mut world = PhysicsWorld::new(workbench_assembly(), "empty", (0., 0., 0.), 1).unwrap();
    world.step(0.2, true);
    assert!(world.sensors.rotations[&2].position_cdeg.abs() < 30);
    assert_eq!(world.adi[1].value, 0);

    world.motors[0].mode = MotorControlMode::Velocity;
    world.motors[0].target_velocity_rpm = 200;
    world.step(1.0, false);
    let m = &world.motors[0];
    assert!(m.velocity_rpm.abs() < 2., "{m:?}");
    assert!(m.current_limit_flag(), "{m:?}");
    assert_eq!(world.adi[1].value, 1);

    // Taring motor encoder must not alter the independent rotation sensor on the same shaft.
    world.motors[0].set_position_rev(0.);
    world.step(0.05, false);
    assert!(world.motors[0].position_rev.abs() < 0.002);
    assert!((world.sensors.rotations[&2].position_cdeg - 36000).abs() < 60);

    world.motors[0].target_velocity_rpm = -100;
    world.step(0.25, false);
    assert_eq!(world.adi[1].value, 0);
    assert!(world.sensors.rotations[&2].velocity_cdeg_s < 0);
}

#[test]
fn free_shaft_tracks_speed_and_profile_cleanly() {
    let mut world = PhysicsWorld::new(workbench_assembly(), "empty", (0., 0., 0.), 1).unwrap();
    world.motors[3].mode = MotorControlMode::Velocity;
    world.motors[3].target_velocity_rpm = 60;
    world.step(0.6, false);
    for _ in 0..25 {
        world.step(0.001, false);
        let motor = &world.motors[3];
        assert!((motor.velocity_rpm - 60.).abs() < 1.5, "{motor:?}");
        assert!(motor.current_a > 0. && motor.applied_voltage_v > 0.);
    }
    let m = &mut world.motors[3];
    m.mode = MotorControlMode::Profile;
    m.target_position_rev = -0.25;
    m.target_velocity_rpm = 90;
    world.step(1.6, false);
    let m = &mut world.motors[3];
    assert!((m.position_rev + 0.25).abs() < 0.008, "{m:?}");
    m.mode = MotorControlMode::Velocity;
    m.brake_mode = MotorBrakeMode::Hold;
    m.target_velocity_rpm = 0;
    m.hold_position_rev = m.position_rev;
    world.step(0.1, false);
    assert!((world.motors[3].position_rev + 0.25).abs() < 0.008);
}

#[test]
fn cable_prismatic_velocity_loop_is_stable_under_gravity() {
    let mut world = PhysicsWorld::new(workbench_assembly(), "empty", (0., 0., 0.), 1).unwrap();
    world.motors[2].mode = MotorControlMode::Velocity;
    world.motors[2].target_velocity_rpm = 45;
    world.step(0.7, false);
    for _ in 0..30 {
        world.step(0.001, false);
        let m = &world.motors[2];
        assert!((m.velocity_rpm - 45.).abs() < 2.5, "{m:?}");
    }
}
