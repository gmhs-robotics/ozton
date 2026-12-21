//! Unit tests verifying emergent 3D multibody physics purely from mechanical components
//! (motors, shafts, gears, sprockets, cables, revolute/prismatic joints, pneumatics, and
//! anisotropic wheel contacts) solved by Rapier 3D.

use core::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, PI, TAU};
use std::collections::BTreeMap;

use crate::{
    add_wheel_assembly,
    field::{
        Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, GamePieceKind,
        MatchMode, PinHalfColor, RobotScorePose, ToggleState,
    },
    fields::override_game::OverrideCompetitionField,
    motor::{MotorBrakeMode, MotorControlMode, MotorGearset},
    physics::PhysicsWorld,
    spec::{
        BodySpec, ColliderShape, ColliderSpec, ColliderSurface, ConnectionKind, FootprintSpec,
        JointKind, JointSpec, MechanicalConnectionSpec, MechanicalNode, MotorSpec, PhysicsParams,
        PneumaticCylinderSpec, PneumaticSystemSpec, RotationTarget, SensorKind, SensorSpec,
        ShaftSpec, SimRobotSpec, SpecSource, WheelSurfaceKind, INCH_M, SIM_SPEC_SCHEMA_VERSION,
    },
};

pub(super) fn six_wheel_component_robot() -> SimRobotSpec {
    let mut bodies = vec![
        BodySpec {
            id: "chassis".into(),
            name: "Chassis".into(),
            is_chassis: true,
            mass_kg: 5.5,
            com_local_m: [0.0, 0.0, 0.12],
            inertia_diag_kg_m2: [0.20, 0.22, 0.32],
            initial_pos_local_m: [0.0, 0.0, 0.0],
            initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            colliders: vec![ColliderSpec {
                local_pos_m: [0.0, 0.0, 0.17],
                local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                shape: ColliderShape::Box {
                    half_extents_m: [0.19, 0.19, 0.13],
                },
                friction: 0.25,
                restitution: 0.12,
                is_sensor: false,
                surface: ColliderSurface::Standard,
            }],
            mesh_node: None,
        },
        BodySpec {
            id: "carriage".into(),
            name: "Carriage".into(),
            is_chassis: false,
            mass_kg: 0.65,
            com_local_m: [0.0, 0.0, 0.0],
            inertia_diag_kg_m2: [0.008, 0.008, 0.008],
            initial_pos_local_m: [0.0, 0.08, 0.14],
            initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            colliders: vec![ColliderSpec {
                local_pos_m: [0.0, 0.0, 0.0],
                local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                shape: ColliderShape::Box {
                    half_extents_m: [0.08, 0.04, 0.04],
                },
                friction: 0.3,
                restitution: 0.1,
                is_sensor: false,
                surface: ColliderSurface::Standard,
            }],
            mesh_node: None,
        },
        BodySpec {
            id: "jaw".into(),
            name: "Jaw".into(),
            is_chassis: false,
            mass_kg: 0.20,
            com_local_m: [0.0, 0.0, 0.0],
            inertia_diag_kg_m2: [0.002, 0.002, 0.002],
            initial_pos_local_m: [0.0, -0.17, 0.10],
            initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            colliders: vec![ColliderSpec {
                local_pos_m: [0.0, 0.0, 0.0],
                local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
                shape: ColliderShape::Box {
                    half_extents_m: [0.05, 0.03, 0.03],
                },
                friction: 0.6,
                restitution: 0.05,
                is_sensor: false,
                surface: ColliderSurface::Standard,
            }],
            mesh_node: None,
        },
    ];
    let mut joints = vec![
        JointSpec {
            id: "slide_joint".into(),
            name: "Prismatic Slide".into(),
            parent_body: "chassis".into(),
            child_body: "carriage".into(),
            kind: JointKind::Prismatic {
                axis: [0.0, 0.0, 1.0],
                limits_m: Some([0.0, 0.45]),
            },
            parent_anchor_m: [0.0, 0.08, 0.14],
            child_anchor_m: [0.0, 0.0, 0.0],
            damping: 5.0,
            stiffness: 0.0,
            home_position: 0.0,
        },
        JointSpec {
            id: "jaw_joint".into(),
            name: "Jaw Slide".into(),
            parent_body: "chassis".into(),
            child_body: "jaw".into(),
            kind: JointKind::Prismatic {
                axis: [0.0, 0.0, -1.0],
                limits_m: Some([0.0, 0.05]),
            },
            parent_anchor_m: [0.0, -0.17, 0.10],
            child_anchor_m: [0.0, 0.0, 0.0],
            damping: 4.0,
            stiffness: 0.0,
            home_position: 0.0,
        },
    ];
    let mut shafts = vec![
        ShaftSpec { id: "bus_l".into(), name: "Bus L".into(), inertia_kg_m2: 0.0022, damping_nm_s_per_rad: 0.001, stiction_nm: 0.015 },
        ShaftSpec { id: "bus_r".into(), name: "Bus R".into(), inertia_kg_m2: 0.0022, damping_nm_s_per_rad: 0.001, stiction_nm: 0.015 },
        ShaftSpec { id: "winch_s".into(), name: "Winch".into(), inertia_kg_m2: 0.0005, damping_nm_s_per_rad: 0.001, stiction_nm: 0.008 },
    ];
    let mut motors = Vec::new();
    let mut connections = Vec::new();

    let r = 2.75 * 0.5 * INCH_M;
    for (id, bus, pos, wkind) in [
        ("fl", "bus_l", [-0.16, 0.13, r], WheelSurfaceKind::Omni),
        ("ml", "bus_l", [-0.16, 0.0, r], WheelSurfaceKind::Traction),
        ("rl", "bus_l", [-0.16, -0.13, r], WheelSurfaceKind::Omni),
        ("fr", "bus_r", [0.16, 0.13, r], WheelSurfaceKind::Omni),
        ("mr", "bus_r", [0.16, 0.0, r], WheelSurfaceKind::Traction),
        ("rr", "bus_r", [0.16, -0.13, r], WheelSurfaceKind::Omni),
    ] {
        let jid = add_wheel_assembly(
            &mut bodies,
            &mut joints,
            id,
            id,
            "chassis",
            pos,
            [-1.0, 0.0, 0.0],
            r,
            0.025,
            0.09,
            ColliderSurface::AnisotropicWheel {
                kind: wkind,
                spin_axis_local: [-1.0, 0.0, 0.0],
                radius_m: r,
                mu_long: None,
                mu_lat: None,
            },
        );
        connections.push(MechanicalConnectionSpec {
            id: format!("c_{id}"),
            name: id.into(),
            node_a: MechanicalNode::Shaft { id: bus.into() },
            node_b: MechanicalNode::Joint { id: jid },
            kind: ConnectionKind::ChainSprocket { teeth_a: 18, teeth_b: 18 },
            efficiency: 0.98,
        });
    }
    for (port, bus, rev) in [
        (11, "bus_l", true),
        (12, "bus_l", true),
        (13, "bus_l", true),
        (18, "bus_r", false),
        (19, "bus_r", false),
        (20, "bus_r", false),
    ] {
        let sid = format!("m_{port}_s");
        shafts.push(ShaftSpec { id: sid.clone(), name: sid.clone(), inertia_kg_m2: 0.0003, damping_nm_s_per_rad: 0.0005, stiction_nm: 0.004 });
        motors.push(MotorSpec { id: format!("m_{port}"), name: format!("M{port}"), port, gearset: MotorGearset::Blue, reversed: rev, node: MechanicalNode::Shaft { id: sid.clone() } });
        connections.push(MechanicalConnectionSpec {
            id: format!("g_{port}"),
            name: format!("G{port}"),
            node_a: MechanicalNode::Shaft { id: sid },
            node_b: MechanicalNode::Shaft { id: bus.into() },
            kind: ConnectionKind::Ratio { ratio_b_per_a: 0.75 },
            efficiency: 0.88,
        });
    }
    motors.push(MotorSpec { id: "winch_m".into(), name: "Winch".into(), port: 4, gearset: MotorGearset::Green, reversed: false, node: MechanicalNode::Shaft { id: "winch_s".into() } });
    connections.push(MechanicalConnectionSpec {
        id: "winch_cable".into(),
        name: "Winch Cable".into(),
        node_a: MechanicalNode::Shaft { id: "winch_s".into() },
        node_b: MechanicalNode::Joint { id: "slide_joint".into() },
        kind: ConnectionKind::Cable { ratio_b_per_a: 0.10 / TAU, tension_only: false, stiffness: 4000.0, damping: 40.0 },
        efficiency: 0.85,
    });

    // Unpowered 2" omni wheel on a revolute joint with a rotation sensor
    let odom_r = 1.0 * INCH_M;
    let odom_jid = add_wheel_assembly(
        &mut bodies,
        &mut joints,
        "odom",
        "Unpowered Omni Wheel",
        "chassis",
        [0.0, 0.0, odom_r],
        [-1.0, 0.0, 0.0],
        odom_r,
        0.014,
        0.04,
        ColliderSurface::AnisotropicWheel {
            kind: WheelSurfaceKind::Omni,
            spin_axis_local: [-1.0, 0.0, 0.0],
            radius_m: odom_r,
            mu_long: Some(0.95),
            mu_lat: Some(0.05),
        },
    );

    SimRobotSpec {
        schema_version: SIM_SPEC_SCHEMA_VERSION,
        name: "Component Tank".into(),
        source: SpecSource::Custom,
        footprint: FootprintSpec::default(),
        physics: PhysicsParams::default(),
        bodies,
        joints,
        shafts,
        motors,
        connections,
        pneumatics: PneumaticSystemSpec {
            tank_volume_l: 0.33,
            initial_pressure_psi: 100.0,
            regulated_pressure_psi: 60.0,
            cylinders: vec![PneumaticCylinderSpec {
                id: "cyl_1".into(),
                name: "Cyl 1".into(),
                adi_port: 1,
                double_acting: true,
                bore_m: 0.010,
                stroke_m: 0.050,
                joint_id: Some("jaw_joint".into()),
                actuation_delay_s: 0.030,
                air_per_stroke_l: 0.018,
            }],
        },
        sensors: vec![
            SensorSpec { id: "imu".into(), name: "IMU".into(), port: 15, adi_port: None, body_id: "chassis".into(), mount_m: [0.0, 0.0, 0.08], mount_rpy_rad: [0.0; 3], reversed: false, kind: SensorKind::Imu },
            SensorSpec { id: "odom_rot".into(), name: "Odom Rot".into(), port: 17, adi_port: None, body_id: "chassis".into(), mount_m: [0.0, 0.0, odom_r], mount_rpy_rad: [0.0; 3], reversed: false, kind: SensorKind::Rotation { target: RotationTarget::Node { node: MechanicalNode::Joint { id: odom_jid }, revs_per_unit: 1.0 / TAU } } },
            SensorSpec { id: "front_range".into(), name: "Front".into(), port: 10, adi_port: None, body_id: "chassis".into(), mount_m: [0.0, 0.19, 0.10], mount_rpy_rad: [0.0; 3], reversed: false, kind: SensorKind::Distance },
        ],
        device_bindings: Default::default(),
        cad: None,
        brain_screen: None,
        start_poses: BTreeMap::new(),
    }
}

fn four_wheel_holonomic_robot(mecanum: bool) -> SimRobotSpec {
    let mut bodies = vec![BodySpec {
        id: "chassis".into(),
        name: "Chassis".into(),
        is_chassis: true,
        mass_kg: 5.5,
        com_local_m: [0.0, 0.0, 0.12],
        inertia_diag_kg_m2: [0.20, 0.22, 0.32],
        initial_pos_local_m: [0.0, 0.0, 0.0],
        initial_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
        colliders: vec![ColliderSpec {
            local_pos_m: [0.0, 0.0, 0.18],
            local_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            shape: ColliderShape::Box { half_extents_m: [0.19, 0.19, 0.12] },
            friction: 0.25,
            restitution: 0.12,
            is_sensor: false,
            surface: ColliderSurface::Standard,
        }],
        mesh_node: None,
    }];
    let mut joints = Vec::new();
    let mut motors = Vec::new();
    let r = 4.0 * 0.5 * INCH_M;

    if mecanum {
        let q = FRAC_PI_4;
        for (id, port, pos, angle, rev) in [
            ("fl", 11, [-0.16, 0.14, r], -q, true),
            ("rl", 12, [-0.16, -0.14, r], q, true),
            ("fr", 19, [0.16, 0.14, r], q, false),
            ("rr", 20, [0.16, -0.14, r], -q, false),
        ] {
            let jid = add_wheel_assembly(
                &mut bodies,
                &mut joints,
                id,
                id,
                "chassis",
                pos,
                [-1.0, 0.0, 0.0],
                r,
                0.038,
                0.14,
                ColliderSurface::AnisotropicWheel {
                    kind: WheelSurfaceKind::Mecanum { roller_angle_rad: angle },
                    spin_axis_local: [-1.0, 0.0, 0.0],
                    radius_m: r,
                    mu_long: None,
                    mu_lat: None,
                },
            );
            motors.push(MotorSpec { id: format!("m_{id}"), name: id.into(), port, gearset: MotorGearset::Green, reversed: rev, node: MechanicalNode::Joint { id: jid } });
        }
    } else {
        // X-drive: 4 omni wheels whose revolute axles are angled 45 degrees on the chassis!
        // Rolling dir d -> spin axis a = Z x d = [-d_y, d_x, 0].
        let s = FRAC_1_SQRT_2;
        for (id, port, pos, axis, rev) in [
            ("fl", 11, [-0.15, 0.15, r], [-s, s, 0.0], false),
            ("fr", 12, [0.15, 0.15, r], [-s, -s, 0.0], false),
            ("rl", 19, [-0.15, -0.15, r], [-s, -s, 0.0], false),
            ("rr", 20, [0.15, -0.15, r], [-s, s, 0.0], false),
        ] {
            let jid = add_wheel_assembly(
                &mut bodies,
                &mut joints,
                id,
                id,
                "chassis",
                pos,
                axis,
                r,
                0.025,
                0.10,
                ColliderSurface::AnisotropicWheel {
                    kind: WheelSurfaceKind::Omni,
                    spin_axis_local: axis,
                    radius_m: r,
                    mu_long: None,
                    mu_lat: None,
                },
            );
            motors.push(MotorSpec { id: format!("m_{id}"), name: id.into(), port, gearset: MotorGearset::Green, reversed: rev, node: MechanicalNode::Joint { id: jid } });
        }
    }

    SimRobotSpec {
        schema_version: SIM_SPEC_SCHEMA_VERSION,
        name: if mecanum { "Mecanum" } else { "X-Drive" }.into(),
        source: SpecSource::Custom,
        footprint: FootprintSpec::default(),
        physics: PhysicsParams::default(),
        bodies,
        joints,
        shafts: Vec::new(),
        motors,
        connections: Vec::new(),
        pneumatics: PneumaticSystemSpec::default(),
        sensors: Vec::new(),
        device_bindings: Default::default(),
        cad: None,
        brain_screen: None,
        start_poses: BTreeMap::new(),
    }
}

#[test]
fn emergent_differential_drive_turn_and_unpowered_tracking_wheel() {
    let robot = six_wheel_component_robot();
    let mut world = PhysicsWorld::new(robot, "empty", (0.0, 0.0, 0.0), 42).unwrap();

    for port in [11usize, 12, 13, 18, 19, 20] {
        let m = &mut world.motors[port - 1];
        m.mode = MotorControlMode::Voltage;
        m.target_voltage_mv = 8000;
    }
    for _ in 0..600 {
        world.step(0.001, false);
    }
    assert!(
        world.chassis.y_m > 0.30,
        "expected emergent forward travel > 0.30 m, got {:.3}",
        world.chassis.y_m
    );
    assert!(
        world.chassis.x_m.abs() < 0.05,
        "expected straight travel, lateral drift = {:.3}",
        world.chassis.x_m
    );

    // Unpowered 2" omni tracking wheel on revolute joint must spin solely from floor contact!
    let odom_cdeg = world.sensors.rotations[&17].position_cdeg as f64;
    let odom_dist = (odom_cdeg / 36000.0) * (PI * 2.0 * INCH_M);
    assert!(
        (odom_dist - world.chassis.y_m).abs() < 0.08,
        "expected passive tracking wheel ({odom_dist:.3} m) to match chassis travel ({:.3} m)",
        world.chassis.y_m
    );

    // Differential turn: left backward, right forward -> +CCW yaw.
    for port in [11usize, 12, 13] {
        world.motors[port - 1].target_voltage_mv = -8000;
    }
    for port in [18usize, 19, 20] {
        world.motors[port - 1].target_voltage_mv = 8000;
    }
    for _ in 0..500 {
        world.step(0.001, false);
    }
    assert!(
        world.chassis.heading_rad > 0.35,
        "expected emergent CCW turn > 0.35 rad, got {:.3}",
        world.chassis.heading_rad
    );
    let imu = world.sensors.imu.expect("imu present");
    assert!((imu.sampled_heading_rad - world.chassis.heading_rad).abs() < 0.08);
}

#[test]
fn emergent_mecanum_and_xdrive_strafing_without_drivetrain_solver() {
    // 1. Mecanum strafe right: FL+, RL-, FR-, RR+ (ports 11, 12, 19, 20)
    let mut mec = PhysicsWorld::new(four_wheel_holonomic_robot(true), "empty", (0.0, 0.0, 0.0), 99).unwrap();
    for (p, mv) in [(11usize, 9000), (12, -9000), (19, -9000), (20, 9000)] {
        mec.motors[p - 1].mode = MotorControlMode::Voltage;
        mec.motors[p - 1].target_voltage_mv = mv;
    }
    for _ in 0..600 {
        mec.step(0.001, false);
    }
    assert!(
        mec.chassis.x_m.abs() > 0.15 && mec.chassis.x_m.abs() > mec.chassis.y_m.abs() * 3.0,
        "expected emergent mecanum strafe, got x={:.3}, y={:.3}",
        mec.chassis.x_m,
        mec.chassis.y_m
    );

    // 2. X-drive strafe right: FL (+s,+s) +, RR (+s,+s) +, FR (-s,+s) -, RL (-s,+s) -
    let mut xd = PhysicsWorld::new(four_wheel_holonomic_robot(false), "empty", (0.0, 0.0, 0.0), 101).unwrap();
    for (p, mv) in [(11usize, 9000), (12, -9000), (19, -9000), (20, 9000)] {
        xd.motors[p - 1].mode = MotorControlMode::Voltage;
        xd.motors[p - 1].target_voltage_mv = mv;
    }
    for _ in 0..600 {
        xd.step(0.001, false);
    }
    assert!(
        xd.chassis.x_m > 0.20 && xd.chassis.y_m.abs() < 0.08,
        "expected emergent X-drive right strafe, got x={:.3}, y={:.3}",
        xd.chassis.x_m,
        xd.chassis.y_m
    );
}

#[test]
fn winch_cable_and_pneumatic_cylinder_actuate_rapier_joints() {
    let robot = six_wheel_component_robot();
    let mut world = PhysicsWorld::new(robot, "empty", (0.0, 0.0, 0.0), 7).unwrap();

    world.motors[3].mode = MotorControlMode::Voltage;
    world.motors[3].target_voltage_mv = 10_000;
    world.set_adi_value(1, 1);

    let p0 = world.pneumatics.reservoir_pressure_psi;
    for _ in 0..500 {
        world.step(0.001, false);
    }

    let slide = world.joints.iter().find(|j| j.id == "slide_joint").unwrap();
    let jaw = world.joints.iter().find(|j| j.id == "jaw_joint").unwrap();
    assert!(slide.position > 0.05, "expected cable slide > 0.05 m, got {:.4}", slide.position);
    assert!(jaw.position > 0.01, "expected pneumatic jaw > 0.01 m, got {:.4}", jaw.position);
    assert!(world.pneumatics.reservoir_pressure_psi < p0);
}

#[test]
fn distance_sensors_raycast_perimeter_walls_in_3d() {
    let robot = six_wheel_component_robot();
    let mut world = PhysicsWorld::new(robot, "empty", (0.0, 0.9832, 0.0), 1).unwrap();
    for _ in 0..80 {
        world.step(0.001, false);
    }
    let front = world.sensors.distances.get(&10).expect("front distance");
    assert_eq!(front.status, 0x86);
    assert!(
        (front.distance_mm as i32 - 610).abs() < 35,
        "expected ~610 mm to North wall, got {} mm",
        front.distance_mm
    );
}

#[test]
fn encoder_taring_and_zero_voltage_coast_preserved() {
    let robot = six_wheel_component_robot();
    let mut world = PhysicsWorld::new(robot, "empty", (0.0, 0.0, 0.0), 11).unwrap();

    for port in [11usize, 12, 13, 18, 19, 20] {
        world.motors[port - 1].mode = MotorControlMode::Voltage;
        world.motors[port - 1].target_voltage_mv = 9000;
        world.motors[port - 1].brake_mode = MotorBrakeMode::Coast;
    }
    for _ in 0..300 {
        world.step(0.001, false);
    }
    let pos_before_tare = world.motors[10].position_rev;
    assert!(pos_before_tare > 0.1);
    world.motors[10].set_position_rev(0.0);

    for port in [11usize, 12, 13, 18, 19, 20] {
        world.motors[port - 1].target_voltage_mv = 0;
    }
    for _ in 0..100 {
        world.step(0.001, false);
    }
    assert!(world.motors[10].position_rev > 0.01);
    assert!(world.motors[10].position_rev < pos_before_tare);
    assert_eq!(world.motors[10].current_a, 0.0);
}

#[test]
fn override_scoring_sc2_sc3_sc4_sc5_sc6_and_skills_rsc3() {
    let field = OverrideCompetitionField;
    let spec_match = field.build_spec(MatchMode::HeadToHead);
    assert_eq!(spec_match.goals.len(), 9);
    assert_eq!(spec_match.toggles.len(), 4);
    assert!(spec_match.pieces.len() >= 70);

    let ne_goal = spec_match.goals.iter().find(|g| g.id == "north_east").unwrap();
    let pin = DynamicPieceState {
        id: 0,
        kind: GamePieceKind::Pin,
        variant: 2,
        active: true,
        static_body: false,
        moved: true,
        pos_m: [ne_goal.center_m[0], ne_goal.center_m[1], ne_goal.top_m],
        quat_xyzw: [0.0, 0.0, 0.0, 1.0],
        vel_mps: [0.0; 3],
        angvel_radps: [0.0; 3],
        radius_m: 0.020,
        half_len_m: 0.0825,
        pin_halves: Some([PinHalfColor::Red, PinHalfColor::Yellow]),
        cup_top_opaque: false,
        nested_in: None,
        captured_by: None,
        init_pos_m: [0.0; 3],
    };
    let toggles = vec![DynamicToggleState {
        id: "north".into(),
        quadrant: "blue_north".into(),
        state: ToggleState::Blue,
        angle_rad: 25_f64.to_radians(),
        touched_by_robot: false,
    }];
    let robots = vec![RobotScorePose {
        alliance: Alliance::Red,
        x_m: 0.0,
        y_m: 0.0,
        heading_rad: 0.0,
        footprint_half_extents_m: [0.19, 0.19],
        touching_perimeter: false,
    }];
    let score = field.evaluate_score(&spec_match, &[pin.clone()], &toggles, &robots, false);
    assert_eq!(score.placed_pins, 1);
    assert_eq!(score.blue_yellow_halves, 1);
    assert_eq!(score.blue_score, 10);
    assert_eq!(score.red_midfield_robots, 1);
    assert_eq!(score.red_score, 8);

    let spec_skills = field.build_spec(MatchMode::CodingSkills);
    let skills_score = field.evaluate_score(&spec_skills, &[pin], &toggles, &robots, false);
    assert_eq!(skills_score.skills_score, 18);
}

#[test]
fn rapier_simulation_is_bit_deterministic_for_same_seed() {
    let run = || {
        let mut w = PhysicsWorld::new(six_wheel_component_robot(), "override_match", (1.4, 0.1, FRAC_PI_2), 12345).unwrap();
        for p in [11usize, 12, 13, 18, 19, 20] {
            w.motors[p - 1].mode = MotorControlMode::Voltage;
            w.motors[p - 1].target_voltage_mv = 6500;
        }
        for _ in 0..250 {
            w.step(0.001, false);
        }
        (w.chassis.x_m, w.chassis.y_m, w.chassis.heading_rad)
    };
    assert_eq!(run(), run());
}

mod actuators;
