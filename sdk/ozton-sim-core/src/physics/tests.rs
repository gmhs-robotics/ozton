//! Unit tests for Rapier 3D drivetrain, articulated joints, pneumatics, sensors,
//! Override SC1-SC8/RSC3 scoring, and deterministic replay.

use crate::{
    field::{
        Alliance, CompetitionField, DynamicPieceState, DynamicToggleState, GamePieceKind,
        MatchMode, PinHalfColor, RobotScorePose, ToggleState,
    },
    fields::override_game::OverrideCompetitionField,
    motor::{MotorBrakeMode, MotorControlMode},
    physics::PhysicsWorld,
    spec::SimRobotSpec,
};

#[test]
fn tank_robot_drives_forward_and_turns_with_rapier3d() {
    let robot = SimRobotSpec::placeholder_tank();
    let mut world = PhysicsWorld::new(robot, "empty", (0.0, 0.0, 0.0), 42).unwrap();

    // Command all 6 drive motors forward at 8V for 0.6s.
    for port in [11usize, 12, 13, 18, 19, 20] {
        let m = &mut world.motors[port - 1];
        m.mode = MotorControlMode::Voltage;
        m.target_voltage_mv = 8000;
    }
    for _ in 0..600 {
        world.step(0.001, false);
    }
    assert!(
        world.chassis.y_m > 0.35,
        "expected forward travel > 0.35 m, got {:.3}",
        world.chassis.y_m
    );
    assert!(
        world.chassis.x_m.abs() < 0.05,
        "expected straight travel, lateral drift = {:.3}",
        world.chassis.x_m
    );

    // Command differential turn (left backward, right forward -> +CCW yaw).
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
        world.chassis.heading_rad > 0.4,
        "expected CCW rotation > 0.4 rad, got {:.3}",
        world.chassis.heading_rad
    );
    // Verify IMU sampled heading tracks true chassis heading.
    let imu = world.sensors.imu.expect("imu present");
    assert!((imu.sampled_heading_rad - world.chassis.heading_rad).abs() < 0.08);
}

#[test]
fn mecanum_robot_strafes_laterally() {
    let robot = SimRobotSpec::placeholder_mecanum();
    let mut world = PhysicsWorld::new(robot, "empty", (0.0, 0.0, 0.0), 99).unwrap();

    // Strafe right: FL+, RL-, FR-, RR+ (ports 11, 12, 19, 20)
    let cmds = [(11usize, 9000), (12, -9000), (19, -9000), (20, 9000)];
    for (p, mv) in cmds {
        let m = &mut world.motors[p - 1];
        m.mode = MotorControlMode::Voltage;
        m.target_voltage_mv = mv;
    }
    for _ in 0..600 {
        world.step(0.001, false);
    }
    assert!(
        world.chassis.x_m.abs() > 0.15,
        "expected lateral mecanum strafe > 0.15 m, got x={:.3}, y={:.3}",
        world.chassis.x_m,
        world.chassis.y_m
    );
}

#[test]
fn lift_motor_and_pneumatic_clamp_actuate_rapier_joints() {
    let robot = SimRobotSpec::placeholder_tank();
    let mut world = PhysicsWorld::new(robot, "empty", (0.0, 0.0, 0.0), 7).unwrap();

    // Drive lift motor (port 4) upward and actuate ADI port 1 pneumatic clamp.
    world.motors[3].mode = MotorControlMode::Voltage;
    world.motors[3].target_voltage_mv = 10_000;
    world.set_adi_value(1, 1);

    let p0 = world.pneumatics.reservoir_pressure_psi;
    for _ in 0..500 {
        world.step(0.001, false);
    }

    let lift = world
        .joints
        .iter()
        .find(|j| j.id == "lift_joint")
        .expect("lift joint");
    let clamp = world
        .joints
        .iter()
        .find(|j| j.id == "clamp_joint")
        .expect("clamp joint");

    assert!(
        lift.position > 0.05,
        "expected lift carriage to rise > 0.05 m, got {:.4}",
        lift.position
    );
    assert!(
        clamp.position > 0.01,
        "expected pneumatic clamp to extend > 0.01 m, got {:.4}",
        clamp.position
    );
    assert!(
        world.pneumatics.reservoir_pressure_psi < p0,
        "expected pneumatic air reservoir pressure drop after stroke"
    );
}

#[test]
fn distance_sensors_raycast_perimeter_walls_in_3d() {
    let robot = SimRobotSpec::placeholder_tank();
    // Place robot 0.8 m south of North wall (y = 1.7832 - 0.8 = 0.9832), facing North (heading = 0).
    // Front distance sensor is mounted at forward = +0.19 m -> expected distance ~ 0.61 m = 610 mm.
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
fn drive_encoder_taring_and_zero_voltage_coast_preserved() {
    let robot = SimRobotSpec::placeholder_tank();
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

    // Zero voltage coast should keep rolling and advance from 0.0 (not snap back to shaft pos!).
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

    // Scenario: place a Red/Yellow pin upright in NorthEast (blue_north quadrant) goal.
    // Bottom half (Red) is inside goal -> hidden; Top half (Yellow) is exposed -> visible!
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

    // With blue_north toggle seated to Blue -> Blue gets 10 pts for visible Yellow half.
    let toggles = vec![DynamicToggleState {
        id: "north".into(),
        quadrant: "blue_north".into(),
        state: ToggleState::Blue,
        angle_rad: 25_f64.to_radians(),
        touched_by_robot: false,
    }];
    // One Red robot ending inside Midfield -> +8 pts for Red.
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

    // Skills RSC3: Red pin half in blue_north does NOT score, but Blue-owned yellow in blue_north DOES score +10 + 8 midfield = 18.
    let spec_skills = field.build_spec(MatchMode::CodingSkills);
    let skills_score = field.evaluate_score(&spec_skills, &[pin], &toggles, &robots, false);
    assert_eq!(skills_score.skills_score, 18);
}

#[test]
fn rapier_simulation_is_bit_deterministic_for_same_seed() {
    let run = || {
        let mut w = PhysicsWorld::new(SimRobotSpec::placeholder_tank(), "override_match", (1.4, 0.1, 1.57), 12345).unwrap();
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
