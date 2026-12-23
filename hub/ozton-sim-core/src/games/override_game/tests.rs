mod delivery;
mod field;
use rapier3d_f64::math::Rotation;

use super::*;
use crate::{ColliderShape, PhysicsWorld, SimRobotSpec, competition, field::judging::Decision};

fn robot() -> SimRobotSpec {
    let mut spec = SimRobotSpec::discover(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a"),
    )
    .unwrap();
    let mut shape = spec
        .bodies
        .iter()
        .flat_map(|b| &b.colliders)
        .next()
        .unwrap()
        .clone();
    shape.local_pos_m = [0., 0., 0.1];
    shape.local_quat_xyzw = Rotation::IDENTITY.to_array();
    shape.shape = ColliderShape::Box {
        half_extents_m: [0.1; 3],
    };
    shape.is_sensor = false;
    shape.surface = Default::default();
    spec.bodies.retain(|b| b.is_chassis);
    spec.bodies[0].colliders = vec![shape];
    spec.bodies[0].initial_pos_local_m = [0.; 3];
    spec.bodies[0].initial_quat_xyzw = Rotation::IDENTITY.to_array();
    spec.joints.clear();
    spec.connections.clear();
    spec.sensors.clear();
    spec.components = Default::default();
    spec.motors.clear();
    spec.brain = Some(Default::default());
    spec
}

#[test]
fn projection_uses_individual_solids_at_any_height() {
    let mut bot = robot();
    let mut arm = bot.bodies[0].colliders[0].clone();
    arm.shape = ColliderShape::Box {
        half_extents_m: [0.01; 3],
    };
    arm.local_pos_m = [-0.9, 0., 1.4];
    bot.bodies[0].colliders.push(arm);
    let mut world = PhysicsWorld::new(bot.clone(), "match", (1., 0., 0.), 1).unwrap();
    world.set_competition(competition::DRIVER, None);
    let sc = world.evaluate_score(false).unwrap();
    assert_eq!(sc.blue_midfield_robots, 1);
    assert_eq!(sc.blue_score, 18);
    for (rule, decision) in [
        ("R3", Decision::Fail),
        ("SG2", Decision::Violation),
        ("SG3", Decision::Violation),
    ] {
        assert!(
            sc.referee
                .findings
                .iter()
                .any(|r| r.rule == rule && r.decision == decision),
            "{rule}"
        );
    }
    bot.bodies[0].colliders[1].local_pos_m[0] = -2.;
    let w = PhysicsWorld::new(bot.clone(), "match", (1., 0., 0.), 1).unwrap();
    assert_eq!(w.evaluate_score(false).unwrap().blue_midfield_robots, 0);
    bot.bodies[0].colliders[1].local_pos_m[0] = -0.9;
    bot.bodies[0].colliders[1].is_sensor = true;
    let w = PhysicsWorld::new(bot, "match", (1., 0., 0.), 1).unwrap();
    assert_eq!(w.evaluate_score(false).unwrap().blue_midfield_robots, 0);
}

#[test]
fn autonomous_contact_transfers_and_latches_bonus_once() {
    let mut w = PhysicsWorld::new(robot(), "match", (-0.9, 0., 0.), 1).unwrap();
    w.set_competition(competition::AUTONOMOUS, None);
    assert_eq!(w.evaluate_score(true).unwrap().blue_auton_bonus, 6);
    w.step(0.005, false);
    w.set_competition(competition::DISABLED, None);
    w.set_competition(competition::DRIVER, None);
    for _ in 0..2 {
        let sc = w.evaluate_score(false).unwrap();
        assert_eq!((sc.red_score, sc.blue_score), (12, 0));
        assert_eq!(
            sc.referee
                .findings
                .iter()
                .filter(|r| r.rule == "SG7")
                .count(),
            1
        );
        let mark = sc
            .referee
            .findings
            .iter()
            .find(|r| r.rule == "SG7")
            .unwrap()
            .mark
            .as_ref()
            .unwrap();
        assert!(mark.point_m[2].abs() < 0.01 && mark.outline.is_empty());
    }
}

#[test]
fn stack_visibility_inversion_and_overcrowding() {
    let spec = OverrideCompetitionField.build_spec(MatchMode::HeadToHead);
    let [x, y] = spec.goals[0].center_m;
    let top = spec.goals[0].top_m;
    let pin = layout::pin(
        0,
        [x, y, top],
        Rotation::IDENTITY,
        layout::PIN_VAR_RED_BLUE,
        None,
    )
    .state(0);
    let mut cup = spec.pieces[0].state(1);
    cup.pos_m = [x, y, top + 0.085];
    let mut pieces = vec![pin, cup];
    let score = |p: &[DynamicPieceState]| {
        OverrideCompetitionField
            .evaluate_score(&spec, p, &[], &[], false)
            .unwrap()
    };
    let sc = score(&pieces);
    assert_eq!((sc.placed_cups, sc.red_score, sc.blue_score), (1, 0, 5));
    pieces[1].quat_xyzw = Rotation::from_rotation_x(std::f64::consts::PI).to_array();
    assert_eq!(score(&pieces).blue_score, 0);
    let mut second = pieces[0].clone();
    second.pos_m[2] += 0.04;
    pieces.push(second);
    assert_eq!(score(&pieces).placed_pins, 0);
    pieces[2].active = false;
    assert_eq!(score(&pieces).placed_pins, 1);
    pieces[0].pos_m[2] = top + 0.0825;
    assert_eq!(score(&pieces[..1]).placed_pins, 0);
    pieces[0].pos_m[2] -= 0.0001;
    assert_eq!(score(&pieces[..1]).placed_pins, 1);
}

#[test]
fn raised_arm_records_only_the_clipped_load_zone_intersection() {
    let mut bot = robot();
    let mut arm = bot.bodies[0].colliders[0].clone();
    arm.local_pos_m = [-0.30, 0., 0.9];
    arm.shape = ColliderShape::Box {
        half_extents_m: [0.04; 3],
    };
    bot.bodies[0].colliders.push(arm);
    let mut w = PhysicsWorld::new(bot, "match", (-1.2, 1.35, 0.), 1).unwrap();
    w.set_competition(competition::DRIVER, None);
    let score = w.evaluate_score(false).unwrap();
    let mark = score
        .referee
        .findings
        .iter()
        .find(|r| r.rule == "SG13")
        .unwrap()
        .mark
        .as_ref()
        .unwrap();
    assert!(mark.outline.len() >= 4 && mark.point_m[2] > 0.8);
    assert!(mark.outline.iter().all(|p| p[0] <= -1.495273 + 1e-8));
    assert!(mark.outline.iter().any(|p| (p[0] + 1.495273).abs() < 1e-8));
    let mut old = serde_json::to_value(&score).unwrap();
    for k in ["referee", "toggle_angles_rad", "toggle_offsets_m"] {
        old.as_object_mut().unwrap().remove(k);
    }
    let old: ScoreBreakdown = serde_json::from_value(old).unwrap();
    assert!(old.toggle_offsets_m.is_empty());
    assert!(old.referee.findings.is_empty() && old.toggle_angles_rad.is_empty());
}

#[test]
fn shared_line_objects_and_midfield_do_not_trigger_an_autonomous_foul() {
    let mut w = PhysicsWorld::new(robot(), "match", (-0.28, 0., 0.), 1).unwrap();
    let line = w
        .pieces
        .iter()
        .filter(|p| {
            let [x, y, _] = p.init_pos_m;
            (x != 0. || y != 0.) && rules::shared([x, y], p.half_len_m.hypot(p.radius_m))
        })
        .count();
    assert_eq!(line, 28);
    w.set_competition(competition::AUTONOMOUS, None);
    w.step(0.005, false);
    assert!(
        !w.evaluate_score(true)
            .unwrap()
            .referee
            .findings
            .iter()
            .any(|r| r.rule.starts_with("SG7"))
    );
}

#[test]
fn inspection_counts_declared_motors_and_flags_unverified_drive_paths() {
    let mut bot = robot();
    for port in 1..=9 {
        bot.motors.push(crate::MotorSpec {
            id: format!("m{port}"),
            name: format!("Motor {port}"),
            port,
            gearset: crate::MotorGearset::Green,
            reversed: false,
            firmware_reversed: false,
            joint_id: None,
        });
    }
    let mut judge = referee::Judge::default();
    inspection::inspect(&mut judge, &bot, &RobotScorePose::default());
    let decision = |rule: &str| {
        judge
            .findings
            .iter()
            .find(|r| r.rule == rule)
            .unwrap()
            .decision
    };
    assert_eq!(decision("R10"), Decision::Fail);
    assert_eq!(decision("R11"), Decision::Review);
}
