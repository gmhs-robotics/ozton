use std::f64::consts::TAU;

use super::{JointPreview, drivetrain};
use crate::components::mechanical::cable::{Cable, Tie, Winding};

fn drive(preview: &mut JointPreview, angle: f64) {
    for _ in 0..2000 {
        if preview.advance(angle, 2. * TAU).unwrap() {
            assert!((preview.angle() - angle).abs() < 0.001);
            return;
        }
    }
    panic!("stopped at {} before reaching {angle}", preview.angle());
}

#[test]
fn capture_preserves_whole_turns_and_can_drive_back_to_cad() {
    let mut robot = drivetrain();
    let id = robot.joints[0].id.clone();
    let mut preview = JointPreview::new(robot.clone(), &id).unwrap();
    let target = -1.25 * TAU;
    drive(&mut preview, target);
    robot.components = preview.capture().unwrap();
    assert!((robot.components.start_joints_rad[&id] - target).abs() < 0.001);
    robot.validate().unwrap();
    let mut reopened = JointPreview::new(robot, &id).unwrap();
    assert!((reopened.angle() - target).abs() < 0.001);
    drive(&mut reopened, 0.);
}

#[test]
fn reject_invalid_drive_inputs_without_advancing_time() {
    let robot = drivetrain();
    let id = robot.joints[0].id.clone();
    assert!(JointPreview::new(robot.clone(), "unknown").is_err());
    let mut preview = JointPreview::new(robot, &id).unwrap();
    for (target, speed) in [(f64::NAN, 1.), (1., 0.), (1., f64::INFINITY)] {
        assert!(preview.advance(target, speed).is_err());
    }
    assert_eq!(preview.world().sim_time_s, 0.);
}

#[test]
fn a_limited_hinge_stops_at_its_bound() {
    let mut robot = drivetrain();
    let id = robot.joints[0].id.clone();
    let crate::JointKind::Revolute { limits_rad, .. } = &mut robot.joints[0].kind;
    *limits_rad = Some([-0.4, 0.4]);
    let mut preview = JointPreview::new(robot, &id).unwrap();
    assert!((0..500).any(|_| preview.advance(1., TAU).unwrap()));
    assert!((preview.angle() - 0.4).abs() < 0.001);
}

fn drum_line() -> Cable {
    Cable {
        selected_only: true,
        start: "tie".into(),
        end: "post".into(),
        start_tie: Some(Tie {
            radial: [0., -1., 0.],
            winding: Some(Winding::Negative),
            wrap_rad: 0.,
        }),
        ..Default::default()
    }
}

fn drum() -> crate::SimRobotSpec {
    use serde_json::json;
    serde_json::from_value(json!({
        "name":"drum","brain":{},"battery":{},
        "cad":{"glb_path":"","connectors":[
            {"id":"tie","name":"tie","owner":"","body_id":"rotor","position_body_m":[0,-0.008,0]},
            {"id":"post","name":"post","owner":"","body_id":"base","position_body_m":[0,0.2,0.08]}
        ]},
        "bodies":[
            {"id":"base","name":"base","is_chassis":true,"mass_kg":1,"colliders":[
                {"local_pos_m":[0,0,0.015],"shape":{"shape":"cylinder","radius_m":0.1,"half_height_m":0.015}}
            ]},
            {"id":"rotor","name":"rotor","mass_kg":0.1,"initial_pos_local_m":[0,0,0.08],"colliders":[
                {"local_pos_m":[0,0,0],"shape":{"shape":"cylinder","radius_m":0.01,"half_height_m":0.015}}
            ]}
        ],
        "joints":[{"id":"spin","name":"spin","parent_body":"base","child_body":"rotor",
            "kind":{"kind":"revolute","axis":[0,0,1]},"parent_anchor_m":[0,0,0.08],"child_anchor_m":[0,0,0]}]
    })).unwrap()
}

#[test]
fn a_line_fitted_at_a_turned_pose_follows_the_return_stroke() {
    use crate::components::mechanical::cable::CablePath;

    // Two turns leave the drum in the same orientation. The endpoint
    // must still follow the entire return stroke, including through reload.
    let mut robot = drum();
    let mut up = JointPreview::new(robot.clone(), "spin").unwrap();
    drive(&mut up, -2. * TAU);
    robot.components = up.capture().unwrap();
    let mut line = drum_line();
    // Leave enough slack for the wraps with the other endpoint fixed.
    let initial = CablePath::new(&line, &robot).unwrap().turns()[0];
    line.length_m = line.initial_path_m(&robot).unwrap() + 0.15;
    let length = line.length_m;
    robot.components.cables.insert("return".into(), line);
    let mut down = JointPreview::new(robot.clone(), "spin").unwrap();
    drive(&mut down, 0.);
    robot.components = down.capture().unwrap();
    let wound = &robot.components.cables["return"];
    assert_eq!(wound.length_m, length);
    let turns = CablePath::new(wound, &robot).unwrap().turns()[0];
    assert!((turns - initial - 2.).abs() < 0.001, "{initial} -> {turns}");
    let mut restored = JointPreview::new(robot, "spin").unwrap();
    drive(&mut restored, -2. * TAU);
    let saved = restored.capture().unwrap();
    let wraps = saved.cables["return"].start_tie.unwrap().wrap_rad / TAU;
    assert!(
        (wraps - initial).abs() < 0.001,
        "initial {initial}, wound {turns}, restored {wraps}"
    );
}

#[test]
fn sustained_tension_below_static_friction_does_not_ratchet_the_drum() {
    use rapier3d_f64::prelude::Vector;

    let mut robot = drum();
    let mut line = drum_line();
    line.length_m = line.initial_path_m(&robot).unwrap() - 0.001;
    robot.components.cables.insert("left".into(), line.clone());
    robot.components.cables.insert("right".into(), line);
    robot.motors.push(crate::spec::MotorSpec {
        id: "winch".into(),
        name: "winch".into(),
        port: 1,
        gearset: crate::motor::MotorGearset::Green,
        joint_id: Some("spin".into()),
        reversed: false,
        firmware_reversed: false,
    });
    robot
        .components
        .motors
        .entry("winch".into())
        .or_default()
        .friction_current_a = Some(0.25);
    let mut world = super::PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    let spool = world.robot_physics.links["rotor"];
    let force = Vector::Z * 0.01;
    world.engine.sim.bodies[spool].add_force(force, true);
    world.step(0.3, true);
    world.finish_step();
    let tension = world.robot_physics.cables["left"].state.tension_n;
    let angle = world.joints[0].position;
    assert!(tension > 0., "angle {angle}, tension {tension}");
    assert!(angle.abs() < 1e-4, "angle {angle}, tension {tension}");
    assert_eq!(world.engine.sim.bodies[spool].user_force(), force);
    assert_eq!(world.engine.sim.bodies[spool].user_torque(), Vector::ZERO);
}
