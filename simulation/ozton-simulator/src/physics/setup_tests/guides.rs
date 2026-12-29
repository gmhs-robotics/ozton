use rapier3d_f64::prelude::*;

use super::drivetrain;
use crate::components::mechanical::cable::LinearSlide;

#[test]
fn guide_blocks_sideways_impacts_and_respects_only_authored_stops() {
    let mut robot = drivetrain();
    let parent = robot.joints[0].parent_body.clone();
    let child = robot.joints[0].child_body.clone();
    for body in &mut robot.bodies {
        body.initial_pos_local_m = [0.; 3];
        body.initial_quat_xyzw = [0., 0., 0., 1.];
    }
    for (id, body, z) in [
        ("lower", &parent, 0.),
        ("axis", &parent, 0.1),
        ("pin", &child, 0.),
    ] {
        robot
            .cad
            .as_mut()
            .unwrap()
            .connectors
            .push(crate::CadConnector {
                id: id.into(),
                name: id.into(),
                owner: id.into(),
                body_id: body.clone(),
                position_body_m: [0., 0., z],
            });
    }
    for open_upper in [false, true] {
        let guide = LinearSlide {
            lower: "lower".into(),
            upper: "axis".into(),
            carriage: "pin".into(),
            open_upper,
        };
        guide.validate(&robot).unwrap();
        let mut sim = PhysicsWorld {
            gravity: Vector::ZERO,
            ..Default::default()
        };
        sim.integration_parameters.dt = 0.004;
        let support = sim.insert_body(RigidBodyBuilder::fixed());
        let (stage, _) = sim.insert(
            RigidBodyBuilder::dynamic(),
            ColliderBuilder::ball(0.02).mass(1.),
        );
        guide.install(
            &robot,
            &[(parent.clone(), support), (child.clone(), stage)].into(),
            &mut sim,
        );
        sim.bodies[stage].set_linvel(Vector::X + Vector::Z, true);
        sim.bodies[stage].set_angvel(Vector::Y, true);
        for _ in 0..50 {
            sim.step();
        }
        let position = sim.bodies[stage].translation();
        assert!(position.x.abs() < 1e-5);
        assert!(
            sim.bodies[stage]
                .rotation()
                .angle_between(Rotation::IDENTITY)
                < 1e-5
        );
        let target = if open_upper { 0.2 } else { 0.1 };
        assert!((position.z - target).abs() < 1e-4, "{position:?}");
        sim.bodies[stage].set_linvel(-Vector::Z, true);
        for _ in 0..75 {
            sim.step();
        }
        assert!(sim.bodies[stage].translation().z.abs() < 1e-4);
    }
}
