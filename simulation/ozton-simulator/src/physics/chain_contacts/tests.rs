use super::*;
use crate::{MotorControlMode, RobotCadBundle};

fn world() -> PhysicsWorld {
    let bundle = RobotCadBundle::load_from_dir(
        std::path::Path::new(&std::env::var_os("OZTON_CAD_LAB_BUNDLE").unwrap()),
        None,
    )
    .unwrap();
    let spec = bundle.compile().unwrap();
    assert_eq!(spec.cad.as_ref().unwrap().chain_runs.len(), 2);
    PhysicsWorld::new(spec, "empty", (0., 0., 0.), 42).unwrap()
}

#[test]
#[ignore = "requires CAD Lab"]
fn powered_slack_takes_up_and_releases() {
    let mut w = world();
    let mut f = w.robot.physics.fidelity;
    f.chain_tension = true;
    w.set_fidelity(f);
    let mut peak = [0_f64; 2];
    w.motors[4].mode = MotorControlMode::Voltage;
    w.motors[4].target_voltage_mv = 9000;
    w.step(0.001, false);
    assert!(w.chain_tensions_n().all(|t| t == 0.));
    for _ in 1..100 {
        w.step(0.001, false);
        for (i, t) in w.chain_tensions_n().enumerate() {
            assert!(t.is_finite());
            peak[i] = peak[i].max(t.abs());
        }
    }

    assert!(peak.iter().all(|&p| p > 0.));
    f.chain_tension = false;
    w.set_fidelity(f);
    w.step(0.01, false);
    assert!(w.chain_tensions_n().all(|f| f == 0.));
    // Dropping to ideal coupling must keep both intake shafts powered.
    for run in &w.robot.cad.as_ref().unwrap().chain_runs {
        let [a, b] = run.joints;
        let driver = w.joints[a].velocity * run.signs[0];
        let follower = w.joints[b].velocity * run.signs[1];
        assert!(driver * follower > 0., "{driver} vs {follower}");
    }
}

#[test]
#[ignore = "requires CAD Lab"]
fn moving_link_pushes_a_free_body_only_when_enabled() {
    let mut w = world();
    let run = &w.robot.cad.as_ref().unwrap().chain_runs[0];
    let carrier = w.robot_physics.links[&run.carrier];
    let hinge = w.robot_physics.hinges[run.joints[0]].as_ref().unwrap();
    let rotor = hinge.child;
    let sim = &mut w.engine.sim;
    let pose = *sim.bodies[carrier].position();
    let down = run
        .local
        .inverse()
        .transform_vector3(glam::Vec3::from_array(
            (pose.rotation.inverse() * -Vector::Z)
                .to_array()
                .map(|v| v as f32),
        ));
    let link = run.local * run.drive.transforms(0., down).nth(5).unwrap();
    let point = link.transform_point3(glam::Vec3::new(run.drive.pitch() * 0.5, 0.004, 0.));
    let center = pose.translation + pose.rotation * Vector::from(point.to_array().map(f64::from));
    let (probe, _) = sim.insert(
        RigidBodyBuilder::dynamic().translation(center),
        ColliderBuilder::ball(0.002).collision_groups(InteractionGroups::all()),
    );
    sim.step();
    sim.bodies[probe].set_translation(center, true);
    sim.bodies[probe].set_linvel(Vector::ZERO, true);
    let speed = pose.rotation * hinge.axis * run.signs[0];
    sim.bodies[rotor].set_angvel(speed, true);
    sim.bodies[carrier].set_linvel(Vector::ZERO, true);
    sim.bodies[carrier].set_angvel(Vector::ZERO, true);
    let mut f = w.robot.physics.fidelity;
    f.link_collisions = false;
    w.set_fidelity(f);
    w.solve_chain_contacts(0.001);
    assert_eq!(w.engine.sim.bodies[probe].linvel(), Vector::ZERO);
    f.link_collisions = true;
    w.set_fidelity(f);
    w.solve_chain_contacts(0.001);
    let along = pose.rotation * Vector::from(link.x_axis.truncate().to_array().map(f64::from));
    assert!(w.engine.sim.bodies[probe].linvel().dot(along) > 0.);
    assert!(w.engine.sim.bodies[rotor].angvel().dot(speed) < speed.length_squared());
}
