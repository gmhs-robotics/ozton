use super::*;
#[test]
fn bad_hull_identifies_body_and_occurrence() {
    let mut robot = drivetrain();
    let body = &mut robot.bodies[0];
    let id = body.id.clone();
    body.colliders[0].occurrence = vec!["failed-section".into()];
    body.colliders[0].shape = ColliderShape::ConvexPoints {
        points_m: vec![[0.; 3], [0.001, 0., 0.], [0.002, 0., 0.]],
    };
    let error = robot.validate().unwrap_err().to_string();
    assert!(
        error.contains(&id) && error.contains("failed-section"),
        "{error}"
    );
}

#[test]
fn rigid_ratios_survive_multiple_turns_braking_and_reverse() {
    let mut robot = drivetrain();
    robot.physics.fidelity = SimFidelity::performance();
    let groups = robot.transmission().0.groups().unwrap();
    let mut world = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    assert_eq!(world.robot_physics.trees.len(), 1);
    let mut speeds = Vec::new();
    for (sign, duration) in [(1, 0.75), (0, 0.25), (-1, 0.75)] {
        for m in &world.robot.motors {
            let motor = &mut world.motors[usize::from(m.port - 1)];
            motor.mode = crate::motor::MotorControlMode::Voltage;
            motor.brake_mode = crate::motor::MotorBrakeMode::Brake;
            motor.target_voltage_mv = sign * motor.voltage_limit_mv;
        }
        world.step(duration, false);
        world.finish_step();
        let joint = &world.joints[0];
        if sign == 1 {
            assert!(
                joint.position.abs() > 2. * std::f64::consts::TAU,
                "{joint:?}"
            );
        }
        speeds.push(joint.velocity);
        for group in &groups {
            let theta = world.joints[group[0].index].position;
            for j in group {
                let error = world.joints[j.index].position - theta * j.ratio;
                assert!(
                    error.abs() < 0.01,
                    "shaft {} missed by {error} rad",
                    j.index
                );
            }
        }
    }
    assert!(
        speeds[0] * speeds[2] < 0. && speeds[1].abs() < speeds[0].abs(),
        "{speeds:?}"
    );
}

#[test]
fn restitution_follows_source_indices_across_an_omitted_proxy() {
    let mut spec = drivetrain();
    let body = spec.bodies.iter_mut().find(|body| body.is_chassis).unwrap();
    body.colliders[0].restitution = 0.17;
    body.colliders[1].restitution = 0.25;
    body.colliders[2].restitution = PhysicsParams::default().restitution;
    spec.physics.restitution = 0.33;
    let mut w = PhysicsWorld::new(spec, "empty", (0., 0., 0.), 1).unwrap();
    let bindings = &mut w.robot_physics.colliders;
    let i = bindings
        .iter()
        .position(|(_, b, _)| w.robot.bodies[*b].is_chassis)
        .unwrap();
    // Reproduce a chain proxy present only in the source list. Removing
    // a Rapier handle can also reorder the body's own collider list.
    let (omitted, _, _) = bindings.remove(i);
    w.engine.sim.remove_collider(omitted).unwrap();
    let (custom, default) = (bindings[i].0, bindings[i + 1].0);
    assert_eq!(w.engine.sim.colliders[custom].restitution(), 0.25);
    assert_eq!(w.engine.sim.colliders[default].restitution(), 0.33);
    w.set_physics_params(PhysicsParams {
        restitution: 0.41,
        ..w.robot.physics
    });
    assert_eq!(w.engine.sim.colliders[custom].restitution(), 0.25);
    assert_eq!(w.engine.sim.colliders[default].restitution(), 0.41);
}

#[test]
fn external_impulse_backdrives_a_disabled_rigid_train() {
    let mut w = PhysicsWorld::new(drivetrain(), "empty", (0., 0., 0.), 1).unwrap();
    w.step(0.1, true);
    let start = w.joints[0].position;
    w.apply_chassis_impulse_world([0., w.robot.physics.mass_kg * 0.5, 0.]);
    w.step(0.08, true);
    assert!(w.chassis.y_m > 0.005);
    assert!((w.joints[0].position - start).abs() > 0.01);
    assert!(
        w.motors
            .iter()
            .all(|m| m.current_a == 0. && m.applied_voltage_v == 0.)
    );
}
