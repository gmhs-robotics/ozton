use rapier3d_f64::prelude::Vector;

use super::*;

#[test]
fn contact_pass_never_applies_an_artificial_yaw_impulse() {
    let mut world = PhysicsWorld::new(drivetrain(), "empty", (0., 0., 0.), 1).unwrap();
    let chassis = world.robot_physics.chassis;
    // Isolate the contact pass from joint forces and bearing friction.
    let yaw_after_contacts = |w: &mut PhysicsWorld| {
        w.engine.sim.bodies[chassis].set_angvel(Vector::Z, true);
        w.step_contact_surfaces(0.001);
        w.engine.sim.bodies[chassis].angvel().z
    };
    assert_eq!(yaw_after_contacts(&mut world), 1.);
    world.engine.sim.bodies[chassis].set_angvel(Vector::ZERO, true);
    world.step(0.1, true);
    world.finish_step();
    assert_eq!(yaw_after_contacts(&mut world), 1.);
    world.robot.physics.fidelity.drag_and_stiction = false;
    assert_eq!(yaw_after_contacts(&mut world), 1.);
}

#[test]
fn a_powered_wheel_against_a_stop_stays_grounded() {
    let mut robot = drivetrain();
    robot.physics.fidelity = SimFidelity::performance();
    // Place two pins outboard of the first wheel, opposite one another on
    // the same orbit. Either direction must hit a stop before half a turn.
    let wheel = robot
        .bodies
        .iter()
        .find(|b| {
            b.colliders
                .iter()
                .any(|c| matches!(c.surface, ColliderSurface::AnisotropicWheel { .. }))
        })
        .unwrap();
    let (index, joint) = robot
        .joints
        .iter()
        .enumerate()
        .find(|(_, j)| j.child_body == wheel.id)
        .unwrap();
    let mut pin = wheel.colliders[0].clone();
    pin.shape = ColliderShape::Sphere { radius_m: 0.004 };
    pin.surface = ColliderSurface::Standard;
    let origin = Vector::from(joint.parent_anchor_m) + Vector::X * 0.08;
    for (id, side) in [(&joint.parent_body, 1.), (&joint.child_body, -1.)] {
        let b = robot.bodies.iter_mut().find(|b| b.id == *id).unwrap();
        let pose = world::pose(b.initial_pos_local_m, b.initial_quat_xyzw);
        pin.local_pos_m = pose
            .inverse_transform_point(origin + Vector::Y * 0.02 * side)
            .to_array();
        pin.occurrence = vec![id.clone()];
        b.colliders.push(pin.clone());
    }
    let mut w = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    for m in &w.robot.motors {
        let motor = &mut w.motors[usize::from(m.port - 1)];
        motor.mode = crate::motor::MotorControlMode::Voltage;
        motor.target_voltage_mv = motor.voltage_limit_mv;
    }
    for _ in 0..1000 {
        w.step(0.001, false);
        assert!(w.chassis.z_m.abs() < 0.01, "{:?}", w.chassis);
        assert!(w.joints[index].position.abs() < std::f64::consts::PI);
    }
    assert!(
        w.joints[index].position.abs() > 2.5,
        "{:?}",
        w.joints[index]
    );
}

#[test]
fn wheel_friction_dissipates_energy_on_a_loaded_axle() {
    let mut robot = drivetrain();
    robot.physics.fidelity = SimFidelity::performance();
    let mut world = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    world.step(0.1, true);
    // Preserve the actual support manifolds and isolate a small sideways slip.
    for wheel in &mut world.robot_physics.wheel_colliders {
        wheel.kind = crate::WheelSurfaceKind::Traction;
        wheel.rollers = None;
    }
    for (_, body) in world.engine.sim.bodies.iter_mut() {
        if body.is_dynamic() {
            body.set_linvel(Vector::X * 0.001, true);
            body.set_angvel(Vector::ZERO, true);
        }
    }
    let energy = |w: &PhysicsWorld| {
        w.engine
            .sim
            .bodies
            .iter()
            .map(|(_, b)| b.kinetic_energy())
            .sum::<f64>()
    };
    let before = energy(&world);
    world.step(0.004, true);
    let after = energy(&world);
    let floor_friction = |w: &PhysicsWorld| {
        let sim = &w.engine.sim;
        let mut mu = Vec::new();
        for wheel in &w.robot_physics.wheel_colliders {
            for pair in sim.narrow_phase.contact_pairs_with(wheel.collider) {
                if [pair.collider1, pair.collider2]
                    .into_iter()
                    .any(|h| contact_materials::tag(&sim.colliders[h]) == world::FLOOR)
                {
                    mu.extend(
                        pair.solver_manifolds()
                            .iter()
                            .filter(|m| !m.data.solver_contacts.is_empty())
                            .map(|m| m.data.friction),
                    );
                }
            }
        }
        assert!(!mu.is_empty());
        mu
    };
    assert!(floor_friction(&world).iter().all(|mu| *mu > 0.));
    world.set_physics_params(PhysicsParams {
        tire_grip_scale: 0.,
        ..world.robot.physics
    });
    world.step(0.004, true);
    assert!(floor_friction(&world).iter().all(|mu| *mu == 0.));
    world.set_physics_params(PhysicsParams {
        tire_grip_scale: 1.,
        ..world.robot.physics
    });
    let mut fidelity = world.robot.physics.fidelity;
    fidelity.wheel_slip = false;
    world.set_fidelity(fidelity);
    world.step(0.004, true);
    assert!(floor_friction(&world).iter().all(|mu| *mu == 0.));
    assert!(after < before, "{before} -> {after}");
}

#[test]
fn passive_rollers_keep_lateral_momentum_while_stopping_tread_slip() {
    let speed_after = |direction: Vector, lateral_scale: f64| {
        let mut world = PhysicsWorld::new(drivetrain(), "empty", (0., 0., 0.), 1).unwrap();
        world.robot.physics.omni_lateral_scale = lateral_scale;
        for wheel in &mut world.robot_physics.wheel_colliders {
            wheel.kind = crate::WheelSurfaceKind::Omni;
            wheel.rollers = None;
        }
        world.step(0.1, true);
        world.finish_step();
        for &body in world.robot_physics.links.values() {
            world.engine.sim.bodies[body].set_linvel(direction, true);
        }
        world.step(0.1, true);
        world.finish_step();
        world.engine.sim.bodies[world.robot_physics.chassis]
            .linvel()
            .dot(direction)
    };
    let lateral = speed_after(Vector::X, 1.);
    assert!(lateral < speed_after(Vector::X, 0.));
    let forward = speed_after(Vector::Y, 1.);
    assert!(lateral > forward && lateral <= 1., "{lateral} vs {forward}");
}
