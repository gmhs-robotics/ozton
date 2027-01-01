use super::*;
use crate::{ColliderShape, ColliderSurface, RobotCadBundle};

pub(super) fn drivetrain() -> SimRobotSpec {
    RobotCadBundle::load_file(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/robot.ozton"),
        None,
    )
    .unwrap()
    .compile()
    .unwrap()
}

#[test]
fn edited_angle_survives_spawn_and_reset_without_changing_cad_zero() {
    let mut robot = drivetrain();
    let j = &robot.joints[0];
    let id = j.id.clone();
    let child = j.child_body.clone();
    let turn = 0.2;
    let rest = robot.bodies.clone();
    robot.components.start_joints_rad = robot.joint_edit(&id, turn).unwrap();
    let requested = robot.starting_poses().unwrap();
    let mut w = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    assert_eq!(w.robot.bodies, rest);
    assert!((w.joints[0].position - turn).abs() < 1e-7);
    let handle = w.robot_physics.links[&child];
    let pose = w.engine.sim.bodies[handle].position();
    assert!((pose.translation - requested[&child].translation).length() < 1e-9);
    w.step(0.001, true);
    w.reset_world((0.5, 0.4, 1.)).unwrap();
    assert!((w.joints[0].position - turn).abs() < 1e-7);
    w.robot.components.start_joints_rad.clear();
    w.reset_world((0., 0., 0.)).unwrap();
    assert!(w.joints[0].position.abs() < 1e-7);
}

#[test]
fn gravity_preview_can_be_reinstalled_and_rejects_stale_joint_ids() {
    let mut robot = drivetrain();
    robot.components = PhysicsWorld::settle_start(robot.clone(), 10).unwrap();
    assert_eq!(robot.components.start_joints_rad.len(), robot.joints.len());
    robot.validate().unwrap();
    let mut world = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 42).unwrap();
    world.step(0.001, true);
    world
        .robot
        .components
        .start_joints_rad
        .insert("removed".into(), 0.);
    assert!(world.robot.validate().is_err());
}

#[test]
fn a_hinge_does_not_disable_contact_between_its_links() {
    let mut robot = drivetrain();
    let joint = robot.joints[0].clone();
    use rapier3d_f64::prelude::Vector;
    let center = Vector::new(0.5, 0.5, 0.5);
    let parent = robot
        .bodies
        .iter()
        .find(|b| b.id == joint.parent_body)
        .unwrap();
    let reference = world::pose(parent.initial_pos_local_m, parent.initial_quat_xyzw);
    let pivot = reference.transform_point(joint.parent_anchor_m.into());
    let crate::JointKind::Revolute { axis, .. } = joint.kind;
    let normal = reference.rotation * Vector::from(axis).normalize();
    let mut slots = vec![];
    let template = robot
        .bodies
        .iter()
        .flat_map(|b| &b.colliders)
        .next()
        .unwrap()
        .clone();
    for id in [&joint.parent_body, &joint.child_body] {
        let b = robot.bodies.iter_mut().find(|b| b.id == *id).unwrap();
        let mut shape = template.clone();
        let offset = rapier3d_f64::prelude::Vector::Z * 0.019 * slots.len() as f64;
        shape.local_pos_m = world::pose(b.initial_pos_local_m, b.initial_quat_xyzw)
            .inverse_transform_point(center + offset)
            .to_array();
        shape.shape = ColliderShape::Sphere { radius_m: 0.01 };
        shape.surface = ColliderSurface::Standard;
        shape.occurrence = vec![id.clone()];
        slots.push((id.clone(), b.colliders.len()));
        b.colliders.push(shape.clone());
        // The coaxial seats touch at zero clearance. This degree of freedom
        // is already constrained by the hinge, unlike the off-axis stop.
        let sign = if *id == joint.parent_body { -1. } else { 1. };
        shape.local_pos_m = world::pose(b.initial_pos_local_m, b.initial_quat_xyzw)
            .inverse_transform_point(pivot + normal * (0.01 * sign))
            .to_array();
        b.colliders.push(shape);
    }
    // Rotate the entire assembly so both the world and chassis broad phases
    // must keep the off-axis contact in either solver mode.
    for quality in crate::spec::PhysicsQuality::ALL {
        let fidelity = SimFidelity {
            quality,
            ..Default::default()
        };
        robot.physics.fidelity = fidelity;
        let mut w = PhysicsWorld::new(
            robot.clone(),
            "empty",
            (0., 0., std::f64::consts::FRAC_PI_4),
            42,
        )
        .unwrap();
        let seats: Vec<_> = slots
            .iter()
            .map(|(id, i)| w.engine.sim.bodies[w.robot_physics.links[id]].colliders()[i + 1])
            .collect();
        assert!(w.robot_physics.fits.contains(seats[0], seats[1]));
        let handles: Vec<_> = slots
            .iter()
            .map(|(id, i)| w.engine.sim.bodies[w.robot_physics.links[id]].colliders()[*i])
            .collect();
        // The complete bore mates to the seat even when the channel's
        // convex decomposition splits the hole across several colliders.
        assert!(w.robot_physics.fits.contains(seats[0], handles[1]));
        assert!(w.robot_physics.fits.contains(handles[0], seats[1]));
        assert!(!w.robot_physics.fits.contains(handles[0], handles[1]));
        w.step(
            PHYSICS_TICK.as_secs_f64() * fidelity.resolution().contacts.interval_ms() as f64,
            true,
        );
        assert!(
            w.engine
                .sim
                .narrow_phase
                .contact_pairs_with(handles[0])
                .any(|p| (p.collider1 == handles[1] || p.collider2 == handles[1])
                    && p.has_any_active_contact())
        );
    }
}

// Two free channel flanges with the thickness and stowed clearance of the
// imported aluminum stock. No joints, fixed supports or prescribed motion.
#[test]
fn sustained_load_cannot_push_one_channel_flange_through_another() {
    use rapier3d_f64::prelude::{ColliderBuilder, RigidBodyBuilder, Vector};
    const THICKNESS: f64 = 0.001575;
    const CLEARANCE: f64 = 0.0000125;
    let tick = PHYSICS_TICK.as_secs_f64();
    for quality in crate::spec::PhysicsQuality::ALL {
        let fidelity = SimFidelity {
            quality,
            ..Default::default()
        };
        let mut robot = drivetrain();
        robot.physics.fidelity = fidelity;
        let mut world = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
        let engine = &mut world.engine;
        let [a, b] = [-1., 1.].map(|side| {
            let center = Vector::Z + Vector::Y * (side * (THICKNESS + CLEARANCE) / 2.);
            engine
                .sim
                .insert(
                    RigidBodyBuilder::dynamic()
                        .translation(center)
                        .soft_ccd_prediction(engine.ccd_prediction),
                    ColliderBuilder::cuboid(0.0062, THICKNESS / 2., 0.127).mass(0.31),
                )
                .0
        });
        // Apply a 48 N compressive test load on the 1 ms motor clock.
        for _ in 0..250 {
            let impulse = Vector::Y * (48. * tick);
            world.engine.sim.bodies[a].apply_impulse(impulse, true);
            world.engine.sim.bodies[b].apply_impulse(-impulse, true);
            world.step(tick, true);
            let separation = world.engine.sim.bodies[b].translation().y
                - world.engine.sim.bodies[a].translation().y;
            assert!(
                separation > THICKNESS / 2.,
                "flange separation {separation} m at {} ms",
                fidelity.resolution().contacts.interval_ms()
            );
        }
    }
}

fn driven_rollout(robot: &SimRobotSpec, field: &str) -> PhysicsWorld {
    let mut world = PhysicsWorld::new(robot.clone(), field, (0., -1.2, 0.), 42).unwrap();
    for motor_spec in &world.robot.motors {
        let motor = &mut world.motors[usize::from(motor_spec.port - 1)];
        motor.reverse = motor_spec.firmware_reversed;
        motor.mode = crate::motor::MotorControlMode::Voltage;
        motor.target_voltage_mv = motor.voltage_limit_mv;
    }
    world
}

fn body_state(world: &PhysicsWorld) -> impl Iterator<Item = [u64; 13]> + '_ {
    world.engine.sim.bodies.iter().map(|(_, body)| {
        let [x, y, z] = body.translation().to_array();
        let [qx, qy, qz, qw] = body.rotation().to_array();
        let [vx, vy, vz] = body.linvel().to_array();
        let [wx, wy, wz] = body.angvel().to_array();
        [x, y, z, qx, qy, qz, qw, vx, vy, vz, wx, wy, wz].map(f64::to_bits)
    })
}

#[test]
#[cfg(feature = "parallel-physics")]
fn physics_worker_count_preserves_the_seeded_rollout() {
    let robot = drivetrain();
    let mut worlds = [1, 2, 4].map(|count| {
        let mut world = driven_rollout(&robot, "override_match");
        world.configure_physics_threads(count).unwrap();
        assert_eq!(
            world
                .engine
                .sim
                .thread_pool()
                .unwrap()
                .current_num_threads(),
            count
        );
        world
    });
    for tick in 0..2000 {
        for world in &mut worlds {
            world.step(PHYSICS_TICK.as_secs_f64(), false);
        }
        if tick % 32 == 0 {
            assert!(
                body_state(&worlds[0]).eq(body_state(&worlds[1])),
                "tick {tick}"
            );
            assert!(
                body_state(&worlds[0]).eq(body_state(&worlds[2])),
                "tick {tick}"
            );
        }
    }
    for world in &mut worlds {
        world.finish_step();
    }
    assert!(body_state(&worlds[0]).eq(body_state(&worlds[1])));
    assert!(body_state(&worlds[0]).eq(body_state(&worlds[2])));
    assert!(worlds[0].chassis.y_m > -1.0);
    let pool = worlds[2].engine.sim.thread_pool().unwrap();
    worlds[2].reset_world((0., -1.2, 0.)).unwrap();
    assert!(std::sync::Arc::ptr_eq(
        &pool,
        &worlds[2].engine.sim.thread_pool().unwrap()
    ));
}

#[test]
#[ignore = "physics benchmark; run alone in release mode"]
fn benchmark_seeded_rollout() {
    use std::{
        hash::{DefaultHasher, Hash, Hasher},
        time::Instant,
    };

    let robot = drivetrain();
    for field in ["empty", "override_match"] {
        for _ in 0..5 {
            let mut world = driven_rollout(&robot, field);
            #[cfg(feature = "parallel-physics")]
            world
                .configure_physics_threads(
                    std::env::var("PHYSICS_TEST_THREADS").map_or(1, |value| value.parse().unwrap()),
                )
                .unwrap();
            world.engine.sim.physics_pipeline.counters.enable();
            let mut rapier_ms = 0.;
            let mut broad_ms = 0.;
            let mut narrow_ms = 0.;
            let mut solver_ms = 0.;
            let start = Instant::now();
            for _ in 0..2000 {
                world.step(PHYSICS_TICK.as_secs_f64(), false);
                if world.engine.pending_dt_s == 0. {
                    let counters = &world.engine.sim.physics_pipeline.counters;
                    rapier_ms += counters.step_time_ms();
                    broad_ms += counters.broad_phase_time_ms();
                    narrow_ms += counters.narrow_phase_time_ms();
                    solver_ms += counters.solver_time_ms();
                }
            }
            world.finish_step();
            let total_ms = start.elapsed().as_secs_f64() * 1000.;
            let mut hash = DefaultHasher::new();
            for body in body_state(&world) {
                body.hash(&mut hash);
            }
            eprintln!(
                "{field} total={total_ms:.2} rapier={rapier_ms:.2} broad={broad_ms:.2} narrow={narrow_ms:.2} solver={solver_ms:.2} (ms), {} bodies, {} colliders, final state {:016x}",
                world.engine.sim.bodies.len(),
                world.engine.sim.colliders.len(),
                hash.finish(),
            );
        }
    }
}

mod articulation;
mod driving;
mod field_cad;
mod posing;
mod traction;
