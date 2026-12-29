use super::*;
use crate::{ColliderShape, ColliderSurface, RobotCadBundle};

pub(super) fn drivetrain() -> SimRobotSpec {
    RobotCadBundle::load_from_dir(
        &std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad"),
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
    robot.components.self_contacts.clear();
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

mod articulation;
mod driving;
mod field_cad;
mod posing;
mod traction;
