use super::*;
use crate::{ColliderShape, ColliderSurface, RobotCadBundle};

fn drivetrain() -> SimRobotSpec {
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
    w.reset_world((0.5, 0.4, 1.));
    assert!((w.joints[0].position - turn).abs() < 1e-7);
    w.robot.components.start_joints_rad.clear();
    w.reset_world((0., 0., 0.));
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
    for fidelity in [SimFidelity::realistic(), SimFidelity::driving()] {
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
        w.step(1.0 / fidelity.contact_hz() as f64, true);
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

mod driving;

#[test]
fn clamp_uses_both_mounts_and_rejects_missing_dimensions() {
    let mut robot = drivetrain();
    let j = &robot.joints[0];
    let anchors = [j.parent_body.clone(), j.child_body.clone()].map(|body_id| {
        let id = format!("mount-{body_id}");
        robot
            .cad
            .as_mut()
            .unwrap()
            .connectors
            .push(crate::CadConnector {
                id: id.clone(),
                name: id.clone(),
                body_id,
                owner: String::new(),
                position_body_m: [0., 0., 0.],
            });
        id
    });
    robot.components.zip_ties.insert(
        "clip".into(),
        crate::components::ZipTie {
            anchors,
            width_m: 0.,
            thickness_m: 0.001,
        },
    );
    assert!(robot.validate().is_err());
    robot.components.zip_ties.get_mut("clip").unwrap().width_m = 0.003;
    let world = PhysicsWorld::new(robot, "empty", (0., 0., 0.), 1).unwrap();
    let parent = &world.robot.joints[0].parent_body;
    let link = world.robot_physics.links[parent];
    let exposed = world.engine.sim.bodies[link].colliders().last().unwrap();
    let strap = world.engine.sim.colliders[*exposed]
        .shape()
        .as_cuboid()
        .unwrap();
    assert!((strap.half_extents.y - 0.0015).abs() < 1e-9);
}
