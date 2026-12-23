use super::*;

#[test]
fn overlapping_bodies_with_disabled_solver_groups_generate_no_impulses() {
    let mut sim = Scene::default();
    sim.insert(RigidBodyBuilder::fixed(), ColliderBuilder::ball(1.));
    sim.insert(
        RigidBodyBuilder::dynamic().translation(Vector::X),
        ColliderBuilder::ball(1.).solver_groups(InteractionGroups::none()),
    );
    sim.step();
    assert!(
        sim.narrow_phase
            .contact_pairs()
            .any(|pair| pair.has_any_active_contact())
    );
    let mut system = System::default();
    system.begin(&sim).unwrap();
    system.contacts(&sim, &mut HashMap::new());
    assert!(system.rows.is_empty());
}

#[test]
fn each_color_has_exclusive_dynamic_bodies() {
    let mut sim = Scene::default();
    let base = sim.insert_body(RigidBodyBuilder::fixed());
    let nodes: Vec<_> = (0..70)
        .map(|_| sim.insert_body(RigidBodyBuilder::dynamic()))
        .collect();
    for &body in &nodes {
        sim.insert_impulse_joint(base, body, RevoluteJointBuilder::new(Vector::X));
    }
    for pair in nodes.windows(2) {
        sim.insert_impulse_joint(pair[0], pair[1], RevoluteJointBuilder::new(Vector::Y));
    }
    let mut system = System::default();
    system.begin(&sim).unwrap();
    system.joints(&sim).unwrap();
    system.schedule();
    assert_eq!(system.blocks.len(), sim.impulse_joints.len());
    assert_eq!(system.ranges[0], [0, nodes.len() as u32]);
    for [first, end] in system.ranges {
        let mut seen = std::collections::HashSet::new();
        for &[a, b, _, _] in &system.blocks[first as usize..end as usize] {
            for id in [a, b] {
                assert!(id == 0 || seen.insert(id));
            }
        }
    }
}

#[test]
#[ignore = "requires a hardware compute adapter"]
fn sliding_motor_respects_stop_and_connected_body_filter() {
    use crate::physics::contact_materials::collider_material;
    let mut sim = Scene::default();
    sim.integration_parameters.dt = 0.001;
    let shape = |id| {
        collider_material(
            ColliderBuilder::ball(0.1),
            id,
            crate::ContactMaterial::Steel,
            false,
        )
    };
    let (base, _) = sim.insert(RigidBodyBuilder::fixed(), shape(1));
    let (slider, _) = sim.insert(RigidBodyBuilder::dynamic(), shape(2).mass(1.));
    sim.insert_impulse_joint(
        base,
        slider,
        PrismaticJointBuilder::new(Vector::X)
            .contacts_enabled(false)
            .limits([0., 0.05])
            .motor_position(0.1, 400., 40.),
    );
    let mut solver = GpuSolver::new().unwrap();
    let flex = Treads::default();
    for _ in 0..150 {
        solver.step(&mut sim, &flex).unwrap();
        assert!(solver.contacts.is_empty());
    }
    let position = sim.bodies[slider].translation();
    assert!(
        (position - Vector::X * 0.05).length() < 1e-5,
        "{position:?}"
    );
}

#[test]
#[ignore = "requires a hardware compute adapter"]
fn falling_box_settles_and_reports_support() {
    let mut sim = Scene::default();
    sim.integration_parameters.dt = 0.001;
    sim.gravity = -Vector::Y * 9.81;
    sim.colliders
        .insert(ColliderBuilder::cuboid(3., 0.1, 3.).translation(-Vector::Y * 0.1));
    let body = sim.bodies.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::Y * 0.3)
            .linvel(Vector::X * 0.5),
    );
    sim.colliders.insert_with_parent(
        ColliderBuilder::cuboid(0.1, 0.1, 0.1).mass(1.),
        body,
        &mut sim.bodies,
    );
    let mut solver = GpuSolver::new().unwrap();
    let flex = Treads::default();
    for _ in 0..600 {
        solver.step(&mut sim, &flex).unwrap();
    }
    let rb = &sim.bodies[body];
    assert!(
        (rb.translation().y - 0.1).abs() < 0.003,
        "{:?}",
        rb.translation()
    );
    assert!(rb.linvel().length() < 0.01, "{:?}", rb.linvel());
    let support: f64 = solver
        .contacts
        .values()
        .map(|&i| solver.system.impulses[i] as f64)
        .sum();
    assert!(
        (support / sim.integration_parameters.dt - 9.81).abs() < 0.2,
        "{support}"
    );
}
