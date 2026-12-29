use super::*;

#[test]
fn cad_loader_raises_on_its_guide_and_releases_a_cup() {
    let mut robot = drivetrain();
    robot.physics.fidelity = SimFidelity::performance();
    let mut world = PhysicsWorld::new(robot, "override_match", (0., -1.2, 0.), 1).unwrap();
    world.set_competition(0, None);
    world
        .game_action(r#"{"loader":"north","lift":"up"}"#)
        .unwrap();
    world.step(0.4, true);
    world.finish_step();
    let score = world.evaluate_score(false).unwrap();
    let heights = score.state["loaders"]["heights_m"].as_array().unwrap();
    assert!(
        heights.iter().any(|height| height.as_f64().unwrap() > 0.20),
        "{heights:?}"
    );
    let count = world.pieces.len();
    world
        .game_action(r#"{"loader":"north","cup":true}"#)
        .unwrap();
    assert_eq!(world.pieces.len(), count + 1);
}

#[test]
fn placed_pins_start_supported_and_wake_on_impact() {
    use rapier3d_f64::prelude::{ColliderBuilder, RigidBodyBuilder, Vector};

    let mut world = PhysicsWorld::new(drivetrain(), "override_match", (0., -1.2, 0.), 1).unwrap();
    assert_eq!(world.sim_time_s, 0.);
    assert_eq!(world.evaluate_score(false).unwrap().state["placed_pins"], 5);
    world.step(0.03, true);
    let scene = &mut world.engine;
    assert!(
        scene
            .pieces
            .iter()
            .all(|&h| scene.sim.bodies[h].is_sleeping())
    );

    let (index, pin) = world
        .field_spec
        .pieces
        .iter()
        .enumerate()
        .find(|(_, p)| p.pos_m[0] == 0. && p.pos_m[1] == 0.)
        .unwrap();
    let handle = scene.pieces[index];
    let center = scene.sim.bodies[handle].translation();
    // Hit the exposed half with a separate moving body so the contact must
    // wake the pin without the test explicitly waking it.
    let at = center + Vector::Z * (pin.half_len_m * 0.5) - Vector::X * (3. * pin.radius_m);
    scene.sim.insert(
        RigidBodyBuilder::dynamic()
            .translation(at)
            .linvel(Vector::X * 2.),
        ColliderBuilder::ball(pin.radius_m).mass(pin.mass_kg),
    );
    world.step(0.04, true);
    world.finish_step();
    let body = &world.engine.sim.bodies[handle];
    assert!(!body.is_sleeping());
    assert!(body.translation().distance(center) > CONTACT_TOLERANCE_M);
}

#[test]
fn field_load_preserves_exact_placements_without_advancing_physics() {
    for id in ["override_match", "override_skills"] {
        let (layout, mut spec) = FieldRegistry::resolve(id).unwrap();
        let scene = world::PhysicsScene::new(&spec, layout.as_ref());
        for (&h, p) in scene.pieces.iter().zip(&spec.pieces) {
            let body = &scene.sim.bodies[h];
            assert_eq!(body.translation().to_array(), p.pos_m);
            assert!(body.is_sleeping());
        }

        // Edited layouts must not suspend a piece in midair.
        spec.pieces[0].pos_m[2] += 1.;
        let edited = world::PhysicsScene::new(&spec, layout.as_ref());
        let cup = &edited.sim.bodies[edited.pieces[0]];
        assert!(!cup.is_sleeping());
        assert_eq!(cup.translation().z, spec.pieces[0].pos_m[2]);
        assert_eq!(cup.linvel().length(), 0.);
    }
}

#[test]
fn moving_a_starting_cup_wakes_its_pin() {
    use rapier3d_f64::prelude::Vector;

    let mut world = PhysicsWorld::new(drivetrain(), "override_match", (0., -1.2, 0.), 1).unwrap();
    let (pin, cup) = world
        .field_spec
        .pieces
        .iter()
        .enumerate()
        .find_map(|(i, p)| p.nested_in.map(|cup| (i, cup)))
        .unwrap();
    let cup = world.engine.pieces[cup];
    let pin = world.engine.pieces[pin];
    let start = world.engine.sim.bodies[pin].translation();
    world.step(0.006, true);
    world.engine.sim.bodies[cup].set_linvel(Vector::Z, true);
    world.step(0.03, true);
    let body = &world.engine.sim.bodies[pin];
    assert!(!body.is_sleeping());
    assert!(body.translation().z > start.z + CONTACT_TOLERANCE_M);
}
