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
fn field_preparation_leaves_unsupported_pieces_in_motion() {
    use rapier3d_f64::prelude::RigidBodyActivation;

    let (layout, mut spec) = FieldRegistry::resolve("override_skills").unwrap();
    let duration = RigidBodyActivation::default_time_until_sleep();
    // Place a single cup high enough to still be falling at the setup limit.
    spec.pieces.truncate(1);
    spec.pieces[0].pos_m[2] += GRAVITY * duration.powi(2);
    let scene = world::PhysicsScene::new(&spec, layout.as_ref());
    let cup = &scene.sim.bodies[scene.pieces[0]];
    assert!(!cup.is_sleeping());
    assert!(cup.linvel().z < 0.);
    assert_eq!(cup.activation().time_until_sleep, duration);
}
