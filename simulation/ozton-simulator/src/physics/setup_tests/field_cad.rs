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
