use super::*;

#[test]
fn cad_loader_raises_on_its_guide_and_releases_a_cup() {
    let mut robot = drivetrain();
    robot.physics.fidelity = SimFidelity::performance();
    let mut world = PhysicsWorld::new(robot, "override_match", (0., -1.2, 0.), 1).unwrap();
    world.set_competition(crate::competition::Snapshot::from_flags(0));
    world
        .game_action(r#"{"loader":"north","lift":"up"}"#)
        .unwrap();
    world.step(0.4, true);
    world.finish_step();
    let score = world.evaluate_score().unwrap();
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
    assert_eq!(world.evaluate_score().unwrap().state["placed_pins"], 5);
    let sleep_delay = rapier3d_f64::prelude::RigidBodyActivation::default_time_until_sleep();
    world.step(3. * sleep_delay, true);
    world.finish_step();
    assert_eq!(world.evaluate_score().unwrap().state["placed_pins"], 5);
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
        let scene = world::PhysicsScene::new(&spec, layout.components());
        for (&h, p) in scene.pieces.iter().zip(&spec.pieces) {
            let body = &scene.sim.bodies[h];
            assert_eq!(body.translation().to_array(), p.pos_m);
            assert!(body.is_dynamic());
            assert!(!body.is_sleeping(), "{} spawned asleep", p.id);
        }

        // Edited layouts must not suspend a piece in midair.
        spec.pieces[0].pos_m[2] += 1.;
        let edited = world::PhysicsScene::new(&spec, layout.components());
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
    let sleep_delay = rapier3d_f64::prelude::RigidBodyActivation::default_time_until_sleep();
    world.step(3. * sleep_delay, true);
    assert!(world.engine.sim.bodies[cup].is_sleeping());
    assert!(world.engine.sim.bodies[pin].is_sleeping());
    let start = world.engine.sim.bodies[pin].translation();
    world.engine.sim.bodies[cup].set_linvel(Vector::Z, true);
    world.step(0.03, true);
    let body = &world.engine.sim.bodies[pin];
    assert!(!body.is_sleeping());
    assert!(body.translation().z > start.z + CONTACT_TOLERANCE_M);
}

#[test]
fn side_feed_clears_the_raised_gap_and_leads_with_the_pin_on_both_walls() {
    use crate::games::override_game::loaders::DropPlan;

    for (alliance, west) in [(Alliance::Blue, false), (Alliance::Red, true)] {
        let mut world =
            PhysicsWorld::new(drivetrain(), "override_match", (0., -1.2, 0.), 1).unwrap();
        world.alliance = alliance;
        world.set_competition(crate::competition::Snapshot::from_flags(0));
        world
            .game_action(r#"{"loader":"north","lift":"up"}"#)
            .unwrap();
        world.step(0.5, false);
        world.finish_step();
        let count = world.pieces.len();
        let plan = DropPlan::side_feed(west);
        world
            .game_action(&serde_json::to_string(&plan).unwrap())
            .unwrap();
        assert_eq!(world.pieces.len(), count + 2);
        let cup = &world.pieces[count];
        let pin = &world.pieces[count + 1];
        let direction = if west { 1. } else { -1. };
        assert!(pin.pos_m[2] < cup.pos_m[2]);
        assert!(direction * (pin.pos_m[0] - cup.pos_m[0]) > 0.);
        assert_eq!(pin.vel_mps, cup.vel_mps);
        assert!(direction * pin.vel_mps[0] > 0. && pin.vel_mps[2] < 0.);
        let delta = rapier3d_f64::prelude::Vector::from(pin.pos_m)
            - rapier3d_f64::prelude::Vector::from(cup.pos_m);
        assert!((delta.length() - 0.085_298).abs() < 0.001);
    }
}

#[test]
fn resting_pieces_sleep_while_an_unsupported_cup_keeps_falling() {
    let mut world = PhysicsWorld::new(drivetrain(), "override_match", (0., -1.2, 0.), 1).unwrap();
    // Two unstacked cups beside the first perimeter stack.
    let [flying, resting] = [1, 2].map(|i| world.engine.pieces[i]);
    let mut start = world.engine.sim.bodies[flying].translation();
    start.z += 1.;
    world.engine.sim.bodies[flying].set_translation(start, true);
    let delay = rapier3d_f64::prelude::RigidBodyActivation::default_time_until_sleep();
    world.step(delay * 0.5, true);
    world.finish_step();
    let bodies = &world.engine.sim.bodies;
    assert!(!bodies[flying].is_sleeping());
    assert!(bodies[flying].translation().z < start.z - 0.25);
    assert!(bodies[resting].is_sleeping());
}

#[test]
fn autonomous_awards_survive_disabled_and_direct_driver_handoffs() {
    use crate::competition::{AUTONOMOUS, DISABLED, DRIVER, Snapshot};
    for handoff in [DRIVER, DISABLED | AUTONOMOUS] {
        let mut world =
            PhysicsWorld::new(drivetrain(), "override_match", (0., -1.2, 0.), 1).unwrap();
        let awards = |world: &PhysicsWorld| {
            let score = world.evaluate_score().unwrap();
            (
                score.red_auton_bonus,
                score.blue_auton_bonus,
                score.red_awp,
                score.blue_awp,
            )
        };
        world.set_competition(Snapshot::from_flags(DISABLED | AUTONOMOUS));
        assert_eq!(awards(&world), (0, 0, false, false));
        world.set_competition(Snapshot::from_flags(AUTONOMOUS));
        let awarded = awards(&world);
        assert!(awarded.0 + awarded.1 > 0);
        for flags in [handoff, DRIVER, DISABLED, AUTONOMOUS, DRIVER] {
            world.set_competition(Snapshot::from_flags(flags));
            assert_eq!(awards(&world), awarded);
        }
    }
}

#[test]
fn released_toggle_slides_back_onto_the_nearby_face() {
    use ozton_game::{catalog::toggle, simulation::ToggleState};
    use rapier3d_f64::prelude::{Rotation, Vector};

    let (_, mut field) = FieldRegistry::resolve("override_match").unwrap();
    field.pieces.clear();
    let mut scene = world::PhysicsScene::new(&field, None);
    let robot = robot::RobotPhysics::default();
    let faces = [ToggleState::Blue, ToggleState::Red].into_iter().cycle();
    for ((spec, &handle), face) in field.toggles.iter().zip(&scene.toggles).zip(faces.clone()) {
        let axis = Vector::from(spec.hinge_axis);
        let slot = Vector::Z * toggle::RISE + Vector::Z.cross(axis) * toggle::RUN;
        let bar = &mut scene.sim.bodies[handle];
        // The stalled bar was 35° past a face with its axle 7.6 mm high.
        // Start just clear of the seat so gravity must bring it into contact.
        bar.set_translation(
            Vector::from(spec.center_m) + slot * (0.0077 / toggle::RISE),
            true,
        );
        let angle = face.angle();
        bar.set_rotation(
            Rotation::from_axis_angle(axis, angle + 35_f64.to_radians().copysign(angle)),
            true,
        );
    }
    for _ in 0..500 {
        scene.step(0.001, &robot, None);
    }
    for ((spec, &handle), face) in field.toggles.iter().zip(&scene.toggles).zip(faces) {
        let mut bar = spec.state();
        bar.update(spec, &scene.sim.bodies[handle]);
        assert!(
            (bar.angle_rad - face.angle()).abs().to_degrees() < 1.,
            "{bar:?}"
        );
        assert!(bar.angular_speed_radps.to_degrees().abs() < 1., "{bar:?}");
        assert!(
            Vector::from(bar.axle_offset_m).length() < CONTACT_TOLERANCE_M,
            "{bar:?}"
        );
    }
}
