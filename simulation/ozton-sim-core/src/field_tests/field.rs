use super::*;
#[test]
fn physical_drops_share_stock_and_reset_cleanly() {
    let start = (0.9, 0., 0.);
    let mut w = PhysicsWorld::new(robot(), "match", start, 7).unwrap();
    let n = w.pieces.len();
    assert!(w.game_action("north_blue").is_err());
    w.set_competition(competition::AUTONOMOUS, None);
    assert!(w.game_action("north_blue").is_err());
    w.set_competition(competition::DRIVER, None);
    assert!(w.game_action("north_red").is_err());
    w.game_action("north_blue").unwrap();
    assert!(w.game_action("north_blue").is_err());
    let sc = w.evaluate_score(false).unwrap();
    assert!(
        sc.referee
            .actions
            .iter()
            .filter(|a| a.id.ends_with("blue"))
            .all(|a| a.remaining == 9)
    );
    w.game_action("south_yellow").unwrap();
    assert!(w.game_action("north_yellow").is_err());
    assert_eq!(w.pieces.len(), n + 2);
    let z = w.pieces[n].pos_m[2];
    w.step(0.01, false);
    assert!(w.pieces[n].pos_m[2] < z);
    assert!(w.pieces[n].pos_m[0] > 1.7);
    assert_eq!(details(&w.evaluate_score(false).unwrap()).placed_pins, 5);
    w.reset_world(start);
    assert_eq!(w.pieces.len(), n);
    w.set_competition(competition::DRIVER, None);
    w.game_action("south_yellow").unwrap();
}

#[test]
fn skills_only_uses_red_loaders_and_has_no_auton_awards() {
    let mut w = PhysicsWorld::new(robot(), "skills", (1., 0., 0.), 1).unwrap();
    w.set_competition(competition::AUTONOMOUS, None);
    assert!(w.game_action("south_yellow").is_err());
    w.game_action("north_blue").unwrap();
    assert!(w.pieces.last().unwrap().pos_m[0] < -1.7);
    let sc = w.evaluate_score(true).unwrap();
    assert_eq!(details(&sc).placed_pins, 0);
    assert_eq!((sc.red_auton_bonus, sc.blue_auton_bonus), (0, 0));
    assert_eq!(sc.mode, MatchMode::CodingSkills);
    w.set_competition(competition::DRIVER, None);
    w.set_competition(competition::DISABLED, None);
    assert_eq!(
        w.evaluate_score(false).unwrap().mode,
        MatchMode::DriverSkills
    );
    assert_eq!(sc.referee.actions.len(), 6);
    assert!(
        sc.referee
            .actions
            .iter()
            .all(|a| a.remaining == if a.id.ends_with("cup") { 7 } else { 3 })
    );
}

#[test]
fn collision_with_an_overhanging_finger_rotates_a_free_bar() {
    let mut world = strike(1.53, 0.22, [0., 3.0, 0.]);
    let (contact, angle, height) = observe_strike(&mut world);
    assert!(contact && angle > std::f64::consts::FRAC_PI_3);
    assert!(height > 0.008 && height < 0.013);
    assert_eq!(
        details(&world.evaluate_score(false).unwrap()).toggle_states[&world.toggles[0].quadrant],
        ToggleState::Red
    );
    assert!(world.toggles[1..].iter().all(|t| t.angle_rad.abs() < 1e-6));
}

#[test]
fn pressing_into_the_support_cannot_drive_the_axle_through_the_seat() {
    let mut world = strike(1.56, 0.27, [0., 0., -7.]);
    let (contact, angle, _) = observe_strike(&mut world);
    assert!(contact && angle < std::f64::consts::FRAC_PI_3);
    assert_eq!(
        details(&world.evaluate_score(false).unwrap()).toggle_states[&world.toggles[0].quadrant],
        ToggleState::Neutral
    );
}

fn strike(y: f64, height: f64, velocity: [f64; 3]) -> PhysicsWorld {
    let mut bot = robot();
    // Only the robot receives an impulse. The bar must lift through contact.
    bot.bodies[0].initial_pos_local_m[2] = 0.12;
    let mut finger = bot.bodies[0].colliders[0].clone();
    finger.shape = ColliderShape::Box {
        half_extents_m: [0.02, 0.01, 0.007],
    };
    finger.local_pos_m = [0., 0.224, height];
    bot.bodies[0].colliders.push(finger);
    let mut spec = OverrideCompetitionField.build_spec(MatchMode::HeadToHead);
    spec.pieces.clear();
    let mut world = PhysicsWorld::from_parts(
        bot,
        Box::new(OverrideCompetitionField),
        spec,
        (0., y, 0.),
        1,
    );

    assert!(world.toggles.iter().all(|t| t.angle_rad.abs() < 1e-6));
    let mass = world.robot.physics.mass_kg;
    world.apply_chassis_impulse_world(velocity.map(|v| mass * v));
    world
}

fn observe_strike(world: &mut PhysicsWorld) -> (bool, f64, f64) {
    let mut height = 0_f64;
    let mut contact = false;
    let mut angle = 0_f64;
    for _ in 0..250 {
        world.step(0.001, false);
        let t = &world.toggles[0];
        if t.touched_by_robot && !contact {
            world.visit_robot_contacts(|_, item, _| {
                contact |= matches!(item, crate::field::judging::Contact::Toggle(0));
            });
        }
        angle = angle.max(t.angle_rad.abs());
        height = height.max(t.axle_offset_m[2]);
    }
    (contact, angle, height)
}

#[test]
fn a_touched_or_rotating_bar_grants_no_ownership() {
    let mut w = PhysicsWorld::new(robot(), "match", (1., 0., 0.), 1).unwrap();
    let mut bar = w.toggles[0].clone();
    bar.state = ToggleState::Blue;
    bar.angle_rad = bar.state.angle();
    w.toggles[0] = bar;
    assert_eq!(w.evaluate_score(false).unwrap().blue_score, 10);
    w.toggles[0].touched_by_robot = true;
    assert_eq!(w.evaluate_score(false).unwrap().blue_score, 0);
    w.toggles[0].touched_by_robot = false;
    w.toggles[0].axle_offset_m[2] = 0.005;
    let score = w.evaluate_score(false).unwrap();
    assert_eq!(score.blue_score, 0);
    assert_eq!(
        details(&score).toggle_offsets_m[&w.toggles[0].quadrant][2],
        0.005
    );
    w.toggles[0].axle_offset_m[2] = 0.;
    w.toggles[0].axle_speed_mps = 0.2;
    assert_eq!(w.evaluate_score(false).unwrap().blue_score, 0);
    w.toggles[0].axle_speed_mps = 0.;
    w.toggles[0].angular_speed_radps = 1.;
    assert_eq!(w.evaluate_score(false).unwrap().blue_score, 0);
    w.toggles[0].angular_speed_radps = 0.;
    w.toggles[0].angle_rad -= 0.1;
    assert_eq!(w.evaluate_score(false).unwrap().blue_score, 0);
}

#[test]
fn solid_goal_and_loader_walls_produce_solver_contacts() {
    // Approach each west-side fixture from inside the field.
    for (x, y, rule) in [(-1.04, -0.5981, "SG9"), (-1.60, 1.44, "SG1c")] {
        let mut w = PhysicsWorld::new(robot(), "match", (x, y, 0.), 1).unwrap();
        w.step(0.001, true);
        w.set_competition(competition::DRIVER, None);
        let score = w.evaluate_score(false).unwrap();
        let finding = score
            .referee
            .findings
            .iter()
            .find(|r| r.rule == rule)
            .expect(rule);
        assert!(finding.mark.is_some());
        assert!(w.chassis.colliding);
    }
}
