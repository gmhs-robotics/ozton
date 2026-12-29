use super::*;

#[test]
fn loader_front_has_clearance_below_the_chute() {
    use rapier3d_f64::parry::query::Ray;

    let (_, field) = crate::simulation::field::FieldRegistry::resolve("override_match").unwrap();
    let mut world = PhysicsWorld::default();
    field.install_fixtures(&mut world, |builder, id, _| builder.user_data(id));
    for station in crate::override_game::LoaderId::ALL {
        let [x, y] = station.center_m();
        let incoming = |height| {
            let ray = Ray::new(Vector::new(x * 0.9, y, height), Vector::X * x.signum());
            world.colliders.iter().any(|(_, c)| {
                (OBSTACLE..GOAL).contains(&c.user_data)
                    && c.shape().intersects_ray(c.position(), &ray, x.abs() * 0.1)
            })
        };
        assert!(!incoming(0.02));
        assert!(incoming(0.20));
    }
}

#[test]
fn built_in_override_installs_solid_support_and_cad_obstacles() {
    let (_, field) = crate::simulation::field::FieldRegistry::resolve("override_match").unwrap();
    let mut world = PhysicsWorld::default();
    field.install_fixtures(&mut world, |builder, id, _| builder.user_data(id));
    let floors: Vec<_> = world
        .colliders
        .iter()
        .filter(|(_, c)| c.user_data == FLOOR)
        .collect();
    assert_eq!(floors.len(), 1);
    assert!(floors[0].1.shape().as_cuboid().is_some());
    assert_eq!(floors[0].1.compute_aabb().maxs.z, 0.);
    for (_, collider) in world.colliders.iter() {
        if (OBSTACLE..GOAL).contains(&collider.user_data) {
            assert!(collider.shape().as_trimesh().is_some());
        } else if (GOAL..TOGGLE_BASE).contains(&collider.user_data) {
            assert!(collider.shape().as_compound().is_some());
        }
    }
}

#[test]
fn stock_pieces_use_solid_compounds_with_physical_mass() {
    let (_, field) = crate::simulation::field::FieldRegistry::resolve("override_skills").unwrap();
    for piece in &field.pieces {
        let collider = piece.collider(&Default::default()).build();
        assert!(collider.shape().as_compound().is_some());
        let mass = collider.mass_properties();
        assert!((mass.mass() - piece.mass_kg).abs() < 1e-9);
        assert!(mass.principal_inertia().min_element() > 0.);
    }
}

#[test]
fn untouched_override_toggles_stay_on_their_initial_face() {
    let (_, field) = crate::simulation::field::FieldRegistry::resolve("override_match").unwrap();
    let mut world = PhysicsWorld::default();
    let handles = field.install_fixtures(&mut world, |builder, id, _| builder.user_data(id));
    world.integration_parameters.dt = 0.001;
    world.gravity = -9.81 * Vector::Z;
    for _ in 0..350 {
        world.step();
        for (spec, &handle) in field.toggles.iter().zip(&handles) {
            let mut bar = spec.state();
            bar.update(spec, &world.bodies[handle]);
            assert_eq!(bar.state, spec.initial_state, "{bar:?}");
        }
    }
}

#[test]
fn starting_pieces_touch_their_floor_cup_or_goal_support() {
    use ozton_rigid_body::CONTACT_TOLERANCE_M;
    use rapier3d_f64::parry::query::intersection_test;

    let (_, field) = crate::simulation::field::FieldRegistry::resolve("override_match").unwrap();
    let mut world = PhysicsWorld::default();
    field.install_fixtures(&mut world, |builder, id, _| builder.user_data(id));
    let fixture = |id| {
        world
            .colliders
            .iter()
            .find(|(_, c)| c.user_data == id)
            .unwrap()
            .1
    };
    let pieces: Vec<_> = field
        .pieces
        .iter()
        .map(|p| {
            p.collider(&Default::default())
                .position(pose(p.pos_m, p.quat_xyzw))
                .build()
        })
        .collect();
    let mut placed = 0;
    for (piece, shape) in field.pieces.iter().zip(&pieces) {
        let support = if let Some(i) = piece.nested_in {
            &pieces[i]
        } else if let Some(i) = field
            .goals
            .iter()
            .position(|g| piece.pos_m[..2] == g.center_m)
        {
            placed += 1;
            fixture(GOAL + i as u128)
        } else {
            fixture(FLOOR)
        };
        let intersects = |dz: f64| {
            let mut at = *shape.position();
            at.translation.z += dz;
            intersection_test(&at, shape.shape(), support.position(), support.shape())
                .unwrap()
                .intersecting
        };
        assert!(!intersects(CONTACT_TOLERANCE_M), "embedded {}", piece.id);
        assert!(intersects(-CONTACT_TOLERANCE_M), "floating {}", piece.id);
    }
    assert_eq!(placed, 5);
}

#[test]
fn loader_chute_preserves_cad_clearance() {
    use ozton_rigid_body::CONTACT_TOLERANCE_M;
    use rapier3d_f64::parry::query::Ray;

    use crate::catalog::loader;

    let chute = cad::LOADER_BODY.shape(Vector::ONE);
    let middle = Vector::Z * (loader::TOP / 2.);
    for (direction, clearance) in [
        (Vector::X, loader::HALF_WIDTH),
        (-Vector::X, loader::HALF_WIDTH),
        (Vector::Y, loader::X - loader::FRONT),
    ] {
        let ray = Ray::new(middle, direction);
        let hit = chute
            .cast_local_ray(&ray, clearance + loader::SHEET_THICKNESS, false)
            .unwrap();
        assert!((hit - clearance).abs() < CONTACT_TOLERANCE_M);
    }
}

#[test]
fn goal_housings_meet_their_bases_and_leave_the_bore_open() {
    use ozton_rigid_body::CONTACT_TOLERANCE_M;
    use rapier3d_f64::parry::query::Ray;

    let (_, field) = crate::simulation::field::FieldRegistry::resolve("override_match").unwrap();
    for goal in &field.goals {
        let collider = goal.stock_collider().build();
        let shape = collider.shape();
        let down = Ray::new(Vector::Z * goal.top_m, -Vector::Z);
        let depth = shape.cast_local_ray(&down, goal.top_m, false).unwrap();
        let base = goal.top_m - depth;
        assert!(base > goal.riser_m);
        let radius_at = |height| {
            shape
                .cast_local_ray(
                    &Ray::new(Vector::Z * height, Vector::X),
                    goal.housing_half_m,
                    false,
                )
                .unwrap()
        };
        let bottom = radius_at(base + CONTACT_TOLERANCE_M);
        let middle = radius_at((goal.top_m + base) / 2.);
        let lip = radius_at(goal.top_m - CONTACT_TOLERANCE_M);
        assert!(bottom > 0. && bottom < middle && middle < lip);
        assert!((lip - goal.opening_radius_m).abs() < 0.001, "{lip}");
    }
}
