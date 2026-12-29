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
fn built_in_override_installs_cad_for_every_solid_field_part() {
    let (_, field) = crate::simulation::field::FieldRegistry::resolve("override_match").unwrap();
    let mut world = PhysicsWorld::default();
    field.install_fixtures(&mut world, |builder, id, _| builder.user_data(id));
    assert!(
        world
            .colliders
            .iter()
            .all(|(_, c)| c.shape().as_trimesh().is_some())
    );
    assert!(world.colliders.iter().any(|(_, c)| c.user_data == FLOOR));
    for piece in &field.pieces {
        let collider = piece.collider(&Default::default()).build();
        assert!(collider.shape().as_trimesh().is_some());
        let mass = collider.mass_properties();
        assert!((mass.mass() - piece.mass_kg).abs() < 1e-9);
        assert!(mass.principal_inertia().min_element() > 0.);
    }
}
