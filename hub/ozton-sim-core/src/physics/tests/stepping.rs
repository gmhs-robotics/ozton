use super::*;

#[test]
fn firmware_tick_runs_one_collision_pass_and_long_steps_stay_bounded() {
    let spec = build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());
    let mut world = PhysicsWorld::new(spec, "empty", (0., 0., 0.), 42).unwrap();
    for (elapsed, expected_dt) in [(0.001, 0.001), (0.004, 0.001), (0.0005, 0.0005)] {
        let start = world.sim_time_s;
        world.step(elapsed, false);
        assert_eq!(world.engine.sim.integration_parameters.dt, expected_dt);
        assert!((world.sim_time_s - start - elapsed).abs() < 1e-12);
    }
}

#[test]
fn part_scale_prunes_separated_pairs_and_preserves_contact_distances() {
    use rapier3d_f64::prelude::{ColliderBuilder, RigidBodyBuilder, Vector};

    let parameters = super::super::world::integration_parameters();
    assert_eq!(parameters.prediction_distance(), 0.002);
    assert_eq!(
        parameters.allowed_linear_error(),
        super::super::CONTACT_TOLERANCE_M
    );
    let mut sim = rapier3d_f64::prelude::PhysicsWorld {
        gravity: Vector::ZERO,
        integration_parameters: parameters,
        ..Default::default()
    };
    sim.insert(RigidBodyBuilder::fixed(), ColliderBuilder::ball(0.01));
    let (body, _) = sim.insert(
        RigidBodyBuilder::dynamic().translation(Vector::X * 0.15),
        ColliderBuilder::ball(0.01),
    );
    sim.step();
    // A 20 mm gap should stay out of the narrow phase even after motion.
    sim.bodies[body].set_translation(Vector::X * 0.04, true);
    sim.step();
    assert!(sim.narrow_phase.contact_pairs().next().is_none());
    sim.bodies[body].set_translation(Vector::X * 0.019, true);
    sim.step();
    assert!(
        sim.narrow_phase
            .contact_pairs()
            .any(|pair| pair.has_any_active_contact())
    );
}
