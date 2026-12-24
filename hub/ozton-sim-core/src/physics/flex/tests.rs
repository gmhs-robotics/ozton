use super::{
    super::{
        contact_materials::{MaterialHooks, collider_material},
        world::G,
    },
    *,
};
use crate::{ContactMaterial, components::wheel::FlexWheel};

const R: f64 = 0.0254;
const WIDTH: f64 = 0.0127;

fn web(shore_a: u8) -> Tread {
    FlexWheel {
        shore_a,
        rubber_volume_m3: Some(1.3e-5),
    }
    .tread(R, WIDTH)
}

#[test]
fn flex_pair_shares_load_and_stops_at_the_hubs() {
    let soft = web(30);
    let hard = web(60);
    let pair = compress((soft, 1.), Some((hard, 1.)), 0.004).unwrap();
    assert!(pair.x > pair.y);
    assert!((pair.x + pair.y - 0.004).abs() < 1e-10);
    assert!((soft.response(pair.x).0 - hard.response(pair.y).0).abs() < 0.001);
    let bottom = compress((soft, 1.), None, R).unwrap();
    assert_eq!(bottom.x, soft.stroke);
    assert!(compress((soft, 0.), None, R).is_none());
    assert!(compress((soft, 1e-6), None, R).unwrap().force < 0.001);
}

fn step(sim: &mut PhysicsWorld, treads: &mut Treads) {
    sim.step_with_events(&MaterialHooks(treads, &Default::default()), &());
    treads.solve(sim, sim.integration_parameters.dt);
}

fn settle(shore_a: u8, mass: f64) -> f64 {
    let mut sim = PhysicsWorld {
        gravity: -Vector::Z * G,
        integration_parameters: crate::physics::world::integration_parameters(),
        ..Default::default()
    };
    sim.insert_collider(
        collider_material(
            ColliderBuilder::cuboid(1., 1., 0.1).translation(-Vector::Z * 0.1),
            1,
            ContactMaterial::ACETAL,
            false,
        ),
        None,
    );
    let (h, c) = sim.insert(
        RigidBodyBuilder::dynamic()
            .translation(Vector::Z * R)
            .additional_mass(mass)
            .lock_rotations()
            .can_sleep(false),
        collider_material(
            ColliderBuilder::cylinder(WIDTH / 2., R)
                .density(0.)
                .restitution(0.1),
            2,
            ContactMaterial::TRACTION_RUBBER,
            false,
        ),
    );
    let mut treads = Treads::default();
    let tread = web(shore_a);
    treads.insert(c, vec!["test".into()], tread, Default::default());
    for _ in 0..500 {
        step(&mut sim, &mut treads);
    }
    let depth = R - sim.bodies[h].translation().z;
    let patch = &treads.patches(&sim, h)[0];
    assert!((f64::from(patch.compression_m) - depth).abs() < 1e-5);
    assert!(
        (tread.response(depth).0 - mass * G).abs() < mass * G * 0.03,
        "depth {depth}, force {}",
        tread.response(depth).0
    );
    sim.bodies[h].set_translation(Vector::Z * 2. * R, true);
    step(&mut sim, &mut treads);
    assert!(treads.patches(&sim, h).is_empty());
    depth
}

#[test]
fn loaded_flex_wheel_settles_by_weight_and_hardness_then_recovers() {
    let soft = settle(30, 0.5);
    assert!(soft > settle(60, 0.5));
    assert!(soft < settle(30, 1.));
}

#[test]
fn spinning_flex_tread_transfers_tangential_momentum_in_both_directions() {
    for direction in [-1., 1.] {
        let mut sim = PhysicsWorld {
            gravity: Vector::ZERO,
            integration_parameters: crate::physics::world::integration_parameters(),
            ..Default::default()
        };
        let (_, c) = sim.insert(
            RigidBodyBuilder::kinematic_velocity_based().angvel(Vector::Y * direction * 50.),
            collider_material(
                ColliderBuilder::cylinder(WIDTH / 2., R),
                1,
                ContactMaterial::TRACTION_RUBBER,
                false,
            ),
        );
        let (piece, _) = sim.insert(
            RigidBodyBuilder::dynamic().translation(Vector::Z * (2. * R - 0.001)),
            collider_material(ColliderBuilder::ball(R), 2, ContactMaterial::ACETAL, false),
        );
        let mut treads = Treads::default();
        treads.insert(c, vec!["roller".into()], web(30), Default::default());
        step(&mut sim, &mut treads);
        let v = sim.bodies[piece].linvel();
        assert!(v.x * direction > 0. && v.z > 0., "{v:?}");
    }
}
