use super::*;
use crate::components::mechanical::rubber_band::{RubberBandModel, RubberBandSpec, TensionSample};

fn install(spacing: f64, dynamic: bool) -> (PhysicsWorld, InstalledBand, [RigidBodyHandle; 2]) {
    install_with_obstacle(spacing, dynamic, None)
}

fn install_with_obstacle(
    spacing: f64,
    dynamic: bool,
    obstacle: Option<ColliderBuilder>,
) -> (PhysicsWorld, InstalledBand, [RigidBodyHandle; 2]) {
    let mut sim = PhysicsWorld {
        gravity: Vector::ZERO,
        integration_parameters: IntegrationParameters {
            dt: 0.0005,
            ..crate::physics::world::integration_parameters()
        },
        ..Default::default()
    };
    let mounts = [-spacing / 2.0, spacing / 2.0].map(|y| {
        let builder = if dynamic {
            RigidBodyBuilder::dynamic().additional_mass(0.2)
        } else {
            RigidBodyBuilder::fixed()
        };
        sim.insert_body(builder.translation(Vector::Y * y))
    });
    let mut band = RubberBand::from_spec(
        ["a".into(), "b".into()],
        RubberBandSpec::new(RubberBandModel::OfficeDepot64Crepe, 1, 1),
    );
    band.tension_curve = vec![
        TensionSample {
            spacing_m: 0.1,
            tension_n: 0.0,
        },
        TensionSample {
            spacing_m: 0.2,
            tension_n: 10.0,
        },
    ];
    let collider = ColliderBuilder::ball(band.loop_geometry().radius_m);
    if let Some(obstacle) = obstacle {
        let peg = sim.insert_body(RigidBodyBuilder::fixed().translation(Vector::Z * -0.005));
        sim.insert_collider(obstacle, Some(peg));
    }
    let band = InstalledBand::new(
        &band,
        mounts.map(|body| (body, Vector::ZERO)),
        collider,
        &mut sim,
    );
    (sim, band, mounts)
}

#[test]
fn slack_loop_sags_without_pulling_the_mounts_together() {
    let (mut sim, band, mounts) = install(0.06, true);
    let soft = sim.soft_bodies.get(band.handle).unwrap();
    let points: Vec<_> = soft.particle_positions().collect();
    assert_eq!(points.len(), 2 * SPAN_POINTS);
    assert!((span_length(points[..SPAN_POINTS].iter().copied()) - 0.1).abs() < 1e-8);
    assert!(points[SPAN_SEGMENTS / 2].z < -0.025);
    for (i, ends) in [[0, points.len() - 1], [SPAN_SEGMENTS, SPAN_POINTS]]
        .into_iter()
        .enumerate()
    {
        assert_eq!(
            (points[ends[0]] + points[ends[1]]) / 2.0,
            sim.bodies[mounts[i]].translation()
        );
    }
    for _ in 0..50 {
        band.update_elasticity(&mut sim.soft_bodies);
        sim.step();
    }
    assert!(
        mounts
            .iter()
            .all(|&body| sim.bodies[body].linvel().length() < 0.005)
    );
}

#[test]
fn stretched_loop_pulls_both_mounts_inward() {
    let (mut sim, band, mounts) = install(0.18, true);
    for _ in 0..20 {
        band.update_elasticity(&mut sim.soft_bodies);
        sim.step();
    }
    let [left, right] = mounts.map(|body| sim.bodies[body].linvel().y);
    assert!(left > 0.1 && right < -0.1, "left {left}, right {right}");
    assert!((left + right).abs() < 1e-5);
}

#[test]
fn object_contacts_the_free_spans() {
    let (mut sim, band, _) = install(0.18, false);
    let ball = sim.insert_body(
        RigidBodyBuilder::dynamic()
            .translation(Vector::Z * 0.025)
            .linvel(-Vector::Z * 0.5)
            .additional_mass(0.01),
    );
    sim.insert_collider(ColliderBuilder::ball(0.012).density(0.0), Some(ball));
    let mut max_deflection: f64 = 0.0;
    for _ in 0..60 {
        band.update_elasticity(&mut sim.soft_bodies);
        sim.step();
        let soft = sim.soft_bodies.get(band.handle).unwrap();
        max_deflection =
            max_deflection.max(-soft.particle_positions().nth(SPAN_SEGMENTS / 2).unwrap().z);
    }
    assert!(max_deflection > 0.0001, "deflection {max_deflection}");
    assert!(sim.bodies[ball].translation().z > 0.005);
}

#[test]
fn installed_loop_wraps_a_peg_and_takes_up_slack() {
    const PEG_RADIUS_M: f64 = 0.036;
    let (mut sim, band, mounts) = install_with_obstacle(
        0.09,
        true,
        Some(ColliderBuilder::capsule_x(0.05, PEG_RADIUS_M)),
    );
    for _ in 0..20 {
        let points: Vec<_> = sim
            .soft_bodies
            .get(band.handle)
            .unwrap()
            .particle_positions()
            .collect();
        for span in points.as_chunks::<SPAN_POINTS>().0 {
            assert!(span_length(span.iter().copied()) > band.rest_span_m);
            for pair in span.windows(2) {
                // The peg runs along X, past both sides of the band.
                let radial = |point: Vector| Vector::new(0.0, point.y, point.z + 0.005);
                let start = radial(pair[0]);
                let edge = radial(pair[1]) - start;
                let closest =
                    start + edge * (-start.dot(edge) / edge.length_squared()).clamp(0.0, 1.0);
                assert!(
                    closest.length() > PEG_RADIUS_M - 0.001,
                    "edge inside peg at {closest}"
                );
            }
        }
        band.update_elasticity(&mut sim.soft_bodies);
        sim.step();
    }
    let [left, right] = mounts.map(|body| sim.bodies[body].linvel().y);
    assert!(left > 0.025 && right < -0.025, "left {left}, right {right}");
}

#[test]
fn moving_peg_takes_up_then_releases_slack() {
    let (mut sim, band, _) = install(0.09, false);
    let peg =
        sim.insert_body(RigidBodyBuilder::kinematic_position_based().translation(Vector::Z * 0.03));
    sim.insert_collider(ColliderBuilder::capsule_x(0.05, 0.012), Some(peg));
    let advance = |sim: &mut PhysicsWorld, z| {
        sim.bodies[peg].set_next_kinematic_translation(Vector::Z * z);
        band.update_elasticity(&mut sim.soft_bodies);
        sim.step();
    };
    let lengths = |sim: &PhysicsWorld| {
        let soft = sim.soft_bodies.get(band.handle).unwrap();
        [
            span_length(soft.particle_positions().take(SPAN_POINTS)),
            span_length(soft.particle_positions().skip(SPAN_POINTS)),
        ]
    };
    for i in 1..=160 {
        advance(&mut sim, 0.03 - 0.0005 * f64::from(i));
    }
    for _ in 0..40 {
        advance(&mut sim, -0.05);
    }
    let wrapped = lengths(&sim);
    assert!(
        wrapped
            .iter()
            .all(|length| *length > band.rest_span_m + 0.025),
        "{wrapped:?}"
    );
    for i in 1..=160 {
        advance(&mut sim, -0.05 + 0.0005 * f64::from(i));
    }
    for _ in 0..100 {
        advance(&mut sim, 0.03);
    }
    let released = lengths(&sim);
    assert!(
        released
            .iter()
            .all(|length| *length < band.rest_span_m + 0.002),
        "{released:?}"
    );
}
