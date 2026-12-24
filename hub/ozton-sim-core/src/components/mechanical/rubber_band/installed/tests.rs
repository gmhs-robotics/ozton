use super::*;
use crate::components::mechanical::rubber_band::{RubberBandModel, RubberBandSpec, TensionSample};

fn install(spacing: f64, dynamic: bool) -> (PhysicsWorld, InstalledBand, [RigidBodyHandle; 2]) {
    let mut sim = PhysicsWorld {
        gravity: Vector::ZERO,
        integration_parameters: IntegrationParameters {
            dt: 0.001,
            ..Default::default()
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
