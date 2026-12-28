use glam::DVec2;
use ozton_math::{
    geometry::{BodyDelta, Pose},
    localization::{mcl::ParticleConfig, range::Surface},
    qty,
};

use super::*;
use crate::{
    Config, Estimator, Fault, MAX_RANGES, MotionObservations, RangeObservation, RangeSensorConfig,
    Snapshot,
};

fn localizer() -> Result<Localizer<'static>, Fault> {
    let config = ParticleConfig::new()
        .with_particles(mcl::MAX_PARTICLES)
        .with_max_range_residual(qty!(0.1 m));
    let mut localizer = Localizer::new_owned(
        Config::new(Duration::from_secs(1), Estimator::Mcl(config), false),
        Pose::default(),
        vec![Surface::new(
            DVec2::new(-2.0, 1.0),
            DVec2::new(2.0, 1.0),
            qty!(1 m),
        )],
        vec![RangeSensorConfig::new(Pose::default())],
    )
    .ok_or(Fault::InvalidEstimate)?;
    assert!(matches!(
        tick(&mut localizer, 0, None),
        Err(Fault::Initializing)
    ));
    Ok(localizer)
}

fn tick(localizer: &mut Localizer<'_>, ms: u64, distance: Option<f64>) -> Result<Update, Fault> {
    let time = Duration::from_millis(ms);
    let observation = distance.map(|meters| RangeObservation {
        timestamp: time,
        distance: qty!((meters) m),
        confidence: 1.0,
        occluded: false,
    });
    localizer.update(
        Snapshot {
            time,
            ..Snapshot::default()
        },
        &[observation],
        MotionObservations::default(),
        |_, _| BodyDelta::default(),
    )
}

fn sample(sampler: &mut Sampler, update: &Update, localizer: &Localizer<'_>) {
    sampler.record(
        Frame {
            time: update.raw.time,
            sequence: 1,
        },
        update,
        localizer,
    );
}

#[test]
fn committed_posterior_then_rejected_prediction_at_robot_cadence() -> Result<(), Fault> {
    let mut localizer = localizer()?;
    let mut sampler = Sampler::default();
    let accepted = tick(&mut localizer, 10, Some(0.96))?;
    assert!(matches!(accepted.correction, Correction::Accepted));
    sample(&mut sampler, &accepted, &localizer);
    let cloud = mcl::decode(&sampler.bytes).ok_or(Fault::InvalidEstimate)?;
    assert_eq!(cloud.len(), mcl::MAX_PARTICLES);
    let mean = cloud.iter().fold(DVec2::ZERO, |mean, point| {
        mean + DVec2::new(f64::from(point.x_m), f64::from(point.y_m)) * f64::from(point.weight)
    });
    assert!(mean.distance(accepted.pose.position) < 1e-6);
    assert!(cloud.iter().any(|p| p.weight != cloud[0].weight));
    let early = tick(&mut localizer, 209, None)?;
    sample(&mut sampler, &early, &localizer);
    assert_eq!(sampler.last, Some(accepted.raw.time));
    let rejected = tick(&mut localizer, 210, Some(1.7))?;
    assert!(matches!(rejected.correction, Correction::Rejected));
    sample(&mut sampler, &rejected, &localizer);
    assert_eq!(sampler.last, Some(rejected.raw.time));
    let retained = mcl::decode(&sampler.bytes).ok_or(Fault::InvalidEstimate)?;
    // The accepted observation forced resampling. A rejected observation
    // must retain that uniformly weighted population, not the old posterior.
    assert!(
        retained
            .iter()
            .all(|p| p.weight == 1.0 / mcl::MAX_PARTICLES as f32)
    );
    localizer.set_corrections_enabled(false);
    sample(&mut sampler, &tick(&mut localizer, 410, None)?, &localizer);
    localizer.set_corrections_enabled(true);
    localizer.request_distance_reset();
    sample(&mut sampler, &tick(&mut localizer, 610, None)?, &localizer);
    assert!(localizer.set_estimator(Estimator::Odometry, false));
    sample(&mut sampler, &tick(&mut localizer, 810, None)?, &localizer);
    assert_eq!(sampler.last, Some(rejected.raw.time));
    Ok(())
}

#[test]
fn channel_controls_collection_before_allocation() -> Result<(), Fault> {
    let mut localizer = localizer()?;
    let mut telemetry = super::super::Telemetry::default();
    let update = tick(&mut localizer, 10, Some(0.96))?;
    telemetry.record(
        &update,
        &localizer,
        &[],
        &[None; MAX_RANGES],
        0,
        MotionObservations::default(),
    );
    if ozton_diagnostics::channel_enabled(mcl::KIND) {
        assert_eq!(telemetry.particles.last, Some(update.raw.time));
        assert!(mcl::decode(&telemetry.particles.bytes).is_some());
    } else {
        assert_eq!(telemetry.particles.last, None);
        assert_eq!(telemetry.particles.bytes.capacity(), 0);
    }
    Ok(())
}
