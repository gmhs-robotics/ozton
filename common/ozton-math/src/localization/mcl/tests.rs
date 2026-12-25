use super::{Beam, BeamQuality, DVec2, ParticleConfig, ParticleFilter, Pose, Surface};
use crate::qty;

#[test]
fn explicit_default_quality_matches_position_update() {
    let config = ParticleConfig::default();
    let mut implicit = ParticleFilter::new(Pose::default(), config).unwrap();
    let mut explicit = implicit.clone();
    let beams = [Beam {
        mount: Pose::default(),
        distance: qty!(1.0 m),
        max_range: qty!(2.0 m),
        surface_mask: 1,
    }];
    let map = [Surface::new(
        DVec2::new(-1.0, 1.0),
        DVec2::new(1.0, 1.0),
        qty!(0.3 m),
    )];
    let quality = [BeamQuality {
        min_range: qty!(0.0 m),
        sigma: config.range_sigma,
    }];
    let heading = qty!(0.1 rad);
    let a = implicit.observe_position(&beams, &map, heading).unwrap();
    let b = explicit
        .observe_position_with_quality(&beams, &quality, &map, heading)
        .unwrap();
    assert_eq!(a.pose, b.pose);
    assert_eq!(a.standard_deviation, b.standard_deviation);
    assert_eq!(implicit.last_used_beams(), 1);
    assert_eq!(explicit.last_used_beams(), 1);

    let before = explicit.particles.clone();
    assert!(
        explicit
            .observe_position_with_quality(&beams, &[], &map, qty!(0.2 rad))
            .is_none()
    );
    assert_eq!(explicit.last_used_beams(), 0);
    for (old, current) in before.iter().zip(&explicit.particles) {
        assert_eq!(old.pose, current.pose);
        assert_eq!(old.weight, current.weight);
    }
}
