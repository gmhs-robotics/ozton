use ozton_math::{
    localization::observation::{DisplacementObservation, Measurement, Observation},
    qty,
};

use super::*;

#[test]
fn tracking_precedes_registration_and_respects_pause() {
    let loc = Localization::builder()
        .build(&ObservationLayout::default())
        .unwrap();
    assert!(loc.is_active());
    assert!(!loc.pose_trusted());
    for (ms, travel) in [(10, 0.), (20, 0.01)] {
        let time = Duration::from_millis(ms);
        let observations = [Observation {
            time,
            source: 0,
            measurement: Measurement::Displacement(DisplacementObservation::Differential(
                [Some(qty!((travel) m)); 2],
            )),
        }];
        loc.update(
            SensorSample {
                time,
                observations: &observations,
            },
            Some(qty!(300 mm)),
        )
        .unwrap();
    }
    assert!((loc.pose().unwrap().position.y - 0.01).abs() < 1e-8);
    assert!(!loc.pose_trusted());
    loc.pause();
    assert!(!loc.is_active());
    assert!(loc.pose().is_none());
    let start = Pose::new(DVec2::Y, qty!(90 deg));
    loc.set_pose(start).unwrap();
    assert!(loc.is_active() && loc.pose_trusted());
    assert_eq!(loc.pose().unwrap().position, start.position);
}
