use std::path::Path;

use ozton_sim_core::{RobotCadBundle, components::wheel::FlexWheel};

#[test]
fn legacy_untagged_wheels_support_independent_hardness_overrides() {
    let project = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/drivetrain-28002a");
    let mut bundle = RobotCadBundle::load_from_project(&project).unwrap();
    let wheels = &mut bundle.constraints.wheels;
    wheels[0].name = "Roller / Flex Wheel 30A".into();
    wheels[1].name = "Roller / Compression Wheel 40A".into();
    let volume = Some(0.000013);
    wheels[0].rubber_volume_m3 = volume;
    let first = FlexWheel::key(&wheels[0].occurrence);
    let second = FlexWheel::key(&wheels[1].occurrence);
    let profiles = bundle.compile().unwrap().components.flex_wheels;
    assert_eq!(profiles.len(), 2);
    assert_eq!(profiles[&first].shore_a, 30);
    assert_eq!(profiles[&second].shore_a, 40);
    let overrides = &mut bundle.overrides.components.flex_wheels;
    overrides.insert(
        first.clone(),
        FlexWheel {
            shore_a: 60,
            rubber_volume_m3: None,
        },
    );
    let updated = bundle.compile().unwrap().components.flex_wheels;
    assert_eq!(updated[&first].shore_a, 60);
    assert_eq!(updated[&first].rubber_volume_m3, volume);
    assert_eq!(updated[&second], profiles[&second]);
    bundle
        .overrides
        .components
        .flex_wheels
        .get_mut(&first)
        .unwrap()
        .shore_a = 0;
    assert!(bundle.compile().is_err());
    bundle.overrides.components.flex_wheels.remove(&first);
    assert_eq!(bundle.compile().unwrap().components.flex_wheels, profiles);
    let body = bundle
        .constraints
        .bodies
        .iter_mut()
        .find(|b| b.id == bundle.constraints.wheels[0].body_id)
        .unwrap();
    body.colliders.push(body.colliders[0].clone());
    assert!(bundle.compile().is_err(), "ambiguous binding");
}
