use super::*;

#[test]
fn measured_roller_bank_is_per_wheel_and_rebuilt_on_reset() {
    use crate::components::wheel::{Wheel, omni::Rollers};
    let profile = Wheel {
        rollers: Some(Rollers {
            count: 12,
            radius_m: 0.005,
            inertia_kg_m2: 1e-8,
        }),
        ..Default::default()
    };
    let mut spec = build_geared_drivetrain(WheelSurfaceKind::Omni, BatteryModelSpec::default());
    spec.components
        .wheels
        .insert("left_front_body".into(), profile);
    let mut solid =
        build_geared_drivetrain(WheelSurfaceKind::Traction, BatteryModelSpec::default());
    solid.components.wheels = spec.components.wheels.clone();
    assert!(solid.validate().is_err());
    let start = (0., 0., 0.);
    let mut w = PhysicsWorld::new(spec, "empty", start, 2).unwrap();
    let push = |w: &mut PhysicsWorld| {
        assert_eq!(
            w.robot_physics
                .wheel_colliders
                .iter()
                .filter(|e| e.rollers.is_some())
                .count(),
            1
        );
        w.step(0.08, true);
        w.apply_chassis_impulse_world([0.3, 0., 0.]);
        w.step(0.04, false);
        w.chassis.x_m
    };
    let first = push(&mut w);
    assert!(first > 0.);
    w.reset_world(start);
    assert_eq!(push(&mut w), first);
}
