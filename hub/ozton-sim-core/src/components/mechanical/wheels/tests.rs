use std::f64::consts::{FRAC_PI_2, TAU};

use omni::{RollerBank, Rollers};

use super::*;

#[test]
fn same_diameter_does_not_imply_same_mass_or_surface() {
    let omni = WheelSize::by_sku("276-8107").unwrap();
    let tread = WheelSize::by_sku("276-8103").unwrap();
    let legacy = WheelSize::by_sku("276-1497").unwrap();
    assert_eq!(omni.radius_m, 0.0508);
    assert_eq!(tread.radius_m, legacy.radius_m);
    assert_eq!(
        [omni.mass_kg, tread.mass_kg, legacy.mass_kg],
        [0.105, 0.074, 0.090]
    );
    assert_eq!(WheelSize::nominal(tread.kind, tread.radius_m), Some(tread));
    assert_eq!(WheelSize::nominal(omni.kind, tread.radius_m), Some(omni));
    assert!(WheelSize::nominal(omni.kind, 0.041).is_none());
}

fn patch(v: f64) -> Contact {
    Contact {
        kind: WheelSurfaceKind::Omni,
        peak: None,
        lateral: Some(0.),
        normal_impulse: 1.,
        surface_cap: f64::INFINITY,
        long_slip: 0.,
        lateral_slip: v,
        inv_mass_long: 1.,
        inv_mass_lateral: 1.,
        inv_mass_hub: 1.,
        hub_speed: 0.,
        fixed_surface: true,
    }
}

#[test]
fn only_the_loaded_roller_spins_up_and_it_coasts_between_contacts() {
    // Synthetic 10 g effective mass. No bearing resistance during contact.
    let mut bank = RollerBank::new(Rollers {
        count: 4,
        radius_m: 0.01,
        inertia_kg_m2: 1e-6,
    });
    let impulse = |bank: &mut RollerBank, angle, speed| {
        Wheel::default().impulses(
            patch(speed),
            &PhysicsParams::default(),
            0.001,
            Some(bank.contact(angle)),
        )[1]
    };
    let first = impulse(&mut bank, 0., 1.);
    assert!((first + 0.01 / 1.01).abs() < 1e-12);
    let rolling = 1. + first;
    assert!(impulse(&mut bank, TAU, rolling).abs() < 1e-12);
    assert_eq!(impulse(&mut bank, -FRAC_PI_2, 1.), first);
    bank.coast(0.1, 0.1);
    let coast = impulse(&mut bank, 0., rolling);
    assert!(first < coast && coast < 0.);
}

#[test]
fn no_normal_load_means_no_roller_drive_or_braking() {
    let mut bank = RollerBank::new(Rollers {
        count: 4,
        radius_m: 0.01,
        inertia_kg_m2: 1e-6,
    });
    for roller in [None, Some(bank.contact(0.))] {
        let c = Contact {
            normal_impulse: 0.,
            ..patch(1.)
        };
        assert_eq!(
            Wheel::default().impulses(c, &PhysicsParams::default(), 0.001, roller),
            [0., 0.]
        );
    }
}
