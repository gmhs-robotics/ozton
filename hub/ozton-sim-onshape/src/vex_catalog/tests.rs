use ozton_sim_core::spec::INCH_M;

use super::*;

#[test]
fn recognizes_28002a_motors_wheels_and_gears() {
    assert_eq!(
        recognize("V5 Smart Motor (5.5W) (276-4842) <1>", "", None),
        Component::Motor(MotorGearset::Exp)
    );
    assert_eq!(
        recognize(
            "V5 Smart Motor\u{200e}\u{200f}\u{200f}\u{200e} \u{200e}(18:1)\u{200f}\u{200f}\u{200e} \u{200e}(276-4840) <1>",
            "",
            None
        ),
        Component::Motor(MotorGearset::Green)
    );
    assert_eq!(
        recognize(
            "2.75\" Anti-Static Omni-Directional Wheel (220mm Travel) (276-8106) <1>",
            "",
            None
        ),
        Component::Wheel(WheelSurfaceKind::Omni, 1.375 * INCH_M)
    );
    assert_eq!(
        recognize("48T High Strength Gear V2 (276-7573) <1>", "", None),
        Component::Gear(GearSeries::HighStrengthV2, 48)
    );
    assert_eq!(
        recognize(
            "High Strength Shaft Adapter, #8 Round Bore, 1/2 Long (276-8034) <1>",
            "",
            None
        ),
        Component::Unknown
    );
}

#[test]
fn part_numbers_select_each_family_without_a_descriptive_name() {
    use ozton_sim_core::components::mechanical::{gears, wheels};
    for &size in wheels::omni::SIZES.iter().chain(wheels::traction::SIZES) {
        assert_eq!(
            recognize("Drive", size.sku, None),
            Component::Wheel(size.kind, size.radius_m)
        );
        assert_eq!(wheel_by_sku(size.sku, ""), Some(size));
    }
    for (sizes, series) in [
        (gears::hs_v2::SIZES, GearSeries::HighStrengthV2),
        (gears::hs::SIZES, GearSeries::HighStrength),
        (gears::standard::SIZES, GearSeries::LowStrength),
    ] {
        for &(id, teeth) in sizes {
            assert_eq!(recognize("Drive", id, None), Component::Gear(series, teeth));
        }
    }
    assert_eq!(
        recognize("Shaft adapter", "276-9044", None),
        Component::Unknown
    );
    assert_eq!(recognize("Drive", "276-90441", None), Component::Unknown);
    assert_eq!(
        recognize("Drive", "276-9044-000", None),
        Component::Wheel(WheelSurfaceKind::Omni, INCH_M)
    );
    for name in ["2-inch Mecanum Wheel", "24T Bevel Gear", "Worm Wheel"] {
        assert_eq!(recognize(name, "", None), Component::Unknown);
    }
    assert_eq!(
        recognize("60T High Strength Gear V2", "", None),
        Component::Gear(GearSeries::HighStrengthV2, 60)
    );
    assert_eq!(
        recognize("2-3/4 inch Omni", "", None),
        Component::Wheel(WheelSurfaceKind::Omni, 1.375 * INCH_M)
    );
    assert_eq!(
        recognize("Custom 3.5 inch Traction Wheel", "", None),
        Component::Wheel(WheelSurfaceKind::Traction, 1.75 * INCH_M)
    );
    assert_eq!(
        recognize("36T Gear", "", None),
        Component::Gear(GearSeries::LowStrength, 36)
    );
    assert_eq!(
        recognize("3.25\" Anti-Static Wheel", "", None),
        Component::Wheel(WheelSurfaceKind::Traction, 1.625 * INCH_M)
    );
}

#[test]
fn wheel_diameter_distinguishes_inches_from_an_intake_label() {
    for label in [
        "12 Intake Wheels 3-1/2 in",
        "3½-inch traction wheel",
        "3 1/2″ omni wheel",
    ] {
        let Component::Wheel(_, radius) = recognize(label, "", None) else {
            panic!("expected a wheel for {label}");
        };
        assert_eq!(radius, 1.75 * INCH_M);
    }
}
