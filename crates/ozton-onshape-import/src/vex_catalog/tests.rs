use super::{CadSensorKind, Component, component_from_label, passive_kind, resolve};

#[test]
fn passive_parts_do_not_acquire_dynamics_from_products_they_fit() {
    for (label, expected) in [
        (
            "Flex Wheel w/ Inserts / VersaHex 217-8004 modified - 1/4 in square - 0.0625 in lip <2>",
            "VersaHex adapter",
        ),
        ("2\" Flex Wheel Hub", "Wheel hub"),
        (
            "11W Motor / High Strength Gear Shaft Insert (276-3881)",
            "Gear insert",
        ),
        ("High Strength Free Spinning Gear Insert", "Gear insert"),
        (
            "High Strength Shaft Adapter, #8 Round Bore, 1/2 Long",
            "Shaft adapter",
        ),
        ("Shaft_Insert", "Shaft insert"),
        ("36T High Strength Sprocket (276-3880)", "Sprocket"),
        ("12T chain sprocket", "Sprocket"),
        (
            "35\u{200e}\u{200f} Link High Strength Chain (276-2172)",
            "Chain",
        ),
        (
            "High Strength Clamping Shaft Collar (276-6101)",
            "Shaft collar",
        ),
        ("SHAFT-\u{200e}COLLAR", "Shaft collar"),
        ("Shaft Spacer", "Spacer"),
        ("Pillow Block Bearing", "Bearing"),
        ("#8-32 Nylock Nut", "Nut"),
        ("1-Post Hex Nut Retainer (276-6482)", "Retainer"),
        ("#8-32 x 1/2\" Star Drive Screw", "Screw"),
        ("1 x 1 x 15 Aluminum Angle", "Angle"),
        ("Alignment Bracket Half", "Bracket"),
        ("V5 Robot Radio Mount", "Mount"),
        ("V5 Battery Clip", "Battery clip"),
        ("276-8235", "Shaft adapter"),
        ("217-8004", "VersaHex adapter"),
    ] {
        assert_eq!(passive_kind(label), Some(expected), "{label}");
        assert_eq!(component_from_label(label), Component::Unknown, "{label}");
    }
    assert_eq!(resolve("36T gear", "276-3880", None).0, Component::Unknown);
    assert_eq!(
        resolve("Flex Wheel", "217-8004", Some([0.02; 3])).0,
        Component::Unknown
    );
}

#[test]
fn feature_names_require_local_evidence() {
    let assembly = "Chassis / #8-32 Standoff with Shaft Collars <2>";
    for leaf in ["Cut-Extrude2 <1>", "Cut-Extrude2 <2> / Cut-Extrude2"] {
        assert_eq!(
            passive_kind(&format!("{assembly} / {leaf}")),
            Some("Shaft collar")
        );
    }
    assert_eq!(
        passive_kind(&format!("{assembly} / 1\" Long #8-32 Standoff")),
        Some("Standoff")
    );
    for label in [
        "Cut-Extrude2",
        "11W Motor / Cut-Extrude2",
        "Shaft Collar / Other / Cut-Extrude2",
        "Wheel + Gear / NONE",
        "Part 1",
        "chainring",
        "screwdriver",
        "217-80040",
    ] {
        assert_eq!(passive_kind(label), None, "{label}");
        assert_eq!(component_from_label(label), Component::Unknown, "{label}");
    }
}

#[test]
fn real_devices_and_mechanical_components_keep_their_identity() {
    use Component::*;
    assert_eq!(
        component_from_label("V5 Robot Radio (276-4831)"),
        Sensor(CadSensorKind::Radio)
    );
    assert!(matches!(
        component_from_label("V5 Smart Motor (6:1) (276-4840)"),
        Motor(_)
    ));
    assert!(matches!(
        component_from_label("Flex Wheel w/ Inserts / 2\" 30A Straight Flex Wheel (217-6353)"),
        Wheel(..)
    ));
    assert!(matches!(
        component_from_label("Wheel + Gear / 36T High Strength Gear (276-7747)"),
        Gear(_, 36)
    ));
    assert_eq!(
        component_from_label("1 x 2 x 1 x 30 Aluminum C-Channel (276-2289)"),
        Channel
    );
    assert_eq!(
        component_from_label("3.16\" Standard Shaft (276-1149)"),
        Shaft
    );
    assert_eq!(resolve("Cut stock", "276-7465", None).0, Shaft);
    assert_eq!(component_from_label("276-2289"), Channel);
}

#[test]
fn nested_collar_uses_hardware_density_unless_material_is_explicit() {
    use ozton_robot_model::vex_specs::MaterialKind;

    use crate::{OnshapeAssembly, mass::classify_material, traversal::traverse};
    let doc: OnshapeAssembly = serde_json::from_value(serde_json::json!({
        "rootAssembly": {"instances": [{
            "id": "post", "type": "Assembly", "elementId": "sub",
            "name": "#8-32 Standoff with Shaft Collars <2>"
        }]},
        "subAssemblies": [{"elementId": "sub", "instances": [
            {"id": "c1", "name": "Cut-Extrude2 <1>"},
            {"id": "c2", "name": "Cut-Extrude2 <2>", "material": "Nylon"},
            {"id": "s", "name": "Standoff (276-2013)"}
        ]}]
    }))
    .unwrap();
    let scene = traverse(&doc, &[]).unwrap();
    assert_eq!(classify_material(&scene.parts[0]).0, MaterialKind::STEEL);
    assert_eq!(classify_material(&scene.parts[1]).0, MaterialKind::NYLON);
    assert_eq!(
        classify_material(&scene.parts[2]).0,
        MaterialKind::ALUMINUM6061
    );
}

#[test]
fn reused_collars_retain_identity_outside_the_standoff() {
    let bytes = std::fs::read(
        std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad/meshes.glb"),
    )
    .unwrap();
    let meshes = crate::geometry::decode_gltf(&bytes).unwrap();
    assert_eq!(
        meshes
            .iter()
            .filter(|mesh| mesh.name == "Shaft collar")
            .count(),
        14
    );
}
