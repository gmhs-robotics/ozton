use super::*;

#[test]
fn drivetrain_finishes_and_nested_collars() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad/meshes.glb");
    let gltf = gltf::Gltf::open(&path).unwrap();
    let assembly = load(&gltf, &path).unwrap();
    assert!(assembly.unmatched.is_empty(), "{:?}", assembly.unmatched);
    let collars: Vec<_> = assembly
        .instances
        .iter()
        .filter(|part| part.label == "VEX Steel Shaft Collar")
        .collect();
    assert_eq!(collars.len(), 14);
    assert!(
        collars
            .iter()
            .all(|part| assembly.variants[part.mesh].slots == ["steel"])
    );
    assert_ne!(collars[0].path, collars[1].path);
    assert_eq!(identity::label("Cut-Extrude2", &[], false), "Cut-Extrude2");
}

#[test]
fn reordered_surfaces_preserve_hardware_finishes() {
    let library = crate::materials::library().unwrap();
    let slots = |name, colors: &[u32]| library.slots(name, &[], colors);
    assert_eq!(
        slots("276-6101", &[0x4d4d4d, 0xcccccc]).unwrap(),
        ["hub", "steel"]
    );
    assert_eq!(slots("276-6101", &[0xcccccc, 0xcccccc]), None);
    assert_eq!(
        slots("VersaHex 217-8004 modified", &[0x404040]).unwrap(),
        ["hub"]
    );
    assert_eq!(
        slots("2” Omni-Directional Wheel (276-9044)", &[0x343434; 2]).unwrap(),
        ["hub", "hub"]
    );
    assert_eq!(
        slots("35 Link High Strength Chain (276-2172)", &[0x707980]).unwrap(),
        ["black_nylon"]
    );
    assert_eq!(
        slots("2\" 30A Straight Flex Wheel (217-6353)", &[0xcccccc]).unwrap(),
        ["roller"]
    );
    let motor = slots(
        "276-4840",
        &[
            0x25282a, 0x795a00, 0xcccccc, 0xff0000, 0x0203ff, 0x027ee2, 0xa58400, 0xf93636,
            0xfacb43,
        ],
    )
    .unwrap();
    assert_eq!(motor[5], "cartridge_blue");
}

#[test]
#[ignore = "requires the external CAD Lab assembly in OZTON_CAD_LAB_BUNDLE"]
fn cad_lab_finishes() {
    let directory = std::env::var_os("OZTON_CAD_LAB_BUNDLE").unwrap();
    let path = Path::new(&directory).join("meshes.glb");
    let gltf = gltf::Gltf::open(&path).unwrap();
    let assembly = load(&gltf, &path).unwrap();
    assert!(assembly.unmatched.is_empty(), "{:?}", assembly.unmatched);
    let count = |label: &str| {
        assembly
            .instances
            .iter()
            .filter(|part| part.label.contains(label))
            .count()
    };
    assert_eq!(count("VEX Steel Shaft Collar"), 15);
    assert_eq!(count("VersaHex"), 14);
    assert_eq!(count("276-2172"), 2);
    assert_eq!(count("276-9044"), 94);
    assert_eq!(
        assembly.instances.iter().filter(|part| part.clear).count(),
        3
    );
}

#[test]
fn component_labels_keep_product_details_and_discard_occurrence_numbers() {
    use ozton_onshape_import::vex_catalog::{part_label, passive_kind};
    assert_eq!(
        part_label(r#"Toggle Mech Right <1> / 2" 30A Straight Flex Wheel (217-6353) <1>"#),
        r#"2" 30A Straight Flex Wheel (217-6353)"#
    );
    assert_eq!(part_label("Part 2 <prototype>"), "Part 2 <prototype>");
    assert_eq!(
        part_label("276-6103"),
        "VEX Star Drive Shaft Collar (276-6103)"
    );
    assert_eq!(
        part_label("VersaHex 217-8004 modified - 1/4 in square <2>"),
        "VersaHex Adapter (217-8004) modified - 1/4 in square"
    );
    for name in ["VersaHexAdapter", "Versa-Hex Adaptor"] {
        let label = identity::label("Part 1", &[format!("{name} <2>")], false);
        assert_eq!(label, name);
        assert_eq!(passive_kind(&label), Some("VersaHex adapter"));
    }
}
