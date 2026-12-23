use super::*;
#[test]
fn drivetrain_every_surface_and_occurrence() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad/meshes.glb");
    let doc = gltf::Gltf::open(&path).unwrap();
    let a = load(&doc, &path).unwrap();
    assert_eq!(a.instances.len(), 377);
    assert_eq!(a.variants.len(), 41);
    assert!(a.unmatched.is_empty(), "{:?}", a.unmatched);
    assert_eq!(a.variants.iter().map(|v| v.slots.len()).sum::<usize>(), 57);
    let ids: HashSet<_> = a.instances.iter().map(|i| &i.path).collect();
    assert_eq!(ids.len(), 377);
    assert!(ids.iter().all(|p| !p.is_empty()));
}

#[test]
fn slots_are_local_to_the_part_and_survive_primitive_reordering() {
    let lib = crate::materials::library().unwrap();
    assert_eq!(
        lib.slots("wheel (276-8106)", &[], &[0x4d4d4d, 0xcccccc])
            .unwrap(),
        ["hub", "roller"]
    );
    assert_eq!(
        lib.slots(
            "V5 Smart Motor (5.5W)",
            &[],
            &[0xf93636, 0xcccccc, 0x666666, 0xffffff, 0x25282a]
        )
        .unwrap(),
        ["red_ink", "steel", "black_nylon", "white_ink", "housing"]
    );
    assert!(lib.slots("276-8106", &[], &[0xcccccc, 0xffffff]).is_none());
    assert!(lib.slots("custom", &[], &[0xcccccc]).is_none());
    assert!(lib.slots("Cut-Extrude2", &[], &[0xcccccc]).is_none());
    assert_eq!(
        lib.slots("1 x 2 x 1 x 30 Aluminum C-Channel <2>", &[], &[0])
            .unwrap(),
        ["aluminum"]
    );
}
#[test]
fn overrides_are_per_occurrence_and_validated() {
    let doc = gltf::Gltf::open(
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/drivetrain-28002a/cad/robot.ozcad/meshes.glb"),
    )
    .unwrap();
    let empty = BTreeMap::new();
    let assembly = resolve(&doc, &[], &empty).unwrap();
    let candidate = assembly
        .instances
        .iter()
        .find(|i| {
            assembly.variants[i.mesh].slots == ["aluminum"]
                && assembly
                    .instances
                    .iter()
                    .filter(|j| j.mesh == i.mesh)
                    .count()
                    > 1
        })
        .unwrap();
    let rule = |slot: &str| Override {
        occurrence: candidate.path.clone(),
        slots: vec![slot.into()],
    };
    let changed = resolve(&doc, &[rule("brass")], &empty).unwrap();
    assert_eq!(changed.variants.len(), assembly.variants.len() + 1);
    assert_eq!(
        changed.variants[changed
            .instances
            .iter()
            .find(|i| i.path == candidate.path)
            .unwrap()
            .mesh]
            .slots,
        ["brass"]
    );
    let mut component_materials = BTreeMap::new();
    component_materials.insert(candidate.path.clone(), "polycarbonate".into());
    let poly = resolve(&doc, &[], &component_materials).unwrap();
    assert_eq!(
        poly.variants[poly
            .instances
            .iter()
            .find(|i| i.path == candidate.path)
            .unwrap()
            .mesh]
            .slots,
        ["polycarbonate"]
    );
    assert!(resolve(&doc, &[rule("unknown")], &empty).is_err());
    assert!(resolve(&doc, &[rule("brass"), rule("brass")], &empty).is_err());
    assert!(
        resolve(
            &doc,
            &[Override {
                slots: vec![],
                ..rule("steel")
            }],
            &empty,
        )
        .is_err()
    );
}
