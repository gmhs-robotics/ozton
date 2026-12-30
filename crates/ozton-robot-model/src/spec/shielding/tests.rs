use super::*;
use crate::spec::{CadCompiler, ColliderShape};

#[test]
fn classify_only_the_fastener_itself() {
    for leaf in [
        "Nylock Nut (275-1027) <2>",
        "Steel Washer",
        "bolt",
        "Drive SCREW",
    ] {
        assert!(fastener(leaf));
    }
    for leaf in [
        "Nut Retainer",
        "screwdriver",
        "Bolt / Plate",
        "Washer mount",
        "Spacer",
    ] {
        assert!(!fastener(leaf));
    }
}

#[test]
fn every_section_needs_cover_and_fasteners_cannot_hide_each_other() {
    let mut body: BodySpec = serde_json::from_str(r#"{
        "id":"body","name":"body","mass_kg":1,"is_chassis":true,"colliders":[
        {"occurrence":["wall"],"local_pos_m":[0,0,0],"shape":{"shape":"box","half_extents_m":[1,1,1]}},
        {"occurrence":["screw"],"local_pos_m":[0,0,0],"shape":{"shape":"sphere","radius_m":0.1}}
    ]}"#).unwrap();
    let check = |body: &BodySpec| shielded(body, |p| p != ["wall"], &mut HullCache::default());
    assert_eq!(check(&body).len(), 1);
    let mut head = body.colliders[1].clone();
    head.local_pos_m[2] = 1.;
    body.colliders.push(head);
    assert!(check(&body).is_empty());
    body.colliders.pop();
    body.colliders[0].occurrence = vec!["nut".into()];
    assert!(check(&body).is_empty());
    body.colliders[0].occurrence = vec!["wall".into()];
    body.colliders[0].is_sensor = true;
    assert!(check(&body).is_empty());
}

#[test]
fn compiler_respects_edits_and_matches_a_fresh_load() {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let mut bundle = RobotCadBundle::load_from_dir(&dir, None).unwrap();
    assert!(!bundle.overrides.skip_shielded_fasteners);
    let doc = gltf::Gltf::open(bundle.meshes_path()).unwrap();
    let original = bundle.compile().unwrap();
    let parts = crate::spec::parts::parts(original.cad.as_ref().unwrap(), &doc);
    let washer = parts
        .iter()
        .find(|p| p.label.contains("Steel Washer"))
        .unwrap();
    let path = washer.path.clone();
    let mut cover = bundle.constraints.bodies[0].colliders[0].clone();
    let body = bundle
        .constraints
        .bodies
        .iter_mut()
        .find(|b| b.id == washer.body)
        .unwrap();
    cover.local_pos_m = [1.; 3];
    cover.shape = ColliderShape::Box {
        half_extents_m: [0.01; 3],
    };
    cover.occurrence = vec!["cover".into()];
    let mut hardware = cover.clone();
    hardware.shape = ColliderShape::Sphere { radius_m: 0.004 };
    hardware.occurrence.clone_from(&path);
    body.colliders.extend([cover, hardware]);

    let mut compiler = CadCompiler::default();
    let full = compiler.compile(&bundle).unwrap();
    bundle.overrides.skip_shielded_fasteners = true;
    let filtered = compiler.compile(&bundle).unwrap();
    assert!(compiler.skipped_fasteners().contains(&path));
    assert_eq!(filtered, bundle.compile().unwrap());
    assert_eq!(filtered.physics, full.physics);
    assert_eq!(filtered.cad, full.cad);
    let visible = |spec: &crate::SimRobotSpec| {
        spec.bodies
            .iter()
            .flat_map(|b| &b.colliders)
            .any(|c| c.occurrence == path)
    };
    assert!(!visible(&filtered));

    bundle.overrides.enabled_collisions.insert(path.clone());
    bundle.overrides =
        serde_json::from_str(&serde_json::to_string(&bundle.overrides).unwrap()).unwrap();
    assert!(visible(&compiler.compile(&bundle).unwrap()));
    assert!(!compiler.skipped_fasteners().contains(&path));
    bundle.overrides.enabled_collisions.clear();
    bundle.overrides.custom_parts.insert(path.clone());
    assert!(visible(&compiler.compile(&bundle).unwrap()));
    bundle.overrides.custom_parts.remove(&path);
    // A different mesh revision cannot inherit a previous fastener decision.
    let old_dir = std::mem::replace(&mut bundle.bundle_dir, dir.join("absent"));
    assert!(visible(&compiler.compile(&bundle).unwrap()));
    assert!(compiler.skipped_fasteners().is_empty());
    bundle.bundle_dir = old_dir;
    assert_eq!(compiler.compile(&bundle).unwrap(), filtered);
    bundle
        .overrides
        .disabled_collisions
        .insert(vec!["cover".into()]);
    assert!(visible(&compiler.compile(&bundle).unwrap()));
    bundle.overrides.disabled_collisions.insert(path.clone());
    bundle.overrides.skip_shielded_fasteners = false;
    assert!(!visible(&compiler.compile(&bundle).unwrap()));
    assert!(compiler.skipped_fasteners().is_empty());
    bundle.overrides.disabled_collisions.clear();
    assert_eq!(compiler.compile(&bundle).unwrap(), full);
}
