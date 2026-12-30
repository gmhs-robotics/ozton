use super::RobotCadBundle;

#[test]
fn installed_damping_survives_save_without_editing_imported_mates() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let mut bundle = RobotCadBundle::load_from_dir(&root, None).unwrap();
    let joint = &bundle.constraints.joints[0];
    let (id, original) = (joint.id.clone(), joint.damping);
    bundle
        .overrides
        .components
        .joint_damping_nm_s_rad
        .insert(id.clone(), 0.00003);
    let saved = serde_json::to_vec(&bundle.overrides).unwrap();
    bundle.overrides = serde_json::from_slice(&saved).unwrap();
    assert_eq!(bundle.compile().unwrap().joints[0].damping, 0.00003);
    assert_eq!(bundle.constraints.joints[0].damping, original);
    bundle
        .overrides
        .components
        .joint_damping_nm_s_rad
        .insert(id, -1.);
    assert!(bundle.compile().is_err());
}

#[test]
fn collision_override_removes_only_the_selected_shapes_and_round_trips() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let mut bundle = RobotCadBundle::load_from_dir(&root, None).unwrap();
    let path = vec!["assembly".to_owned(), "A/B".to_owned()];
    let sibling = vec!["assembly/A".to_owned(), "B".to_owned()];
    let body = &mut bundle.constraints.bodies[0];
    for (index, occurrence) in [path.clone(), path.clone(), sibling]
        .into_iter()
        .enumerate()
    {
        body.colliders[index].occurrence = occurrence;
    }
    let original = bundle.compile().unwrap();
    let mut expected = original.clone();
    let shapes = &mut expected.bodies[0].colliders;
    let count = shapes.len();
    shapes.retain(|c| c.occurrence != path);
    assert_eq!(shapes.len(), count - 2);

    bundle.overrides.disabled_collisions.insert(path.clone());
    let saved = serde_json::to_string(&bundle.overrides).unwrap();
    bundle.overrides = serde_json::from_str(&saved).unwrap();
    assert_eq!(bundle.compile().unwrap(), expected);
    bundle.overrides.disabled_collisions.remove(&path);
    assert_eq!(bundle.compile().unwrap(), original);
}

#[test]
fn contact_edits_follow_reimported_mass_and_preserve_legacy_overrides() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let mut bundle = RobotCadBundle::load_from_dir(&root, None).unwrap();
    let mut measured = bundle.compile().unwrap().physics;
    measured.mass_kg += 1.;
    measured.viscous_lin_drag = 3.;
    bundle.overrides.physics = Some(measured);
    bundle.overrides.derive_mass = false;
    assert_eq!(bundle.compile().unwrap().physics, measured);
    bundle.overrides.derive_mass = true;
    let before = bundle.compile().unwrap();
    bundle.constraints.bodies[0].mass_kg += 0.5;
    let after = bundle.compile().unwrap();
    assert!((after.physics.mass_kg - before.physics.mass_kg - 0.5).abs() < 1e-8);
    assert_eq!(after.physics.viscous_lin_drag, 3.);
    let live = before.physics.with_live_tuning(measured);
    assert_eq!(live.mass_kg, before.physics.mass_kg);
    assert_eq!(live.viscous_lin_drag, 3.);
    bundle.constraints.mass_breakdown.onshape_reported_kg = None;
    assert_eq!(bundle.onshape_mass_scale(), None);
}

#[test]
fn description_and_firmware_use_the_same_bounds_as_simulation() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let mut bundle = RobotCadBundle::load_from_dir(&root, None).unwrap();
    let g = bundle.description().geometry;
    assert_eq!(
        ozton_robot::ozcad::read_firmware_model(&root.join("bundle.json"))
            .unwrap()
            .geometry,
        g
    );
    let mut old = g;
    old.left = ozton_robot::Length::M(0.9);
    bundle.hardware.geometry = Some(old);
    let mut robot = bundle.description();
    robot.name = "Atlas".into();
    bundle.update_description(&robot).unwrap();
    assert_eq!(bundle.hardware.geometry, Some(old));
    assert_eq!(robot.geometry, g);
    assert_eq!(bundle.compile().unwrap().footprint.left_m, g.left.metres());
    robot.geometry.left = old.left;
    assert!(bundle.update_description(&robot).is_err());
    robot.geometry = g;
    robot.geometry.tracking_origin[0] = ozton_robot::Length::M(0.02);
    bundle.update_description(&robot).unwrap();
    assert_eq!(bundle.description(), robot);
}
