use super::RobotCadBundle;

fn drivetrain() -> RobotCadBundle {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/robot.ozton");
    RobotCadBundle::load_file(&root, None).unwrap()
}

#[test]
fn chain_slack_replaces_the_rigid_mate_and_requires_a_live_relation() {
    use crate::components::mechanical::chain::Chain;
    let mut bundle = drivetrain();
    let id = bundle.constraints.gear_relations[0].id.clone();
    bundle
        .overrides
        .components
        .chains
        .insert(id.clone(), Chain { slack_rad: 0.08 });
    // The chain reverses one selected wheel relative to the other drive wheels.
    assert!(bundle.differential_hardware(Default::default()).is_err());
    bundle.hardware.drivetrain = None;
    let robot = bundle.compile().unwrap();
    let coupling = robot.couplings[0];
    assert_eq!(coupling.half_gap_rad, 0.04);
    assert!(coupling.ratio > 0.);
    bundle
        .overrides
        .gear_relations
        .entry(id)
        .or_default()
        .disabled = true;
    assert!(bundle.compile().is_err());
}

#[test]
fn installed_damping_survives_save_without_editing_imported_mates() {
    let mut bundle = drivetrain();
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
    let mut bundle = drivetrain();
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
fn mass_derivation_follows_reimports_and_respects_measured_overrides() {
    let mut bundle = drivetrain();
    let mut measured = bundle.compile().unwrap().physics;
    measured.mass_kg += 1.;
    bundle.overrides.mass_override = Some(crate::spec::ChassisMassOverride {
        mass_kg: measured.mass_kg,
        com_offset_m: measured.com_offset_m,
        inertia_diag_kg_m2: measured.inertia_diag_kg_m2,
    });
    assert_eq!(bundle.compile().unwrap().physics, measured);
    bundle.overrides.mass_override = None;
    let before = bundle.compile().unwrap();
    bundle.constraints.bodies[0].mass_kg += 0.5;
    let after = bundle.compile().unwrap();
    assert!((after.physics.mass_kg - before.physics.mass_kg - 0.5).abs() < 1e-8);
    bundle.constraints.mass_breakdown.onshape_reported_kg = None;
    assert_eq!(bundle.onshape_mass_scale(), None);
}

#[test]
fn description_and_firmware_use_the_same_bounds_as_simulation() {
    let mut bundle = drivetrain();
    let g = bundle.description().geometry;
    assert_eq!(
        ozton_robot::assembly::read_firmware_model(&bundle.document_path)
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

#[test]
fn measured_rollers_and_distinct_treads_on_one_link_survive_compilation() {
    let mut bundle = drivetrain();
    let rollers = crate::components::wheel::omni::Rollers {
        count: 10,
        radius_m: 0.006,
        inertia_kg_m2: 4e-8,
    };
    let wheel = bundle
        .constraints
        .wheels
        .iter_mut()
        .find(|wheel| wheel.default_kind == crate::WheelSurfaceKind::Omni)
        .unwrap();
    wheel.rollers = Some(rollers);
    let id = wheel.body_id.clone();
    let occurrence = wheel.occurrence.clone();
    bundle
        .constraints
        .bodies
        .iter_mut()
        .find(|body| body.id == id)
        .unwrap()
        .colliders
        .iter_mut()
        .find(|collider| {
            matches!(
                collider.surface,
                crate::ColliderSurface::AnisotropicWheel { .. }
            )
        })
        .unwrap()
        .occurrence
        .clone_from(&occurrence);
    let mut spec = bundle.compile().unwrap();
    let body = spec.bodies.iter_mut().find(|body| body.id == id).unwrap();
    assert_eq!(
        spec.components.wheels[&body.wheel_id(&occurrence)].rollers,
        Some(rollers)
    );
    let mut other = body
        .colliders
        .iter()
        .find(|collider| collider.occurrence == occurrence)
        .unwrap()
        .clone();
    other.occurrence.push("second".to_owned());
    let second = other.occurrence.clone();
    body.colliders.push(other);
    assert_ne!(body.wheel_id(&occurrence), body.wheel_id(&second));
}
