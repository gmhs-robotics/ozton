use super::{RobotCadBundle, SpecError};
use crate::spec::{SIM_SPEC_SCHEMA_VERSION, SimRobotSpec, SpecSource};

impl RobotCadBundle {
    /// Compile geometry and wiring into the simulation's physical robot.
    pub fn compile(&self) -> Result<SimRobotSpec, SpecError> {
        self.validate_hardware()?;
        let origin = self.effective_drivetrain_origin();

        let bodies = self.compile_bodies(origin);
        let chassis_id = bodies
            .iter()
            .find(|b| b.is_chassis)
            .map(|b| b.id.as_str())
            .unwrap_or("chassis");

        let (motors, sensors) = self.compile_devices(origin, chassis_id);
        let mut spec = SimRobotSpec {
            components: self.overrides.components.clone(),
            schema_version: SIM_SPEC_SCHEMA_VERSION,
            name: self.manifest.name.clone(),
            source: SpecSource::Onshape {
                url: self.manifest.onshape.url.clone(),
                document_id: self.manifest.onshape.document_id.clone(),
                wvm_type: self.manifest.onshape.wvm_type.clone(),
                wvm_id: self.manifest.onshape.wvm_id.clone(),
                microversion: self.manifest.onshape.microversion.clone(),
                element_id: self.manifest.onshape.element_id.clone(),
            },
            drivetrain_origin: origin,
            footprint: self.cad_footprint(),
            physics: self.compile_physics(origin, &bodies),
            brain: self.compile_brain(origin, chassis_id),
            battery: self.compile_battery(),
            joints: self.compile_joints(origin, chassis_id),
            connections: self.compile_connections(),
            cad: Some(self.compile_geometry(origin, chassis_id)),
            bodies,
            motors,
            sensors,
            start_poses: self.overrides.start_poses.clone(),
        };

        for wheel in &self.constraints.wheels {
            let id = crate::components::wheel::FlexWheel::key(&wheel.occurrence);
            if let Some(profile) = spec.components.flex_wheels.get_mut(&id) {
                profile.rubber_volume_m3 = wheel.rubber_volume_m3;
            } else if let Some(profile) = wheel.flex_wheel() {
                spec.components.flex_wheels.insert(id, profile);
            }
        }
        crate::components::gear::Gear::install(&mut spec, &self.constraints.gears)?;
        // Keep the original bodies, mass and mechanical bindings. Skip disabled
        // shapes before mesh refinement and Rapier construction.
        let disabled = &self.overrides.disabled_collisions;
        if !disabled.is_empty() {
            for body in &mut spec.bodies {
                body.colliders
                    .retain(|c| c.occurrence.is_empty() || !disabled.contains(&c.occurrence));
            }
        }
        let mut runs = Vec::new();
        if let Some(cad) = &spec.cad
            && let Ok(doc) = gltf::Gltf::open(self.meshes_path())
            && let Some(bytes) = &doc.blob
        {
            let parts = crate::spec::parts::parts(cad, &doc);
            crate::spec::fasteners::refine(
                &mut spec.bodies,
                &parts,
                bytes,
                &self.constraints.motors,
            );
            runs =
                crate::components::mechanical::chain::Run::detect(&spec, &parts, bytes, disabled);
        }
        // Explicitly disabled mates and custom ratios take precedence over
        // a geometric match. Keep those original colliders and constraints.
        runs.retain(|run| {
            let [a, b] = run.joints.map(|i| spec.joints[i].id.as_str());
            self.constraints
                .gear_relations
                .iter()
                .filter(|rel| {
                    (rel.joint_a == a && rel.joint_b == b) || (rel.joint_a == b && rel.joint_b == a)
                })
                .all(|rel| {
                    spec.connections
                        .iter()
                        .find(|conn| conn.id == rel.id)
                        .and_then(|conn| conn.kind.signed_ratio_b_per_a())
                        .is_some_and(|ratio| {
                            (ratio - run.signs[0] * run.signs[1]).abs() <= f64::EPSILON
                        })
                })
        });
        spec.cad.as_mut().unwrap().chain_runs = runs;
        spec.validate()?;
        Ok(spec)
    }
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
