//! Onshape-URL-only bundle importer producing canonical `cad/robot.ozcad/` bundles
//! with one robot model and a binary mesh asset.

use std::{
    collections::HashSet,
    fs,
    io::Write,
    path::{Path, PathBuf},
};

use ozton_robot_model::{
    Attachment, BUNDLE_MANIFEST_FILE, BUNDLE_MESHES_FILE, BUNDLE_SCHEMA_VERSION, BundleManifest,
    OnshapeSource, RobotCadBundle,
};
use sha2::{Digest, Sha256};

use crate::{
    ImportError, ImportReport, ImportResult, OnshapeAssembly, bodies, geometry, mechanisms,
    traversal,
};

pub struct PreparedImport {
    bundle: RobotCadBundle,
    previous: Option<RobotCadBundle>,
    glb: Vec<u8>,
    report: ImportReport,
    project_root: PathBuf,
}

impl PreparedImport {
    /// Build a canonical bundle from an already-fetched Onshape assembly and GLB.
    pub fn from_onshape_snapshot(
        doc: &OnshapeAssembly,
        glb: Vec<u8>,
        source: OnshapeSource,
        project_root: &Path,
    ) -> Result<Self, ImportError> {
        if !glb.starts_with(b"glTF") {
            return Err(ImportError::Invalid(
                "Expected a binary Onshape GLB export".into(),
            ));
        }
        let meshes = geometry::decode_gltf(&glb)?;
        let (resolved, warnings) = crate::derived::resolve(doc);
        let doc = resolved.as_ref();
        let mut scene = traversal::traverse(doc, &meshes)?;
        scene.warnings.extend(warnings);
        let name = if !doc.name.trim().is_empty() {
            doc.name.trim().to_owned()
        } else if !doc.root_assembly.name.trim().is_empty() {
            doc.root_assembly.name.trim().to_owned()
        } else {
            "Onshape Robot".to_owned()
        };

        let built = bodies::build(&mut scene, doc, &meshes);
        let bundle_dir = RobotCadBundle::bundle_dir_for_project(project_root);
        let previous = load_previous(&bundle_dir, project_root)?;
        let prior = previous.as_ref().filter(|old| {
            old.manifest.onshape.document_id == source.document_id
                && old.manifest.onshape.element_id == source.element_id
        });
        let (constraints, mut report) =
            mechanisms::extract_constraints(&mut scene, built, &name, &meshes, prior);

        let occurrences: HashSet<&[String]> = constraints
            .bodies
            .iter()
            .flat_map(|b| b.occurrences.iter().map(Vec::as_slice))
            .collect();
        let matched = meshes
            .iter()
            .filter(|m| occurrences.contains(m.occurrence.as_slice()))
            .count();
        if matched == 0 {
            return Err(ImportError::Invalid(
                "Onshape GLB has no matching occurrence IDs for this assembly revision".into(),
            ));
        }
        if matched < meshes.len() {
            report.warnings.push(format!(
                "{matched} of {} GLB mesh instances matched assembly occurrences",
                meshes.len()
            ));
        }

        let meshes_sha256 = hex::encode(Sha256::digest(&glb));
        let meshes_file = match &previous {
            Some(bundle) if bundle.manifest.meshes_sha256 == meshes_sha256 => {
                bundle.manifest.meshes_file.clone()
            }
            Some(_) => format!("meshes-{meshes_sha256}.glb"),
            None => BUNDLE_MESHES_FILE.to_owned(),
        };
        let mut bundle = RobotCadBundle {
            manifest: BundleManifest {
                schema_version: BUNDLE_SCHEMA_VERSION,
                name,
                onshape: source,
                meshes_file,
                meshes_sha256,
                meshes_bytes: glb.len() as u64,
            },
            constraints,
            overrides: Default::default(),
            hardware: Default::default(),
            groups: Default::default(),
            bundle_dir,
        };
        if let Some(old) = &previous {
            preserve_configuration(&mut bundle, old, &mut report.warnings);
        }
        crate::port_mates::apply(&mut bundle, &scene, &mut report.warnings);
        let auto = bundle.auto_connect_ozton_bands();
        report.warnings.extend(auto.warnings);
        bundle.validate_hardware()?;

        Ok(Self {
            bundle,
            previous,
            glb,
            report,
            project_root: project_root.to_owned(),
        })
    }

    pub fn extend_warnings(&mut self, warnings: impl IntoIterator<Item = String>) {
        self.report.warnings.extend(warnings);
    }

    pub fn report(&self) -> &ImportReport {
        &self.report
    }

    /// Stage the mesh, then atomically publish the robot model that refers to it.
    pub fn save(self) -> Result<ImportResult, ImportError> {
        let bundle = self.bundle;
        if load_previous(&bundle.bundle_dir, &self.project_root)? != self.previous {
            return Err(ImportError::Invalid(
                "Robot CAD changed during import; reopen the project and reimport".into(),
            ));
        }
        fs::create_dir_all(&bundle.bundle_dir)?;
        write_bytes_atomic(&bundle.meshes_path(), &self.glb)?;
        bundle.save()?;
        Ok(ImportResult {
            bundle,
            report: self.report,
        })
    }
}

fn load_previous(
    directory: &Path,
    project_root: &Path,
) -> Result<Option<RobotCadBundle>, ImportError> {
    if directory.join(BUNDLE_MANIFEST_FILE).try_exists()? {
        Ok(Some(RobotCadBundle::load_from_dir(
            directory,
            Some(project_root),
        )?))
    } else {
        Ok(None)
    }
}

fn preserve_configuration(
    bundle: &mut RobotCadBundle,
    previous: &RobotCadBundle,
    warnings: &mut Vec<String>,
) {
    let same_assembly = previous.manifest.onshape.document_id
        == bundle.manifest.onshape.document_id
        && previous.manifest.onshape.element_id == bundle.manifest.onshape.element_id;
    bundle.manifest.name.clone_from(&previous.manifest.name);
    bundle.overrides = previous.overrides.clone();
    bundle.hardware = previous.hardware.clone();
    bundle.groups = previous.groups.clone();
    if !same_assembly {
        warnings
            .push("Imported a different assembly; review all CAD-dependent configuration".into());
    }
    let constraints = &bundle.constraints;
    let ov = &mut bundle.overrides;
    let motor_ids: HashSet<&str> = constraints.motors.iter().map(|m| m.id.as_str()).collect();
    let joint_ids: HashSet<&str> = constraints.joints.iter().map(|j| j.id.as_str()).collect();
    let rel_ids: HashSet<&str> = constraints
        .gear_relations
        .iter()
        .map(|r| r.id.as_str())
        .collect();
    let body_ids: HashSet<&str> = constraints.bodies.iter().map(|b| b.id.as_str()).collect();
    let sensor_ids: HashSet<&str> = constraints.sensors.iter().map(|s| s.id.as_str()).collect();

    let present = |path: &Vec<String>| {
        same_assembly
            && constraints
                .bodies
                .iter()
                .any(|body| body.occurrences.contains(path))
    };
    ov.components.finishes.retain(|(path, _)| present(path));
    ov.components
        .mounting_fits
        .retain(|pair| pair.iter().all(present));
    ov.components
        .start_joints_rad
        .retain(|id, _| same_assembly && joint_ids.contains(id.as_str()));
    ov.components.joint_damping_nm_s_rad.retain(|id, _| {
        let keep = same_assembly && joint_ids.contains(id.as_str());
        if !keep {
            warnings.push(format!("Removed damping for missing CAD joint '{id}'"));
        }
        keep
    });
    ov.components
        .start_free_bodies
        .retain(|id, _| same_assembly && body_ids.contains(id.as_str()));
    ov.components
        .start_slides_m
        .retain(|id, _| same_assembly && ov.components.slides.contains_key(id));
    if let Some(wheels) = &ov.drive_wheels
        && (!same_assembly
            || wheels
                .iter()
                .any(|path| !constraints.wheels.iter().any(|w| w.occurrence == *path)))
    {
        ov.drive_wheels = None;
        warnings.push("Drive wheel selection changed. Check the detected drivetrain.".into());
    }
    ov.part_assignments.retain(|assignment| {
        let keep = same_assembly
            && constraints
                .bodies
                .iter()
                .any(|body| body.occurrences.contains(&assignment.occurrence));
        if !keep {
            warnings.push(format!(
                "Removed part assignment {} because the occurrence is gone",
                assignment.product
            ));
        }
        keep
    });

    ov.motor_assignments.retain(|mid, mov| {
        if !same_assembly || !motor_ids.contains(mid.as_str()) {
            warnings.push(format!(
                "Dropped saved motor override for removed CAD motor '{mid}'"
            ));
            return false;
        }
        if let Some(Some(jid)) = &mov.joint_id
            && !joint_ids.contains(jid.as_str())
        {
            warnings.push(format!(
                "Cleared motor '{mid}' revolute override '{jid}' because that mate no longer exists"
            ));
            mov.joint_id = None;
        }
        true
    });
    ov.gear_relations
        .retain(|rid, _| same_assembly && rel_ids.contains(rid.as_str()));
    ov.wheel_friction
        .retain(|bid, _| same_assembly && body_ids.contains(bid.as_str()));
    ov.components.flex_wheels.retain(|id, _| {
        same_assembly
            && constraints.wheels.iter().any(|w| {
                w.is_flex_wheel()
                    && ozton_robot_model::components::wheel::FlexWheel::key(&w.occurrence) == *id
            })
    });
    ov.sensor_overrides.retain(|sid, sensor| {
        if !same_assembly || !sensor_ids.contains(sid.as_str()) {
            return false;
        }
        if let Some(Some(joint)) = &sensor.joint_id
            && !joint_ids.contains(joint.as_str())
        {
            warnings.push(format!(
                "Cleared sensor '{sid}' joint override '{joint}' because that mate was removed"
            ));
            sensor.joint_id = None;
        }
        true
    });
    for paths in [&mut ov.disabled_collisions, &mut ov.enabled_collisions] {
        paths.retain(|path| {
            let keep = !path.is_empty() && present(path);
            if !keep {
                warnings.push(format!("Dropped collision override for {}", path.join("/")));
            }
            keep
        });
    }
    ov.contact_materials.retain(|entry| {
        let keep = same_assembly
            && constraints.bodies.iter().any(|body| {
                body.colliders
                    .iter()
                    .any(|collider| collider.occurrence == entry.occurrence)
            });
        if !keep {
            warnings.push(format!(
                "Dropped contact material override for {}",
                entry.occurrence.join("/")
            ));
        }
        keep
    });
    for (id, band) in &ov.components.rubber_bands {
        if let Some(route) = &band.route {
            if let Err(error) = band
                .spec
                .ok_or_else(|| ozton_robot_model::ModelError::from("missing catalog model"))
                .and_then(|spec| route.validate_connectors(&constraints.connectors, spec.model))
            {
                warnings.push(format!("Review rubber band '{id}': {error}"));
            }
            continue;
        }
        let [a, b] = band.anchors.each_ref().map(|id| {
            constraints
                .connectors
                .iter()
                .find(|connector| connector.id == *id)
        });
        if !matches!((a, b), (Some(a), Some(b)) if a.body_id != b.body_id) {
            warnings.push(format!(
                "Review rubber band '{id}': its connectors are missing or now share a rigid body"
            ));
        }
    }
    ov.components.rubber_band_nets.retain(|id, net| {
        if !same_assembly {
            warnings.push(format!(
                "Dropped saved sprocket band net '{id}' after switching assemblies"
            ));
            return false;
        }
        if let Err(error) = net
            .geometry_from_connectors(&constraints.connectors)
            .and_then(|geometry| net.validate_installation(&geometry))
        {
            warnings.push(format!("Review sprocket band net '{id}': {error}"));
        }
        true
    });
    ov.components.polycarbonates.retain(|id, poly| {
        if !same_assembly {
            warnings.push(format!(
                "Dropped saved polycarbonate component '{id}' after switching assemblies"
            ));
            return false;
        }
        if let Some(body) = constraints
            .bodies
            .iter()
            .find(|body| body.occurrences.contains(&poly.occurrence))
        {
            poly.body_id.clone_from(&body.id);
            true
        } else {
            warnings.push(format!(
                "Dropped saved polycarbonate component '{id}': its CAD occurrence was removed"
            ));
            false
        }
    });
    bundle.hardware.components.retain(|id, part| match &part.attachment {
        Attachment::Cad => {
            let keep = same_assembly && constraints.component_kind(id) == Some(part.kind);
            if !keep {
                warnings.push(format!("Removed hardware configuration for CAD component '{id}' (Smart Port {:?}): occurrence was removed or changed kind", part.smart_port));
            }
            keep
        }
        Attachment::Surveyed { body, joint } => {
            let still_attached = same_assembly && body_ids.contains(body.as_str())
                && joint.as_ref().is_none_or(|id| constraints.joints.iter().any(|candidate| {
                    candidate.id == *id && (candidate.parent_body == *body || candidate.child_body == *body)
                }));
            if !still_attached {
                warnings.push(format!("Surveyed component '{id}' lost its CAD attachment; kept its hardware configuration"));
                part.attachment = Attachment::Unmodeled;
            }
            true
        }
        Attachment::Unmodeled => true,
    });
    // A port number can be reused on the next import. Move measurements
    // only with the original device, including manually surveyed devices.
    let mut keep_profile = |id: &String| {
        let keep = bundle.hardware.components.contains_key(id)
            || (same_assembly
                && constraints.component_kind(id).is_some()
                && constraints.component_kind(id) == previous.constraints.component_kind(id));
        if !keep {
            warnings.push(format!(
                "Removed simulation profile for missing or changed component '{id}'"
            ));
        }
        keep
    };
    ov.components.smart_ports.retain(|id, _| keep_profile(id));
    ov.components.motors.retain(|id, _| keep_profile(id));
    ov.components.imus.retain(|id, _| keep_profile(id));
    ov.components.rotations.retain(|id, _| keep_profile(id));
    ov.components.distances.retain(|id, _| keep_profile(id));
    let mut groups = std::mem::take(&mut bundle.groups);
    for (id, group) in &mut groups {
        group.members.retain(|member| {
            let keep = bundle.has_member(member) && (same_assembly || matches!(member,
                ozton_robot_model::GroupMember::Component(id) if bundle.hardware.components.contains_key(id)));
            if !keep {
                warnings.push(format!("Group '{id}' lost member {member:?} during import"));
            }
            keep
        });
    }
    bundle.groups = groups;
}

fn write_bytes_atomic(path: &Path, bytes: &[u8]) -> Result<(), ImportError> {
    let dir = path.parent().unwrap_or_else(|| Path::new("."));
    let mut tmp = tempfile::NamedTempFile::new_in(dir)?;
    tmp.write_all(bytes)?;
    tmp.as_file().sync_all()?;
    tmp.persist(path).map_err(|err| err.error)?;
    Ok(())
}

#[test]
fn product_assignments_follow_only_the_same_assembly_and_occurrence() {
    use ozton_robot_model::spec::CadPartAssignment;
    let dir = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/drivetrain-28002a/cad/robot.ozcad");
    let mut previous = RobotCadBundle::load_from_dir(&dir, None).unwrap();
    let mut imported = previous.clone();
    let motor = previous.constraints.motors.first().unwrap().id.clone();
    previous
        .overrides
        .components
        .smart_ports
        .entry(motor.clone())
        .or_default()
        .jitter_ms = 7;
    previous
        .overrides
        .components
        .motors
        .entry(motor.clone())
        .or_default()
        .velocity_response_s = Some(0.04);
    let known = previous
        .constraints
        .bodies
        .iter()
        .flat_map(|b| &b.occurrences)
        .next()
        .unwrap()
        .clone();
    previous.overrides.enabled_collisions = [known.clone(), vec!["gone".into()]].into();
    previous.overrides.part_assignments = [known.clone(), vec!["gone".into()]]
        .map(|occurrence| CadPartAssignment {
            occurrence,
            product: "275-1027".into(),
        })
        .to_vec();
    let mut warnings = Vec::new();
    preserve_configuration(&mut imported, &previous, &mut warnings);
    assert_eq!(
        imported.overrides.components.smart_ports[&motor].jitter_ms,
        7
    );
    assert_eq!(
        imported.overrides.components.motors[&motor].velocity_response_s,
        Some(0.04)
    );
    assert_eq!(imported.overrides.part_assignments.len(), 1);
    assert_eq!(
        imported.overrides.enabled_collisions,
        [known.clone()].into()
    );
    assert_eq!(imported.overrides.part_assignments[0].occurrence, known);
    imported.manifest.onshape.element_id.push_str("-other");
    preserve_configuration(&mut imported, &previous, &mut warnings);
    assert!(
        !imported
            .overrides
            .components
            .smart_ports
            .contains_key(&motor)
    );
    assert!(!imported.overrides.components.motors.contains_key(&motor));
    assert!(imported.overrides.part_assignments.is_empty());
    assert!(imported.overrides.enabled_collisions.is_empty());
}
