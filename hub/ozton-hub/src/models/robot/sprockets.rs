//! Resolve explicitly placed groove pairs first, then measure the selected CAD rims.
use ozton_onshape_import::sprocket::{named_pairs, Sprocket};
use ozton_simulator::{
    components::mechanical::rubber_band::net::{SprocketGrooves, CAD_TOLERANCE_M},
    CadConnector, RobotCadBundle,
};

use super::RobotModel;

impl RobotModel {
    pub(crate) fn roller_guides(
        &self,
        bundle: &RobotCadBundle,
        paths: [&[String]; 2],
    ) -> Result<([SprocketGrooves; 2], Vec<CadConnector>), &'static str> {
        let find = |path: &[String]| {
            let mut matches = self
                .assembly
                .instances
                .iter()
                .enumerate()
                .filter(|(_, p)| p.path == path);
            let (i, part) = matches.next()?;
            let binding = self.bindings.get(i)?.as_ref()?;
            (matches.next().is_none()
                && crate::workspaces::robot::object::kind_with_fallback(
                    Some(bundle),
                    path,
                    self.label_kinds[i],
                ) == "Sprocket")
                .then_some((part, binding))
        };
        let [Some((a, ba)), Some((b, bb))] = paths.map(find) else {
            return Err("Select two individual sprockets bound to the CAD model.");
        };
        if paths[0] == paths[1]
            || ba.body_id != bb.body_id
            || bundle.constraints.chassis_id() == Some(&ba.body_id)
        {
            return Err("Fasten two different sprockets to the same moving rotor in CAD.");
        }
        let connectors = &bundle.constraints.connectors;
        let options = named_pairs(connectors);
        let mut extra = Vec::new();
        let mut resolve = |part: &super::glb::Instance,
                           binding: &super::Binding,
                           other: &super::glb::Instance,
                           other_binding: &super::Binding| {
            let mut named = options.iter().filter(|(_, guide)| {
                connectors.iter().any(|c| {
                    c.id == guide.grooves[0]
                        && c.owner == part.owner
                        && c.body_id == binding.body_id
                })
            });
            if let Some((_, guide)) = named.next() {
                if named.next().is_some() {
                    return Err(
                        "Multiple groove pairs on one sprocket. Choose the ends under Parts.",
                    );
                }
                return Ok(guide.clone());
            }
            let mesh = self.assembly.meshes[part.mesh].as_ref().unwrap();
            let other_mesh = self.assembly.meshes[other.mesh].as_ref().unwrap();
            let profile = Sprocket::measure(mesh.gpu.source_triangles(),
                binding.local_mesh.transpose().to_cols_array().map(f64::from))
                .ok_or("Could not measure evenly spaced grooves. Add opposite OZTON_SPROCKET connectors in CAD.")?;
            let center = glam::DVec3::from_array(profile.center);
            let axis = glam::DVec3::from_array(profile.axis);
            let other_center = other_binding
                .local_mesh
                .transform_point3((other_mesh.min + other_mesh.max) * 0.5)
                .as_dvec3();
            let outward = center - other_center;
            if outward.reject_from_normalized(axis.normalize()).length() > CAD_TOLERANCE_M {
                return Err("Choose two coaxial sprockets.");
            }
            let pair = profile.guides(&part.path, &binding.body_id, outward.dot(axis) > 0.);
            let grooves = pair.each_ref().map(|c| c.id.clone());
            extra.extend(
                pair.into_iter()
                    .filter(|c| !connectors.iter().any(|old| old.id == c.id)),
            );
            Ok(SprocketGrooves {
                grooves,
                teeth: profile.teeth,
            })
        };
        let guides = [resolve(a, ba, b, bb)?, resolve(b, bb, a, ba)?];
        Ok((guides, extra))
    }
}

#[test]
#[ignore = "requires the external CAD Lab assembly in OZTON_CAD_LAB_BUNDLE"]
fn cad_lab_roller() {
    use ozton_simulator::components::mechanical::rubber_band::{
        net::RubberBandNet, RubberBandModel,
    };
    let directory = std::env::var_os("OZTON_CAD_LAB_BUNDLE").unwrap();
    let mut bundle = RobotCadBundle::load_from_dir(std::path::Path::new(&directory), None).unwrap();
    let model =
        RobotModel::load_sim(&bundle.compile().unwrap(), &bundle.meshes_path(), None).unwrap();
    let parts: Vec<_> = model
        .assembly
        .instances
        .iter()
        .filter(|p| p.label.contains("276-3880"))
        .collect();
    let [a, b] = parts.as_slice() else {
        panic!("Expected top roller sprockets")
    };
    assert!(model.roller_guides(&bundle, [&a.path, &a.path]).is_err());
    let other = model
        .assembly
        .instances
        .iter()
        .find(|p| p.label.contains("276-3877"))
        .unwrap();
    assert!(model
        .roller_guides(&bundle, [&a.path, &other.path])
        .is_err());
    let (sprockets, anchors) = model.roller_guides(&bundle, [&a.path, &b.path]).unwrap();
    // The GLB is labelled 36T, but has 30 evenly spaced teeth.
    assert_eq!(sprockets.each_ref().map(|s| s.teeth), [30, 30]);
    assert_eq!(anchors.len(), 4);
    let mut named = bundle.clone();
    for (index, mut c) in anchors.iter().cloned().enumerate() {
        c.id = format!("named-{index}");
        c.owner = [a, b][index / 2].owner.clone();
        c.name = format!("OZTON_SPROCKET_{}_30_{}", index / 2, ["A", "B"][index % 2]);
        named.constraints.connectors.push(c);
    }
    let (chosen, extras) = model.roller_guides(&named, [&a.path, &b.path]).unwrap();
    assert!(extras.is_empty());
    assert_eq!(chosen[0].grooves, ["named-0", "named-1"]);
    bundle.constraints.connectors.extend(anchors);
    let net = RubberBandNet {
        sprockets,
        model: RubberBandModel::OfficeDepot64Crepe,
        count: 5,
        shaft_clearance_m: 0.005,
    };
    let bands = net.generate_bands(&bundle.constraints.connectors).unwrap();
    assert_eq!(bands.len(), 5);
    for (i, band) in bands.into_iter().enumerate() {
        bundle
            .overrides
            .components
            .rubber_bands
            .insert(format!("Test {i}"), band);
    }
    let temp = tempfile::tempdir().unwrap();
    let destination = RobotCadBundle::bundle_dir_for_project(temp.path());
    std::fs::create_dir_all(&destination).unwrap();
    std::fs::copy(
        bundle.meshes_path(),
        destination.join(&bundle.manifest.meshes_file),
    )
    .unwrap();
    bundle.bundle_dir = destination.clone();
    bundle.save().unwrap();
    let saved = RobotCadBundle::load_from_dir(&destination, None).unwrap();
    let spec = saved.compile().unwrap();
    assert_eq!(net.geometry(&spec).unwrap().strips.len(), 40);
    let (_, extra) = model.roller_guides(&saved, [&b.path, &a.path]).unwrap();
    assert!(extra.is_empty());
    let snapshot = std::path::Path::new(&directory).join("../../snapshot");
    if snapshot.join("assembly.json").is_file() {
        use ozton_onshape_import::{OnshapeAssembly, PreparedImport};
        let mut doc: OnshapeAssembly =
            serde_json::from_slice(&std::fs::read(snapshot.join("assembly.json")).unwrap())
                .unwrap();
        let source = saved.manifest.onshape.clone();
        doc.root_assembly
            .document_id
            .clone_from(&source.document_id);
        doc.root_assembly.element_id.clone_from(&source.element_id);
        let result = PreparedImport::from_onshape_snapshot(
            &doc,
            std::fs::read(saved.meshes_path()).unwrap(),
            source,
            temp.path(),
        )
        .unwrap()
        .save()
        .unwrap();
        let geometry = net
            .geometry_from_connectors(&result.bundle.constraints.connectors)
            .unwrap();
        assert_eq!(geometry.strips.len(), 40);
        net.validate_installation(&geometry).unwrap();
    }
}
