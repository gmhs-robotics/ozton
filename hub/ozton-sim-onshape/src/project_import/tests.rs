use ozton_sim_core::ColliderShape;
use serde_json::json;

use super::*;
use crate::synthetic_onshape_fixture;

mod onshape;
mod wiring;

#[test]
fn imports_occurrence_geometry_and_preserves_the_saved_model() {
    let dir = tempfile::tempdir().unwrap();
    let assembly = dir.path().join("assembly.json");
    let glb = dir.path().join("export.glb");
    let project = dir.path().join("robot");
    let spec_path = project.join("sim_robot.json");
    fs::write(
        &assembly,
        serde_json::to_vec(&synthetic_onshape_fixture()).unwrap(),
    )
    .unwrap();

    let model = mesh_glb("pivot_arm");
    let meshes = geometry::decode_gltf(&model, None).unwrap();
    assert_eq!(meshes.len(), 1);
    assert_eq!(meshes[0].vertices.len(), 8);
    assert!((meshes[0].aabb().unwrap().max[0] - 0.24).abs() < 1e-6);
    fs::write(&glb, &model).unwrap();
    let saved = PreparedImport::from_files(&assembly, Some(&glb), Some(&spec_path))
        .unwrap()
        .save()
        .unwrap();
    let saved_spec = SimRobotSpec::read(&spec_path).unwrap();
    let cad = saved_spec.cad.as_ref().unwrap();
    assert!(cad.glb_path.starts_with("cad"));
    assert!(!cad.glb_path.is_absolute());
    let body = saved_spec
        .bodies
        .iter()
        .find(|body| {
            cad.body_occurrences[&body.id]
                .iter()
                .any(|path| path == &["pivot_arm"])
        })
        .unwrap();
    assert!(body.colliders.iter().any(|collider| {
        matches!(&collider.shape, ColliderShape::ConvexPoints { points_m } if points_m.iter().any(|p| (p[0] - 0.24).abs() < 1e-6))
    }));

    let same = PreparedImport::from_files(&assembly, Some(&glb), Some(&spec_path))
        .unwrap()
        .save()
        .unwrap();
    assert_eq!(
        saved.spec.cad.unwrap().glb_path,
        same.spec.cad.unwrap().glb_path
    );

    let original_spec = fs::read(&spec_path).unwrap();
    fs::write(&glb, mesh_glb("different_revision")).unwrap();
    assert!(PreparedImport::from_files(&assembly, Some(&glb), None).is_err());
    fs::remove_file(glb).unwrap();
    assert_eq!(fs::read(&spec_path).unwrap(), original_spec);
    assert_eq!(fs::read(project.join(&cad.glb_path)).unwrap(), model);
    assert_eq!(fs::read_dir(project.join("cad")).unwrap().count(), 1);
}

// Two tetrahedra under one occurrence-bearing parent, with one child offset.
fn mesh_glb(occurrence: &str) -> Vec<u8> {
    let vertices: [[f32; 3]; 4] = [
        [0.0, 0.0, 0.0],
        [0.04, 0.0, 0.0],
        [0.0, 0.04, 0.0],
        [0.0, 0.0, 0.04],
    ];
    let indices: [u16; 12] = [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3];
    let binary: Vec<_> = vertices
        .into_iter()
        .flatten()
        .flat_map(f32::to_le_bytes)
        .chain(indices.into_iter().flat_map(u16::to_le_bytes))
        .collect();
    let mut document = serde_json::to_vec(&json!({
        "asset": { "version": "2.0" },
        "extensionsUsed": ["PTC_onshape_metadata"],
        "buffers": [{ "byteLength": binary.len() }],
        "bufferViews": [
            { "buffer": 0, "byteLength": 48 },
            { "buffer": 0, "byteOffset": 48, "byteLength": 24 }
        ],
        "accessors": [
            {
                "bufferView": 0, "componentType": 5126, "count": 4, "type": "VEC3",
                "min": [0, 0, 0], "max": [0.04, 0.04, 0.04]
            },
            { "bufferView": 1, "componentType": 5123, "count": 12, "type": "SCALAR" }
        ],
        "meshes": [{ "primitives": [{ "attributes": { "POSITION": 0 }, "indices": 1 }] }],
        "nodes": [
            { "children": [1, 2], "extensions": { "PTC_onshape_metadata": { "id": [occurrence] } } },
            { "name": "arbitrary geometry name", "mesh": 0 },
            { "name": "offset geometry", "mesh": 0, "translation": [0.2, 0, 0] }
        ],
        "scenes": [{ "nodes": [0] }],
        "scene": 0
    }))
    .unwrap();
    document.resize(document.len().next_multiple_of(4), b' ');
    let mut glb = b"glTF".to_vec();
    glb.extend(2u32.to_le_bytes());
    glb.extend(((28 + document.len() + binary.len()) as u32).to_le_bytes());
    glb.extend((document.len() as u32).to_le_bytes());
    glb.extend(b"JSON");
    glb.extend(document);
    glb.extend((binary.len() as u32).to_le_bytes());
    glb.extend(b"BIN\0");
    glb.extend(binary);
    glb
}
