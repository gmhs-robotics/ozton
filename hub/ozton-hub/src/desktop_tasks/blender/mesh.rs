//! Share the full-resolution CAD and field meshes across all their instances.
use std::collections::BTreeMap;

use glam::Vec3;
use serde_json::json;

use super::glb::Document;
use crate::{models::gpu::GpuMeshData, render3d::MeshDraw};

impl Document {
    pub fn group(&mut self, name: &str, draws: &[MeshDraw]) -> Result<usize, String> {
        let mut children = vec![];
        for (data, matrix, _) in draws {
            if data.indices.is_empty() {
                continue;
            }
            if !matrix.is_finite() {
                return Err(format!("Invalid transform in {name}"));
            }
            let mesh = self.mesh(data)?;
            children.push(self.nodes.len());
            self.nodes
                .push(json!({"mesh": mesh, "matrix": matrix.to_cols_array()}));
        }
        if children.is_empty() {
            return Err(format!("No geometry available for {name}"));
        }
        let id = self.nodes.len();
        self.nodes.push(json!({"name":name, "children":children}));
        Ok(id)
    }

    fn mesh(&mut self, data: &GpuMeshData) -> Result<usize, String> {
        if let Some(&mesh) = self.mesh_ids.get(&data.id) {
            return Ok(mesh);
        }
        let vertices = &data.vertices;
        if vertices
            .iter()
            .any(|v| !Vec3::from_array(v.pos).is_finite())
        {
            return Err("Invalid vertex in scene".into());
        }
        let pos = self.positions(vertices.iter().map(|v| v.pos));
        let mut attributes = json!({"POSITION": pos});
        // Some field markings and the fallback chassis are deliberately unlit.
        // Omit missing normals so Blender computes geometric face normals.
        if vertices
            .iter()
            .all(|v| Vec3::from_array(v.normal).try_normalize().is_some())
        {
            let normals = vertices
                .iter()
                .map(|v| Vec3::from_array(v.normal).normalize().to_array());
            attributes["NORMAL"] = json!(self.floats(normals));
        }

        // Hub assigns finishes per face. Split indices only, keeping vertex data shared.
        let mut groups = BTreeMap::<usize, Vec<u32>>::new();
        let (triangles, remainder) = data.indices.as_chunks::<3>();
        if !remainder.is_empty() {
            return Err("Incomplete triangle in scene".into());
        }
        for face in triangles {
            if face.iter().any(|&i| i as usize >= vertices.len()) {
                return Err("Invalid triangle in scene".into());
            }
            let v = vertices[face[0] as usize];
            let [r, g, b, a] = v.color;
            let key = [r, g, b, a, v.material[0], v.material[1]];
            if !key.iter().all(|c| c.is_finite()) {
                return Err("Invalid scene material".into());
            }
            let material = self
                .finishes
                .entry(key.map(f32::to_bits))
                .or_insert_with(|| {
                    let index = self.materials.len();
                    let [r, g, b] = [r, g, b].map(|c| c.clamp(0., 1.).powf(2.2));
                    self.materials.push(json!({
                        "doubleSided": true,
                        "alphaMode": if a < 0.99 { "BLEND" } else { "OPAQUE" },
                        "pbrMetallicRoughness": {
                            "baseColorFactor":[r,g,b,a.clamp(0.,1.)],
                            "metallicFactor": v.material[0].clamp(0.,1.),
                            "roughnessFactor": v.material[1].clamp(0.,1.)
                        }
                    }));
                    index
                });
            groups.entry(*material).or_default().extend_from_slice(face);
        }
        let primitives: Vec<_> = groups.into_iter().map(|(material, indices)| {
            json!({"material": material, "indices": self.indices(&indices), "attributes": attributes})
        }).collect();
        let index = self.meshes.len();
        self.meshes.push(json!({"primitives":primitives}));
        self.mesh_ids.insert(data.id, index);
        Ok(index)
    }
}
