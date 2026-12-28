//! Share full-resolution meshes and finishes between scene instances.
use std::{collections::HashMap, io::Write};

use glam::Vec3;
use serde::Serialize;

use crate::render3d::MeshDraw;

#[derive(Serialize)]
pub(super) struct Instance {
    mesh: usize,
    transform: [[f32; 4]; 4],
}

#[derive(Serialize)]
pub(super) struct Mesh {
    offset: usize,
    vertices: usize,
    triangles: usize,
    normals: bool,
}

#[derive(Default)]
pub(super) struct Geometry {
    pub meshes: Vec<Mesh>,
    pub finishes: Vec<super::finish::Material>,
    mesh_ids: HashMap<u64, usize>,
    finish_ids: HashMap<[u32; 7], u32>,
    offset: usize,
}

impl Geometry {
    pub fn positions(
        &mut self,
        vertices: &[crate::models::gpu::GpuVertex],
        out: &mut impl Write,
    ) -> Result<usize, crate::HubError> {
        let start = self.offset;
        for vertex in vertices {
            if !Vec3::from_array(vertex.pos).is_finite() {
                return Err("Invalid animated vertex".into());
            }
            for x in vertex.pos {
                out.write_all(&x.to_le_bytes())?;
            }
        }
        self.offset += vertices.len() * 12;
        Ok(start)
    }
    pub fn group(
        &mut self,
        draws: &[MeshDraw],
        output: &mut impl Write,
    ) -> Result<Vec<Instance>, crate::HubError> {
        draws
            .iter()
            .filter(|(mesh, _, _)| !mesh.indices.is_empty())
            .map(|(data, matrix, _)| {
                if !matrix.is_finite() {
                    return Err("Invalid transform in scene".into());
                }
                let mesh = if let Some(&mesh) = self.mesh_ids.get(&data.id) {
                    mesh
                } else {
                    let mesh = self.meshes.len();
                    self.add(data, output)?;
                    self.mesh_ids.insert(data.id, mesh);
                    mesh
                };
                Ok(Instance {
                    mesh,
                    transform: matrix.to_cols_array_2d(),
                })
            })
            .collect()
    }

    // Little-endian positions, optional vertex normals, then triangles with finish indices.
    fn add(
        &mut self,
        data: &crate::models::gpu::GpuMeshData,
        output: &mut impl Write,
    ) -> Result<(), crate::HubError> {
        let vertices = &data.vertices;
        if vertices
            .iter()
            .any(|v| !Vec3::from_array(v.pos).is_finite())
        {
            return Err("Invalid vertex in scene".into());
        }
        let normals = vertices
            .iter()
            .all(|v| Vec3::from_array(v.normal).try_normalize().is_some());
        let (triangles, remainder) = data.indices.as_chunks::<3>();
        if !remainder.is_empty() {
            return Err("Incomplete triangle in scene".into());
        }
        let mut bytes = Vec::new();
        for v in vertices {
            bytes.extend(v.pos.into_iter().flat_map(f32::to_le_bytes));
        }
        if normals {
            for v in vertices {
                bytes.extend(
                    Vec3::from_array(v.normal)
                        .normalize()
                        .to_array()
                        .into_iter()
                        .flat_map(f32::to_le_bytes),
                );
            }
        }
        for face in triangles {
            if face.iter().any(|&index| index as usize >= vertices.len()) {
                return Err("Invalid triangle in scene".into());
            }
            let v = vertices[face[0] as usize];
            let [r, g, b, a] = v.color;
            let finish = [r, g, b, a, v.material[0], v.material[1], v.material[2]];
            if !finish.iter().all(|v| v.is_finite()) {
                return Err("Invalid scene material".into());
            }
            let id = match self.finish_ids.entry(finish.map(f32::to_bits)) {
                std::collections::hash_map::Entry::Occupied(entry) => *entry.get(),
                std::collections::hash_map::Entry::Vacant(entry) => {
                    let id = self.finishes.len() as u32;
                    self.finishes
                        .push(super::finish::Material::resolve(finish)?);
                    *entry.insert(id)
                }
            };
            bytes.extend(face.iter().copied().chain([id]).flat_map(u32::to_le_bytes));
        }
        output.write_all(&bytes)?;
        self.meshes.push(Mesh {
            offset: self.offset,
            vertices: vertices.len(),
            triangles: triangles.len(),
            normals,
        });
        self.offset += bytes.len();
        Ok(())
    }
}
