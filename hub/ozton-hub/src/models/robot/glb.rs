//! Decode robot GLB meshes once, preserving assembly instances and Onshape occurrence paths.
use std::path::Path;

use meshopt::{DecodePosition, SimplifyOptions};

use crate::{
    models::gpu::{GpuMesh, GpuVertex},
    render3d::*,
};

impl DecodePosition for GpuVertex {
    fn decode_position(&self) -> [f32; 3] {
        self.pos
    }
}

pub(super) struct Mesh {
    pub gpu: GpuMesh,
    pub min: Vec3,
    pub max: Vec3,
    pub triangles: usize,
}

pub(super) struct Instance {
    pub mesh: usize,
    pub transform: Mat4,
    pub path: Vec<String>,
    pub nodes: Vec<usize>,
}

pub(super) struct Assembly {
    pub meshes: Vec<Option<Mesh>>,
    pub instances: Vec<Instance>,
}

impl Assembly {
    pub fn load(path: &Path) -> Result<Self, String> {
        let gltf = gltf::Gltf::open(path).map_err(|error| {
            let message = error.to_string();
            if message.contains("bufferView: Missing data") {
                format!(
                    "{}: Export the GLB without compressed mesh accessors",
                    path.display()
                )
            } else {
                format!("{}: {message}", path.display())
            }
        })?;
        let binary = gltf.blob.as_deref().ok_or("Expected embedded GLB buffer")?;
        let scene = gltf
            .default_scene()
            .or_else(|| gltf.scenes().next())
            .ok_or("No GLB scene")?;
        let meshes: Vec<_> = gltf
            .meshes()
            .map(|mesh| Mesh::load(mesh, binary))
            .collect::<Result<_, _>>()?;
        let mut instances = Vec::new();
        let mut stack: Vec<_> = scene
            .nodes()
            .map(|node| (node, Mat4::IDENTITY, Vec::new(), Vec::new()))
            .collect();
        let mut visited = std::collections::HashSet::new();
        while let Some((node, parent, mut path, mut nodes)) = stack.pop() {
            if !visited.insert(node.index()) {
                return Err("GLB scene contains a cycle or shared node".into());
            }
            if let Some(ids) =
                ozton_sim_onshape::resolve_node_occurrence(&node, !path.is_empty())
            {
                path = ids;
            }
            nodes.push(node.index());
            let transform = parent * Mat4::from_cols_array_2d(&node.transform().matrix());
            if let Some(mesh) = node.mesh() {
                if meshes[mesh.index()].is_some() {
                    instances.push(Instance {
                        mesh: mesh.index(),
                        transform,
                        path: path.clone(),
                        nodes: nodes.clone(),
                    });
                }
            }
            stack.extend(
                node.children()
                    .map(|child| (child, transform, path.clone(), nodes.clone())),
            );
        }
        if instances.is_empty() {
            return Err("GLB scene contains no triangle geometry".into());
        }
        Ok(Self { meshes, instances })
    }

    pub fn bounds(&self, transform: Mat4) -> (Vec3, Vec3) {
        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = Vec3::splat(f32::NEG_INFINITY);
        for instance in &self.instances {
            let mesh = self.meshes[instance.mesh].as_ref().unwrap();
            let world = transform * instance.transform;
            for x in [mesh.min.x, mesh.max.x] {
                for y in [mesh.min.y, mesh.max.y] {
                    for z in [mesh.min.z, mesh.max.z] {
                        let p = world.transform_point3(vec3(x, y, z));
                        min = min.min(p);
                        max = max.max(p);
                    }
                }
            }
        }
        (min, max)
    }
}

struct PrimitiveData {
    vertices: Vec<GpuVertex>,
    indices: Vec<u32>,
}

impl Mesh {
    fn load(mesh: gltf::Mesh<'_>, binary: &[u8]) -> Result<Option<Self>, String> {
        let mut prims: Vec<PrimitiveData> = Vec::new();
        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = Vec3::splat(f32::NEG_INFINITY);
        for primitive in mesh
            .primitives()
            .filter(|p| p.mode() == gltf::mesh::Mode::Triangles)
        {
            let reader = primitive.reader(|buffer| (buffer.index() == 0).then_some(binary));
            let Some(positions) = reader.read_positions() else {
                continue;
            };
            let pbr = primitive.material().pbr_metallic_roughness();
            let rgba = pbr.base_color_factor();
            let metallic = pbr.metallic_factor().clamp(0.0, 1.0);
            let roughness = pbr.roughness_factor().clamp(0.22, 0.88);
            let mut normals = reader.read_normals();
            let has_normals = normals.is_some();
            let count = positions.len() as u32;
            let mut vertices = Vec::with_capacity(count as usize);
            for pos in positions {
                let p = Vec3::from_array(pos);
                if !p.is_finite() {
                    return Err("GLB mesh contains a nonfinite vertex".into());
                }
                min = min.min(p);
                max = max.max(p);
                let normal = normals
                    .as_mut()
                    .and_then(Iterator::next)
                    .map(Vec3::from_array)
                    .map(Vec3::normalize_or_zero)
                    .unwrap_or(Vec3::ZERO);
                vertices.push(GpuVertex::lit(
                    pos,
                    normal.to_array(),
                    rgba,
                    metallic,
                    roughness,
                ));
            }
            let mut indices = Vec::new();
            if let Some(source) = reader.read_indices() {
                let source = source.into_u32();
                if source.len() % 3 != 0 {
                    return Err("GLB mesh contains an incomplete triangle".into());
                }
                indices.reserve(source.len());
                for idx in source {
                    if idx >= count {
                        return Err("GLB mesh contains an out-of-range index".into());
                    }
                    indices.push(idx);
                }
            } else {
                if count % 3 != 0 {
                    return Err("GLB mesh contains an incomplete triangle".into());
                }
                indices.extend(0..count);
            }
            if indices.is_empty() {
                continue;
            }
            if !has_normals {
                for tri in indices.as_chunks::<3>().0 {
                    let a = Vec3::from_array(vertices[tri[0] as usize].pos);
                    let b = Vec3::from_array(vertices[tri[1] as usize].pos);
                    let c = Vec3::from_array(vertices[tri[2] as usize].pos);
                    let fnrm = (b - a).cross(c - a).normalize_or_zero();
                    for &vi in tri {
                        let cur = Vec3::from_array(vertices[vi as usize].normal);
                        vertices[vi as usize].normal = (cur + fnrm).to_array();
                    }
                }
                for v in &mut vertices {
                    let n = Vec3::from_array(v.normal).normalize_or_zero();
                    v.normal = if n.length_squared() > 1e-6 {
                        n.to_array()
                    } else {
                        [0.0, 1.0, 0.0]
                    };
                }
            }
            prims.push(PrimitiveData { vertices, indices });
        }
        if prims.is_empty() {
            return Ok(None);
        }

        // Simplify per material primitive BEFORE merging so small colored details (motor
        // cartridges, badges, inserts) stay 100% raw CAD and simplification can never bleed
        // colors or crack seams across material boundaries.
        simplify_primitives_for_viewport(&mut prims);

        let total_verts: usize = prims.iter().map(|p| p.vertices.len()).sum();
        let total_indices: usize = prims.iter().map(|p| p.indices.len()).sum();
        let mut vertices = Vec::with_capacity(total_verts);
        let mut indices = Vec::with_capacity(total_indices);
        for p in prims {
            let offset = vertices.len() as u32;
            vertices.extend(p.vertices);
            indices.extend(p.indices.into_iter().map(|i| offset + i));
        }

        meshopt::optimize_vertex_cache_in_place(&mut indices, vertices.len());
        let vertex_count = meshopt::optimize_vertex_fetch_in_place(&mut indices, &mut vertices);
        let gpu = GpuMesh::from_indexed(&vertices[..vertex_count], &indices)?;
        Ok(Some(Self {
            gpu,
            min,
            max,
            triangles: indices.len() / 3,
        }))
    }
}

fn simplify_primitives_for_viewport(prims: &mut [PrimitiveData]) {
    // Hardware GPU instancing draws each unique mesh once regardless of instance count, so we can
    // keep up to 12k triangles per unique CAD mesh while leaving all small detail primitives
    // (<= 1,500 tris) 100% untouched exact CAD.
    const MAX_MESH_TRIS: usize = 12_000;
    const RAW_PRIM_FLOOR_TRIS: usize = 1_500;
    const RELATIVE_ERROR: f32 = 0.0012;

    let total_tris: usize = prims.iter().map(|p| p.indices.len() / 3).sum();
    if total_tris <= MAX_MESH_TRIS {
        return;
    }

    let light_tris: usize = prims
        .iter()
        .map(|p| p.indices.len() / 3)
        .filter(|&t| t <= RAW_PRIM_FLOOR_TRIS)
        .sum();
    let heavy_tris: usize = total_tris.saturating_sub(light_tris);
    if heavy_tris == 0 {
        return;
    }
    let heavy_budget = MAX_MESH_TRIS.saturating_sub(light_tris).max(4_000);

    for p in prims.iter_mut() {
        let p_tris = p.indices.len() / 3;
        if p_tris <= RAW_PRIM_FLOOR_TRIS {
            continue;
        }
        let target_tris = ((p_tris as f64 / heavy_tris as f64) * heavy_budget as f64)
            .round()
            .clamp(RAW_PRIM_FLOOR_TRIS as f64, p_tris as f64) as usize;
        let target_indices = target_tris * 3;
        if p.indices.len() <= target_indices {
            continue;
        }
        let mut simplified = meshopt::simplify_decoder(
            &p.indices,
            &p.vertices,
            target_indices,
            RELATIVE_ERROR,
            SimplifyOptions::None,
            None,
        );
        if simplified.is_empty() || simplified.len() > target_indices * 2 {
            let permissive = meshopt::simplify_decoder(
                &p.indices,
                &p.vertices,
                target_indices,
                RELATIVE_ERROR * 2.0,
                SimplifyOptions::Permissive,
                None,
            );
            if !permissive.is_empty()
                && (simplified.is_empty() || permissive.len() < simplified.len())
            {
                simplified = permissive;
            }
        }
        if !simplified.is_empty() && simplified.len() < p.indices.len() {
            p.indices = simplified;
            let used = meshopt::optimize_vertex_fetch_in_place(&mut p.indices, &mut p.vertices);
            p.vertices.truncate(used);
        }
    }
}
