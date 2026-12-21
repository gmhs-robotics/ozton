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
            if let Some(ids) = node
                .extension_value("PTC_onshape_metadata")
                .and_then(|data| data.get("id"))
                .and_then(|id| serde_json::from_value::<Vec<String>>(id.clone()).ok())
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

impl Mesh {
    fn load(mesh: gltf::Mesh<'_>, binary: &[u8]) -> Result<Option<Self>, String> {
        let mut vertices = Vec::new();
        let mut indices = Vec::new();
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
            let offset = vertices.len() as u32;
            let count = positions.len() as u32;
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
            let idx_start = indices.len();
            if let Some(source) = reader.read_indices() {
                let source = source.into_u32();
                if source.len() % 3 != 0 {
                    return Err("GLB mesh contains an incomplete triangle".into());
                }
                for idx in source {
                    if idx >= count {
                        return Err("GLB mesh contains an out-of-range index".into());
                    }
                    indices.push(offset + idx);
                }
            } else {
                if count % 3 != 0 {
                    return Err("GLB mesh contains an incomplete triangle".into());
                }
                indices.extend(offset..offset + count);
            }
            if !has_normals {
                for tri in indices[idx_start..].chunks_exact(3) {
                    let a = Vec3::from_array(vertices[tri[0] as usize].pos);
                    let b = Vec3::from_array(vertices[tri[1] as usize].pos);
                    let c = Vec3::from_array(vertices[tri[2] as usize].pos);
                    let fnrm = (b - a).cross(c - a).normalize_or_zero();
                    for &vi in tri {
                        let cur = Vec3::from_array(vertices[vi as usize].normal);
                        vertices[vi as usize].normal = (cur + fnrm).to_array();
                    }
                }
                for v in &mut vertices[offset as usize..] {
                    let n = Vec3::from_array(v.normal).normalize_or_zero();
                    v.normal = if n.length_squared() > 1e-6 {
                        n.to_array()
                    } else {
                        [0.0, 1.0, 0.0]
                    };
                }
            }
        }
        if indices.is_empty() {
            return Ok(None);
        }
        let vertex_count = simplify_for_viewport(&mut vertices, &mut indices);
        let gpu = GpuMesh::from_indexed(&vertices[..vertex_count], &indices)?;
        Ok(Some(Self {
            gpu,
            min,
            max,
            triangles: indices.len() / 3,
        }))
    }
}

fn simplify_for_viewport(vertices: &mut [GpuVertex], indices: &mut Vec<u32>) -> usize {
    // CAD exports can tessellate fasteners into hundreds of thousands of triangles.
    // Target a viewport-sized mesh while bounding the error relative to the part's extent.
    const TARGET_INDICES: usize = 1_800 * 3;
    const RELATIVE_ERROR: f32 = 0.005;
    if indices.len() <= TARGET_INDICES {
        return vertices.len();
    }
    let simplified = meshopt::simplify_decoder(
        indices,
        vertices,
        TARGET_INDICES,
        RELATIVE_ERROR,
        SimplifyOptions::Permissive,
        None,
    );
    if !simplified.is_empty() && simplified.len() < indices.len() {
        *indices = simplified;
    }
    meshopt::optimize_vertex_fetch_in_place(indices, vertices)
}
