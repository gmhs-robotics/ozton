//! Decode robot GLB meshes once, preserving assembly instances and Onshape occurrence paths.
use std::{collections::BTreeMap, path::Path, sync::OnceLock};

use ozton_scene::cad::{chain, chain::ViewportMesh, Variant};
use ozton_simulator::components::polycarbonate::{measure_mesh, MeshMeasurement};

use crate::{
    models::gpu::{GpuMesh, GpuVertex},
    render3d::*,
};

pub(super) struct Chain {
    pub link: GpuMesh,
}

pub(super) struct Mesh {
    pub chain: Option<Box<Chain>>,
    pub gpu: GpuMesh,
    pub min: Vec3,
    pub max: Vec3,
    pub triangles: usize,
    measurement: OnceLock<MeshMeasurement>,
}

pub(super) use ozton_scene::cad::Instance;

#[derive(Clone, PartialEq)]
struct Source {
    path: std::path::PathBuf,
    modified: std::time::SystemTime,
    sidecar: Option<Vec<u8>>,
    materials: BTreeMap<Vec<String>, String>,
}

#[derive(Clone)]
pub(super) struct Assembly {
    source: Option<Source>,
    original: std::sync::Arc<[Mat4]>,
    pub meshes: std::sync::Arc<[Option<Mesh>]>,
    pub instances: Vec<Instance>,
    pub hierarchy: std::sync::Arc<super::tree::Hierarchy>,
}

impl Assembly {
    pub fn load_with_materials(
        path: &Path,
        component_materials: &BTreeMap<Vec<String>, String>,
        previous: Option<&Self>,
    ) -> Result<Self, crate::HubError> {
        let source = path
            .metadata()
            .and_then(|m| m.modified())
            .ok()
            .map(|modified| Source {
                path: path.to_owned(),
                modified,
                sidecar: std::fs::read(path.with_file_name("materials.json")).ok(),
                materials: component_materials.clone(),
            });
        if let Some(model) = previous.filter(|a| source.is_some() && a.source == source) {
            // Pose edits change only the instance transforms. Start each edit from
            // the source frames and reuse immutable GPU buffers and measurements.
            let mut copy = model.clone();
            for (instance, &transform) in copy.instances.iter_mut().zip(copy.original.iter()) {
                instance.transform = transform;
            }
            return Ok(copy);
        }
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
        let assembly = ozton_scene::cad::load_with_materials(&gltf, path, component_materials)?;
        for name in assembly.unmatched {
            crate::app::journal::event(
                "WARN",
                "robot_model",
                format!("Using source CAD materials for {name}"),
            );
        }
        let originals: Vec<_> = gltf.meshes().collect();
        let meshes: Vec<_> = assembly
            .variants
            .iter()
            .map(|variant| Mesh::load(originals[variant.source_mesh].clone(), binary, variant))
            .collect::<Result<_, _>>()?;
        let instances: Vec<_> = assembly
            .instances
            .into_iter()
            .filter(|i| meshes[i.mesh].is_some())
            .collect();
        if instances.is_empty() {
            return Err("GLB scene contains no triangle geometry".into());
        }
        Ok(Self {
            hierarchy: std::sync::Arc::new(super::tree::Hierarchy::new(&gltf, &instances)),
            source,
            original: instances.iter().map(|i| i.transform).collect(),
            meshes: meshes.into(),
            instances,
        })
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

pub(super) struct PrimitiveData {
    pub(super) vertices: Vec<GpuVertex>,
    pub(super) indices: Vec<u32>,
}

impl PrimitiveData {
    fn chain_level(&self, min: Vec3, max: Vec3) -> Option<(GpuMesh, Box<Chain>)> {
        let triangles = self.indices.as_chunks::<3>().0.iter().map(|tri| {
            tri.map(|i| {
                let v = &self.vertices[i as usize];
                (Vec3::from_array(v.pos), Vec3::from_array(v.normal))
            })
        });
        let route = chain::recover(min, max, triangles)?;
        // One primitive has one resolved finish, including occurrence overrides.
        let finish = *self.vertices.first()?;
        let gpu = |links: chain::LinkMesh| {
            let vertices = links
                .vertices
                .into_iter()
                .map(|(p, n)| GpuVertex {
                    pos: p.to_array(),
                    normal: n.to_array(),
                    ..finish
                })
                .collect();
            GpuMesh::from_indexed(vertices, links.indices)
        };
        let link = gpu(chain::LinkMesh::single(route.pitch()));
        Some((gpu(route.mesh()), Box::new(Chain { link })))
    }
}

impl Mesh {
    /// Probe only clear candidates and selected parts. Reuse the original triangles
    /// across occurrences, independent of the level chosen for this frame.
    pub(super) fn measurement(&self) -> MeshMeasurement {
        *self
            .measurement
            .get_or_init(|| measure_mesh(self.gpu.source_triangles()))
    }

    fn load(
        mesh: gltf::Mesh<'_>,
        binary: &[u8],
        variant: &Variant,
    ) -> Result<Option<Self>, crate::HubError> {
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
            let library = ozton_scene::materials::library()?;
            let finish = variant
                .slots
                .get(primitive.index())
                .map(|id| library.get(id))
                .transpose()?;
            let bounds = primitive.bounding_box();
            let extent = Vec3::from(bounds.max) - Vec3::from(bounds.min);
            let axis = if extent.x >= extent.y.max(extent.z) {
                0
            } else if extent.y >= extent.z {
                1
            } else {
                2
            };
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
                let mut vertex = GpuVertex::lit(pos, normal.to_array(), rgba, metallic, roughness);
                if let Some(f) = finish {
                    vertex.color = f.srgb();
                    vertex.material = surface_params(f, axis);
                }
                vertices.push(vertex);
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

        let links = match prims.as_slice() {
            [part] if variant.high_strength_chain => part.chain_level(min, max),
            _ => None,
        };
        let (gpu, chain) = if let Some((level, chain)) = links {
            let part = prims.pop().expect("single chain primitive");
            (
                GpuMesh::from_indexed(part.vertices, part.indices).with_levels(
                    min,
                    max,
                    vec![(chain::LinkMesh::ERROR_M, level)],
                ),
                Some(chain),
            )
        } else {
            (super::simplify::build(&prims, min, max), None)
        };
        Ok(Some(Self {
            chain,
            triangles: gpu.triangles(),
            gpu,
            min,
            max,
            measurement: OnceLock::new(),
        }))
    }
}
