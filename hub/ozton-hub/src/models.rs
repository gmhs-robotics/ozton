//! Native, offline geometry loading. No Vsim runtime or physics dependency.
use std::{collections::BTreeMap, path::Path};

use crate::render3d::*;

mod field;
pub(crate) mod gpu;
mod markers;
pub use field::Assets;
pub(crate) mod robot;
mod surface;

use ozton_scene::field::Layout;
pub use robot::RobotModel;

pub struct Model {
    parts: BTreeMap<String, Vec<Part>>,
}
struct Part {
    mesh: Mesh,
    normals: Vec<Vec3>,
    material: String,
    axis: usize,
}
impl Model {
    pub fn load(path: &Path) -> Result<Self, crate::HubError> {
        let gltf = gltf::Gltf::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Self::parse(gltf)
    }
    fn bundled(bytes: &[u8]) -> Result<Self, crate::HubError> {
        Self::parse(gltf::Gltf::from_slice(bytes)?)
    }
    fn parse(gltf: gltf::Gltf) -> Result<Self, crate::HubError> {
        let bytes = gltf.blob.as_deref().ok_or("Expected embedded GLB buffer")?;
        let scene = gltf
            .default_scene()
            .or_else(|| gltf.scenes().next())
            .ok_or("No glTF scene")?;
        let mut parts = BTreeMap::new();
        for root in scene.nodes() {
            let name = root.name().unwrap_or("unnamed").to_owned();
            let group = parts.entry(name).or_insert_with(Vec::new);
            walk(root, Mat4::IDENTITY, bytes, group)?;
        }
        Ok(Self { parts })
    }
    fn instance(
        &self,
        layout: &Layout,
        root: &str,
        tint: Option<&str>,
    ) -> Result<Vec<Mesh>, crate::HubError> {
        let mut meshes = Vec::new();
        let parts = self
            .parts
            .get(root)
            .ok_or_else(|| format!("Missing {root} in field geometry"))?;
        for part in parts {
            let finish = layout.finish(&part.material, tint)?;
            let [r, g, b, a] = finish.srgb();
            let color = Color::new(r, g, b, a);
            let mut vertices = part.mesh.vertices.clone();
            for (vertex, &normal) in vertices.iter_mut().zip(&part.normals) {
                *vertex = if finish.unlit {
                    Vertex::new2(vertex.position, Vec2::ZERO, color)
                } else {
                    let mut v =
                        Vertex::lit(vertex.position, normal, color, finish.metal, finish.rough);
                    v.material = surface_params(finish, part.axis);
                    v
                };
            }
            meshes.push(Mesh {
                vertices,
                indices: part.mesh.indices.clone(),
                texture: None,
            });
        }
        Ok(meshes)
    }
}
fn walk(
    node: gltf::Node<'_>,
    parent: Mat4,
    bytes: &[u8],
    output: &mut Vec<Part>,
) -> Result<(), crate::HubError> {
    let local = Mat4::from_cols_array_2d(&node.transform().matrix());
    let transform = parent * local;
    if let Some(mesh) = node.mesh() {
        for primitive in mesh.primitives() {
            if primitive.mode() != gltf::mesh::Mode::Triangles {
                continue;
            }
            let reader = primitive.reader(|buffer| (buffer.index() == 0).then_some(bytes));
            let positions: Vec<Vec3> = reader
                .read_positions()
                .ok_or("GLB needs floating-point POSITION attributes")?
                .map(|p| transform.transform_point3(Vec3::from_array(p)))
                .collect();
            let indices: Vec<u32> = reader.read_indices().map_or_else(
                || (0..positions.len() as u32).collect(),
                |v| v.into_u32().collect(),
            );
            let mat = primitive.material();
            let name = mat.name().unwrap_or("").to_owned();
            let normal_transform = transform.inverse().transpose();
            let supplied_normals = reader.read_normals().map(|normals| {
                normals
                    .map(|n| {
                        normal_transform
                            .transform_vector3(Vec3::from_array(n))
                            .normalize_or_zero()
                    })
                    .collect::<Vec<_>>()
            });
            let mut indices = indices;
            if transform.determinant() < 0.0 {
                for triangle in indices.as_chunks_mut::<3>().0 {
                    triangle.swap(1, 2);
                }
            }
            let (min, max) = positions.iter().fold(
                (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY)),
                |(lo, hi), &p| (lo.min(p), hi.max(p)),
            );
            let extent = max - min;
            let axis = if extent.x >= extent.y.max(extent.z) {
                0
            } else if extent.y >= extent.z {
                1
            } else {
                2
            };
            if let Some(supplied) = supplied_normals.as_ref() {
                if positions.len() <= usize::from(u16::MAX) && supplied.len() == positions.len() {
                    let vertices = positions
                        .into_iter()
                        .map(|p| Vertex::new2(p, Vec2::ZERO, WHITE))
                        .collect();
                    let indices = indices.into_iter().map(|i| i as u16).collect();
                    output.push(Part {
                        mesh: Mesh {
                            vertices,
                            indices,
                            texture: None,
                        },
                        normals: supplied.clone(),
                        material: name,
                        axis,
                    });
                    continue;
                }
            }
            let faces = surface::prepare(&positions, &indices)?;
            for chunk in faces.chunks(usize::from(u16::MAX) / 3) {
                let mut vertices = Vec::with_capacity(chunk.len() * 3);
                let mut normals = Vec::with_capacity(chunk.len() * 3);
                for (face, reconstructed) in chunk {
                    for (&index, &normal) in face.indices.iter().zip(reconstructed) {
                        let normal = supplied_normals.as_ref().map_or(normal, |data| data[index]);
                        normals.push(normal);
                        vertices.push(Vertex::new2(positions[index], Vec2::ZERO, WHITE));
                    }
                }
                let indices = (0..vertices.len() as u16).collect();
                output.push(Part {
                    mesh: Mesh {
                        vertices,
                        indices,
                        texture: None,
                    },
                    normals,
                    material: name.clone(),
                    axis,
                });
            }
        }
    }
    for child in node.children() {
        walk(child, transform, bytes, output)?;
    }
    Ok(())
}

fn rgb(hex: u32) -> Color {
    Color::new(
        ((hex >> 16) & 255) as f32 / 255.0,
        ((hex >> 8) & 255) as f32 / 255.0,
        (hex & 255) as f32 / 255.0,
        1.0,
    )
}
