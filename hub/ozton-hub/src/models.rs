//! Native, offline geometry loading. No Vsim runtime or physics dependency.
use std::{collections::BTreeMap, path::Path};

use crate::render3d::*;

mod field;
mod foam;
pub(crate) mod gpu;
mod markers;
pub use field::Assets;
pub(crate) mod robot;
mod surface {
    //! Reconstruct shading across CAD triangle boundaries without rounding the mesh.
    use std::collections::HashMap;

    use crate::render3d::*;

    #[derive(Clone, Copy)]
    pub(super) struct Face {
        pub indices: [usize; 3],
        pub normal: Vec3,
    }

    const SMOOTH_COSINE: f32 = 0.866_025_4; // Preserve creases of 30 degrees or more.

    pub(super) fn prepare(
        positions: &[Vec3],
        indices: &[u32],
    ) -> Result<Vec<(Face, [Vec3; 3])>, crate::HubError> {
        // CAD exports can split vertices even on a continuous surface. Weld for
        // topology only at micron precision, retaining the original coordinates.
        let keys: Vec<_> = positions
            .iter()
            .map(|p| {
                p.to_array()
                    .map(|v| (f64::from(v) * 1_000_000.0).round() as i64)
            })
            .collect();
        let mut faces = Vec::<Face>::new();
        let mut unique = HashMap::new();
        let mut two_sided = Vec::new();
        let mut incident = HashMap::<_, Vec<usize>>::new();
        for triangle in indices.as_chunks::<3>().0 {
            let vertices = triangle.map(|v| v as usize);
            let [Some(&a), Some(&b), Some(&c)] = vertices.map(|v| positions.get(v)) else {
                return Err("GLB index outside POSITION".into());
            };
            let normal = (b - a).cross(c - a).normalize_or_zero();
            let mut key = vertices.map(|v| keys[v]);
            key.sort_unstable();
            if normal == Vec3::ZERO || key[0] == key[1] || key[1] == key[2] {
                continue;
            }
            let index = faces.len();
            let &mut slot = unique.entry(key).or_insert(index);
            if slot != index {
                if faces[slot].normal.dot(normal) < 0.0 {
                    two_sided[slot] = true;
                }
                continue;
            }
            for v in vertices {
                incident.entry(keys[v]).or_default().push(index);
            }
            faces.push(Face {
                indices: vertices,
                normal,
            });
            two_sided.push(false);
        }

        // A duplicate with opposite winding describes one thin surface. Use the
        // winding of neighboring single-sided faces, when the export has any.
        for (i, doubled) in two_sided.iter().copied().enumerate() {
            if !doubled {
                continue;
            }
            let face = &faces[i];
            let neighbors = face.indices.iter().flat_map(|&v| &incident[&keys[v]]);
            let alignment: f32 = neighbors
                .filter(|&&j| !two_sided[j])
                .map(|&j| faces[j].normal.dot(face.normal))
                .filter(|dot| dot.abs() >= SMOOTH_COSINE)
                .sum();
            if alignment < 0.0 || (alignment == 0.0 && face.normal.dot(vec3(0.4, 1.0, 0.6)) < 0.0) {
                faces[i].indices.swap(1, 2);
                faces[i].normal = -faces[i].normal;
            }
        }

        Ok(faces
            .iter()
            .map(|&face| {
                let normals = face.indices.map(|v| {
                    incident[&keys[v]]
                        .iter()
                        .filter_map(|&i| {
                            let neighbor = faces[i];
                            if neighbor.normal.dot(face.normal) < SMOOTH_COSINE {
                                return None;
                            }
                            // Corner angle weights avoid bias from denser tessellation.
                            let corner =
                                neighbor.indices.iter().position(|&j| keys[j] == keys[v])?;
                            let origin = positions[neighbor.indices[corner]];
                            let p = positions[neighbor.indices[(corner + 1) % 3]] - origin;
                            let q = positions[neighbor.indices[(corner + 2) % 3]] - origin;
                            Some(neighbor.normal * p.cross(q).length().atan2(p.dot(q)))
                        })
                        .sum::<Vec3>()
                        .try_normalize()
                        .unwrap_or(face.normal)
                });
                (face, normals)
            })
            .collect())
    }
}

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
            let mut vertices = part.mesh.vertices.clone();
            for (vertex, &normal) in vertices.iter_mut().zip(&part.normals) {
                *vertex = Vertex::finished(vertex.position, normal, finish, part.axis);
            }
            let mut mesh = Mesh {
                vertices,
                indices: part.mesh.indices.clone(),
                texture: None,
            };
            if finish.surface == ozton_scene::texture::Surface::Foam {
                foam::bevel(&mut mesh);
            }
            meshes.push(mesh);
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
