//! Native, offline geometry loading. No Vsim runtime or physics dependency.
use std::{collections::BTreeMap, path::Path};

use crate::render3d::*;

pub(crate) mod gpu;
mod markers;
mod robot;
mod surface;

use gpu::GpuMesh;
pub use robot::RobotModel;

pub struct Model {
    parts: BTreeMap<String, Vec<Part>>,
}
struct Part {
    mesh: Mesh,
    normals: Vec<Vec3>,
    base: Color,
    material: String,
}
impl Model {
    pub fn load(path: &Path) -> Result<Self, String> {
        let gltf = gltf::Gltf::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Self::parse(gltf)
    }
    fn bundled(bytes: &[u8]) -> Result<Self, String> {
        Self::parse(gltf::Gltf::from_slice(bytes).map_err(|e| e.to_string())?)
    }
    fn parse(gltf: gltf::Gltf) -> Result<Self, String> {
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
    pub fn has(&self, name: &str) -> bool {
        self.parts.contains_key(name)
    }
    pub fn instance(&self, root: Option<&str>, transform: Mat4, tint: Option<Color>) -> Vec<Mesh> {
        let mut meshes = Vec::new();
        for (name, parts) in &self.parts {
            if root.is_some_and(|v| v != name) {
                continue;
            }
            for part in parts {
                let mut vertices = part.mesh.vertices.clone();
                let base = tint
                    .filter(|_| {
                        matches!(
                            part.material.as_str(),
                            "goal" | "alliance" | "perimeter" | "pin" | "cup" | "toggle"
                        )
                    })
                    .unwrap_or(part.base);
                let normal_transform = transform.inverse().transpose();
                let (metallic, roughness, unlit) = match part.material.as_str() {
                    "tagDark" | "tagLight" | "tape" | "tapeRed" | "tapeBlue" => (0.0, 1.0, true),
                    "steel" => (0.78, 0.34, false),
                    "perimeter" => (0.35, 0.45, false),
                    "clear" => (0.05, 0.18, false),
                    "pin" | "cup" | "toggle" | "alliance" => (0.04, 0.40, false),
                    "goal" | "mount" => (0.10, 0.50, false),
                    _ => (0.08, 0.56, false),
                };
                for (vertex, normal) in vertices.iter_mut().zip(&part.normals) {
                    vertex.position = transform.transform_point3(vertex.position);
                    if unlit {
                        *vertex = Vertex::new2(vertex.position, Vec2::ZERO, base);
                    } else {
                        let n = normal_transform
                            .transform_vector3(*normal)
                            .normalize_or_zero();
                        *vertex = Vertex::lit(vertex.position, n, base, metallic, roughness);
                    }
                }
                let mut indices = part.mesh.indices.clone();
                if transform.determinant() < 0.0 {
                    for tri in indices.as_chunks_mut::<3>().0 {
                        tri.swap(1, 2);
                    }
                }
                meshes.push(Mesh {
                    vertices,
                    indices,
                    texture: None,
                });
            }
        }
        meshes
    }
}
fn walk(
    node: gltf::Node<'_>,
    parent: Mat4,
    bytes: &[u8],
    output: &mut Vec<Part>,
) -> Result<(), String> {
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
            let [r, g, b, a] = mat.pbr_metallic_roughness().base_color_factor();
            let base = match name.as_str() {
                "tagDark" => Color::new(0.05, 0.06, 0.07, 1.0),
                "tagLight" => rgb(16053492),
                "tape" => rgb(15856113),
                "tapeRed" => rgb(13707826),
                "tapeBlue" => rgb(2907094),
                "goal" => rgb(3158584),
                "mount" => rgb(2763568),
                "steel" => rgb(12830671),

                "clear" => Color::new(0.65, 0.82, 0.9, 0.55),
                _ => Color::new(r, g, b, a),
            };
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
            let faces = surface::prepare(&positions, &indices)?;
            // Macroquad's internal QuadGl geometry buffer caps at 10,000 vertices / 5,000 indices.
            for chunk in faces.chunks(1_500) {
                let mut vertices = Vec::with_capacity(chunk.len() * 3);
                let mut normals = Vec::with_capacity(chunk.len() * 3);
                for (face, reconstructed) in chunk {
                    for (&index, &normal) in face.indices.iter().zip(reconstructed) {
                        let normal = supplied_normals.as_ref().map_or(normal, |data| data[index]);
                        normals.push(normal);
                        vertices.push(Vertex::new2(positions[index], Vec2::ZERO, base));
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
                    base,
                    material: name.clone(),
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

pub struct Assets {
    pub field: GpuMesh,
    fixtures: GpuMesh,
    pub pieces: GpuMesh,
    pub goal_pins: GpuMesh,
    pub pin_variants: [GpuMesh; 5],
    pub cup_variants: [GpuMesh; 2],
}
impl Assets {
    pub fn load(
        dir: &Path,
        width: f32,
        length: f32,
        goals: bool,
        _initial_objects: bool,
    ) -> Result<Self, String> {
        let field = Model::load(&dir.join("field.glb"))?;
        let game = if goals {
            Some(Model::load(&dir.join("override.glb"))?)
        } else {
            None
        };
        Self::assemble(field, game, width, length)
    }
    pub fn bundled(width: f32, length: f32, goals: bool) -> Result<Self, String> {
        let field = Model::bundled(include_bytes!("../models/field.glb"))?;
        let game = if goals {
            Some(Model::bundled(include_bytes!("../models/override.glb"))?)
        } else {
            None
        };
        Self::assemble(field, game, width, length)
    }
    fn assemble(
        field: Model,
        game: Option<Model>,
        width: f32,
        length: f32,
    ) -> Result<Self, String> {
        let mut meshes = Vec::new();
        let mut pieces = Vec::new();
        let mut goal_pins = Vec::new();
        let tr = |x, y, z| Mat4::from_translation(vec3(x, y, z));
        let scale = Mat4::from_scale(vec3(width / 3.5668, 1.0, length / 3.5668));
        let tile_shades = [rgb(0x37383D), rgb(0x42434A)];
        let red = rgb(13707826);
        let blue = rgb(2907094);
        let neutral = rgb(3158584);
        if !field.has("perimeter") || !field.has("tile") {
            return Err("Missing perimeter or tile component".into());
        }
        meshes.extend(field.instance(Some("perimeter"), scale, Some(rgb(0xAEB3BC))));
        let field_span = 2.0 * crate::field_map::field_map().gps.inner_wall_m;
        let strip_scale = Mat4::from_scale(vec3(width / field_span, 1.0, length / field_span));
        meshes.extend(markers::gps_strips(strip_scale));
        for column in 0..6 {
            for row in 0..6 {
                let center = tr(
                    (column as f32 - 2.5) * 0.598058,
                    0.000711,
                    (row as f32 - 2.5) * 0.598058,
                );
                let tile = tile_shades[(column + row) % 2];
                meshes.extend(field.instance(
                    Some("tile"),
                    scale * center * Mat4::from_rotation_x(std::f32::consts::PI),
                    Some(tile),
                ));
            }
        }
        let mut fixtures = Vec::new();
        if let Some(game) = game {
            let yellow = rgb(15779114);
            // Tag IDs follow the official Override Appendix A field map.
            let goals = [
                (-0.5981, 1.1961, "goal_short", neutral, 4),
                (0.5981, 1.1961, "goal_alliance", blue, 3),
                (-1.1961, 0.5981, "goal_short", neutral, 1),
                (1.1961, 0.5981, "goal_alliance", blue, 2),
                (0.0, 0.0, "goal_tall", neutral, 0),
                (-1.1961, -0.5981, "goal_alliance", red, 2),
                (1.1961, -0.5981, "goal_short", neutral, 1),
                (-0.5981, -1.1961, "goal_alliance", red, 3),
                (0.5981, -1.1961, "goal_short", neutral, 4),
            ];
            for (x, y, root, color, tag_id) in goals {
                let origin = vec3(x, 0.0, -y);
                let tint = (root == "goal_alliance").then_some(color);
                fixtures.extend(game.instance(Some(root), Mat4::from_translation(origin), tint));
                fixtures.extend(markers::goal_tags(&game, root, origin, tag_id));
            }
            // Exported tape already shares the field's X/Z orientation.
            fixtures.extend(game.instance(Some("tape"), tr(0.0, 0.0015, 0.0), None));
            // Use actual separately modeled upper/lower halves. Match and Skills
            // share all loose objects; Skills starts with empty goals.
            let pin_meshes = |pose: Mat4, lower: u32, upper: u32| {
                let mut out = field.instance(Some("pin_lower"), pose, Some(rgb(lower)));
                out.extend(field.instance(Some("pin_upper"), pose, Some(rgb(upper))));
                out
            };
            for pin in crate::layout::PINS {
                let q = Quat::from_xyzw(pin.q[0], pin.q[1], pin.q[2], pin.q[3]).normalize();
                let height = if pin.goal {
                    if pin.x == 0.0 && pin.z == 0.0 {
                        0.2227
                    } else {
                        0.1465
                    }
                } else {
                    0.0395
                };
                let pose = tr(pin.x, height, pin.z) * Mat4::from_quat(q);
                let target = if pin.goal {
                    &mut goal_pins
                } else {
                    &mut pieces
                };
                target.extend(pin_meshes(pose, pin.lower, pin.upper));
            }
            for cup in crate::layout::CUPS {
                let pose = tr(cup.x, 0.0825, cup.z) * Mat4::from_rotation_y(cup.yaw);
                let mut clear = rgb(crate::layout::CLEAR);
                clear.a = 0.50;
                let grey = rgb(crate::layout::GREY);
                let (lower, upper) = if cup.flipped {
                    (clear, grey)
                } else {
                    (grey, clear)
                };
                pieces.extend(field.instance(Some("cup_lower"), pose, Some(lower)));
                pieces.extend(field.instance(Some("cup_upper"), pose, Some(upper)));
                if let Some((lower, upper)) = cup.nested {
                    pieces.extend(pin_meshes(pose * tr(0.0, 0.085, 0.0), lower, upper));
                }
            }
            for (x, z, yaw) in [
                (0.0, -1.815, 0.0),
                (0.0, 1.815, 0.0),
                (1.815, 0.0, std::f32::consts::FRAC_PI_2),
                (-1.815, 0.0, std::f32::consts::FRAC_PI_2),
            ] {
                let transform = tr(x, 0.3176, z) * Mat4::from_rotation_y(yaw);
                fixtures.extend(game.instance(Some("toggle_mount"), transform, None));
                fixtures.extend(game.instance(Some("toggle_bar"), transform, Some(yellow)));
            }
            for side in [-1.0f32, 1.0] {
                for along in [-1.0f32, 1.0] {
                    let transform = tr(side * 1.7342, 0.0, along * 1.4926)
                        * Mat4::from_rotation_y(side * std::f32::consts::FRAC_PI_2);
                    fixtures.extend(game.instance(
                        Some("loader_body"),
                        transform,
                        Some(if side < 0.0 { red } else { blue }),
                    ));
                    fixtures.extend(game.instance(Some("loader_rail"), transform, None));
                }
            }
        }
        let pin_mesh_pair = |lower: u32, upper: u32| -> Result<GpuMesh, String> {
            let mut out = field.instance(Some("pin_lower"), Mat4::IDENTITY, Some(rgb(lower)));
            out.extend(field.instance(Some("pin_upper"), Mat4::IDENTITY, Some(rgb(upper))));
            GpuMesh::from_mq_meshes(&out)
        };
        let cup_mesh_pair = |flipped: bool| -> Result<GpuMesh, String> {
            let mut clear = rgb(crate::layout::CLEAR);
            clear.a = 0.50;
            let grey = rgb(crate::layout::GREY);
            let (lower, upper) = if flipped {
                (clear, grey)
            } else {
                (grey, clear)
            };
            let mut out = field.instance(Some("cup_lower"), Mat4::IDENTITY, Some(lower));
            out.extend(field.instance(Some("cup_upper"), Mat4::IDENTITY, Some(upper)));
            GpuMesh::from_mq_meshes(&out)
        };
        let pin_variants = [
            pin_mesh_pair(crate::layout::YELLOW, crate::layout::YELLOW)?,
            pin_mesh_pair(crate::layout::BLUE, crate::layout::YELLOW)?,
            pin_mesh_pair(crate::layout::RED, crate::layout::YELLOW)?,
            pin_mesh_pair(crate::layout::BLUE, crate::layout::RED)?,
            pin_mesh_pair(crate::layout::RED, crate::layout::BLUE)?,
        ];
        let cup_variants = [cup_mesh_pair(false)?, cup_mesh_pair(true)?];
        Ok(Self {
            field: GpuMesh::from_mq_meshes(&meshes)?,
            fixtures: GpuMesh::from_mq_meshes(&fixtures)?,
            pieces: GpuMesh::from_mq_meshes(&pieces)?,
            goal_pins: GpuMesh::from_mq_meshes(&goal_pins)?,
            pin_variants,
            cup_variants,
        })
    }
    pub fn draw_field(&self, layout: crate::scene::FieldLayout) {
        self.field.draw(Mat4::IDENTITY);
        if layout != crate::scene::FieldLayout::Empty {
            self.fixtures.draw(Mat4::IDENTITY);
            self.pieces.draw(Mat4::IDENTITY);
        }
        if layout == crate::scene::FieldLayout::Match {
            self.goal_pins.draw(Mat4::IDENTITY);
        }
    }
    pub fn draw_field_dynamic(&self, pieces: &[crate::scene::DynamicPiece]) {
        self.field.draw(Mat4::IDENTITY);
        self.fixtures.draw(Mat4::IDENTITY);
        // Draw opaque pins first, then translucent cups so nested pins remain visible inside cups.
        let pins = pieces.iter().filter(|p| !p.is_cup).map(|p| {
            let mesh = &self.pin_variants[(p.variant as usize).min(self.pin_variants.len() - 1)];
            let q = Quat::from_xyzw(p.q[0], p.q[1], p.q[2], p.q[3]).normalize();
            let world = Mat4::from_translation(crate::scene::ground(p.x_m, p.y_m, p.z_m))
                * Mat4::from_quat(q);
            (mesh, world)
        });
        GpuMesh::draw_instances(pins);
        let cups = pieces.iter().filter(|p| p.is_cup).map(|p| {
            let mesh = &self.cup_variants[(p.variant as usize).min(self.cup_variants.len() - 1)];
            let q = Quat::from_xyzw(p.q[0], p.q[1], p.q[2], p.q[3]).normalize();
            let world = Mat4::from_translation(crate::scene::ground(p.x_m, p.y_m, p.z_m))
                * Mat4::from_quat(q);
            (mesh, world)
        });
        GpuMesh::draw_instances(cups);
    }
}
