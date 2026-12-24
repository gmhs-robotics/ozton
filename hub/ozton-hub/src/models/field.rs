//! Upload each distinct field part and material combination once.
use std::{collections::BTreeMap, path::Path};

use ozton_scene::field::{self, Layout, Piece, Placement};

use super::{Model, gpu::GpuMesh, markers};
use crate::{render3d::*, scene::FieldLayout};

pub struct Assets {
    base: Group,
    fixtures: Group,
    bars: Option<Bars>,
    carriages: Group,
    initial: [Vec<Piece>; 2],
    pins: Vec<Vec<GpuMesh>>,
    cups: Vec<Vec<GpuMesh>>,
}

struct Bars {
    mesh: GpuMesh,
    mounts: Vec<(String, Mat4)>,
}
#[derive(Default)]
struct Group {
    meshes: Vec<(GpuMesh, Vec<Mat4>)>,
}
fn split_opacity(meshes: Vec<Mesh>) -> Result<Vec<GpuMesh>, String> {
    let (translucent, opaque): (Vec<_>, Vec<_>) = meshes
        .into_iter()
        .partition(|m| m.vertices.iter().any(|v| v.color[3] < 252));
    let mut out = Vec::new();
    if !opaque.is_empty() {
        out.push(GpuMesh::from_meshes(&opaque)?);
    }
    if !translucent.is_empty() {
        out.push(GpuMesh::from_meshes(&translucent)?);
    }
    Ok(out)
}
impl Group {
    fn prepare(
        model: &Model,
        layout: &Layout,
        placements: Vec<Placement>,
        mut ink: Vec<Mesh>,
    ) -> Result<Self, String> {
        let mut groups = BTreeMap::<_, Vec<Mat4>>::new();
        for part in placements {
            if let Some(tag) = part.tag {
                ink.extend(markers::goal_tags(
                    model,
                    part.root,
                    part.transform.transform_point3(Vec3::ZERO),
                    tag,
                ));
            }
            groups
                .entry((part.root, part.finish))
                .or_default()
                .push(part.transform);
        }
        let mut meshes = vec![];
        if !ink.is_empty() {
            meshes.push((GpuMesh::from_meshes(&ink)?, vec![Mat4::IDENTITY]));
        }
        for ((root, tint), transforms) in groups {
            let vertices = model.instance(layout, root, tint)?;
            for gpu in split_opacity(vertices)? {
                meshes.push((gpu, transforms.clone()));
            }
        }
        Ok(Self { meshes })
    }
    fn draw(&self) {
        for (mesh, transforms) in &self.meshes {
            for transform in transforms {
                mesh.draw(*transform);
            }
        }
    }
}
impl Assets {
    pub fn load(dir: &Path, width: f32, length: f32, goals: bool) -> Result<Self, String> {
        let base = Model::load(&dir.join("field.glb"))?;
        let game = goals
            .then(|| Model::load(&dir.join("override.glb")))
            .transpose()?;
        Self::assemble(base, game, width, length)
    }
    pub fn bundled(width: f32, length: f32, goals: bool) -> Result<Self, String> {
        let base = Model::bundled(field::FIELD)?;
        let game = goals.then(|| Model::bundled(field::FIXTURES)).transpose()?;
        Self::assemble(base, game, width, length)
    }
    fn assemble(
        model: Model,
        game: Option<Model>,
        width: f32,
        length: f32,
    ) -> Result<Self, String> {
        let layout = Layout::load()?;
        let strips = field_strips(&layout, width, length);
        let base = Group::prepare(
            &model,
            &layout,
            layout.base(width, length),
            strips.into_iter().collect(),
        )?;
        let mut fixtures = Group::default();
        let mut bars = None;
        let mut carriages = Group::default();
        let mut initial = Default::default();
        if let Some(game) = game {
            let mut fixed = layout.fixtures()?;
            let moving = fixed
                .extract_if(.., |part| part.root == "loader_body")
                .collect();
            carriages = Group::prepare(&game, &layout, moving, vec![])?;
            fixed.retain(|part| part.root != "toggle_bar");
            fixtures = Group::prepare(&game, &layout, fixed, vec![])?;
            bars = Some(Bars {
                mesh: GpuMesh::from_meshes(&toggle_bar_meshes(&game, &layout)?)?,
                mounts: field::toggle_mounts(),
            });
            initial = [field::pieces(false), field::pieces(true)];
        }
        let variants = |kind: &str, pairs: &[[&str; 2]]| {
            pairs
                .iter()
                .map(|[lower, upper]| {
                    let mut pair =
                        model.instance(&layout, &format!("{kind}_lower"), Some(lower))?;
                    pair.extend(model.instance(&layout, &format!("{kind}_upper"), Some(upper))?);
                    split_opacity(pair)
                })
                .collect::<Result<Vec<_>, String>>()
        };
        Ok(Self {
            base,
            fixtures,
            bars,
            carriages,
            initial,
            pins: variants("pin", &layout.pins)?,
            cups: variants("cup", &layout.cups)?,
        })
    }
    pub fn draw_field(&self, layout: FieldLayout) {
        match layout {
            FieldLayout::Empty => self.base.draw(),
            FieldLayout::Match | FieldLayout::Skills => {
                self.draw_field_dynamic(&self.initial[usize::from(layout == FieldLayout::Skills)]);
                self.draw_bars(None);
            }
        }
    }
    pub fn draw_bars(&self, score: Option<&ozton_sim_core::ScoreBreakdown>) {
        let Some(bars) = &self.bars else { return };
        let loaders = score.and_then(|s| s.loaders.as_ref());
        for (mesh, mounts) in &self.carriages.meshes {
            for mount in mounts {
                let pos = mount.transform_point3(Vec3::ZERO);
                let height = loaders.map_or(0., |s| s.height(pos.x > 0., pos.z < 0.));
                mesh.draw(Mat4::from_translation(Vec3::Y * height as f32) * *mount);
            }
        }
        for (key, mount) in &bars.mounts {
            let state = score
                .and_then(|s| s.toggle_states.get(key))
                .copied()
                .unwrap_or_default();
            let angle = score
                .and_then(|s| s.toggle_angles_rad.get(key))
                .copied()
                .unwrap_or_else(|| state.angle());
            let [x, y, z] = score
                .and_then(|s| s.toggle_offsets_m.get(key))
                .copied()
                .unwrap_or_default()
                .map(|v| v as f32);
            let shift = Mat4::from_translation(crate::scene::ground(x, y, z));
            bars.mesh
                .draw(shift * *mount * Mat4::from_rotation_x(angle as f32));
        }
    }

    pub fn draw_field_dynamic(&self, pieces: &[Piece]) {
        self.base.draw();
        self.fixtures.draw();
        GpuMesh::draw_instances(pieces.iter().flat_map(|p| {
            let variants = if p.is_cup { &self.cups } else { &self.pins };
            let xform = p.transform();
            variants
                .get(usize::from(p.variant))
                .into_iter()
                .flatten()
                .map(move |mesh| (mesh, xform))
        }));
    }
}
#[test]
fn bundled_field_shares_tile_and_game_piece_geometry() {
    let field = Assets::bundled(3.5668, 3.5668, true).unwrap();
    // GPS ink + opaque perimeter + translucent polycarbonate perimeter + 2 tile tints.
    assert_eq!(field.base.meshes.len(), 5);
    assert!(field.carriages.meshes.len() >= 2);
    assert_eq!(field.initial[0].len(), field.initial[1].len() + 5);
    for p in field.initial.iter().flatten() {
        assert!(p.transform().is_finite());
        assert!(
            usize::from(p.variant)
                < if p.is_cup {
                    field.cups.len()
                } else {
                    field.pins.len()
                }
        );
    }
}

/// Outward normal of the face visible from the field in the neutral (+60 deg)
/// resting pose of `override.glb`'s `toggle_bar` local frame (+X hinge, +Y up, +Z inward).
const TOGGLE_NEUTRAL_FACE: Vec3 = Vec3::new(0., 0.866_025_4, 0.5);

/// Color each 120-degree sector of `toggle_bar` so rotating the physical bar
/// brings the matching alliance face into view instead of recoloring the whole mesh.
fn toggle_bar_meshes(model: &Model, layout: &Layout) -> Result<Vec<Mesh>, String> {
    use ozton_sim_core::ToggleState;
    let parts = model
        .parts
        .get("toggle_bar")
        .ok_or_else(|| "Missing toggle_bar in field geometry".to_owned())?;
    let mut sectors = Vec::with_capacity(3);
    for (state, tint) in [
        (ToggleState::Neutral, "yellow"),
        (ToggleState::Red, "red"),
        (ToggleState::Blue, "blue"),
    ] {
        let dir =
            Mat4::from_rotation_x(-(state.angle() as f32)).transform_vector3(TOGGLE_NEUTRAL_FACE);
        let finish = layout.finish("toggle", Some(tint))?;
        sectors.push((dir, finish));
    }
    let mut meshes = Vec::with_capacity(parts.len());
    for part in parts {
        if part.material != "toggle" {
            let finish = layout.finish(&part.material, None)?;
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
            continue;
        }
        let mut vertices = Vec::with_capacity(part.mesh.indices.len());
        for tri in part.mesh.indices.as_chunks::<3>().0 {
            let idx = tri.map(usize::from);
            let centroid = (part.mesh.vertices[idx[0]].position
                + part.mesh.vertices[idx[1]].position
                + part.mesh.vertices[idx[2]].position)
                / 3.;
            let sector = Vec3::new(0., centroid.y, centroid.z);
            let (_, finish) = sectors
                .iter()
                .max_by(|a, b| sector.dot(a.0).total_cmp(&sector.dot(b.0)))
                .expect("three toggle sectors");
            let [r, g, b, a] = finish.srgb();
            let color = Color::new(r, g, b, a);
            for i in idx {
                let pos = part.mesh.vertices[i].position;
                let normal = part.normals[i];
                let v = if finish.unlit {
                    Vertex::new2(pos, Vec2::ZERO, color)
                } else {
                    let mut v = Vertex::lit(pos, normal, color, finish.metal, finish.rough);
                    v.material = surface_params(*finish, part.axis);
                    v
                };
                vertices.push(v);
            }
        }
        let indices = (0..vertices.len() as u16).collect();
        meshes.push(Mesh {
            vertices,
            indices,
            texture: None,
        });
    }
    Ok(meshes)
}

fn field_strips(layout: &Layout, width: f32, length: f32) -> [Mesh; 4] {
    markers::gps_strips(layout.perimeter_transform(width, length))
}

#[test]
fn toggle_bar_colors_each_face_to_match_state_rotation() {
    use ozton_sim_core::ToggleState;
    let layout = Layout::load().unwrap();
    let game = Model::bundled(field::FIXTURES).unwrap();
    let meshes = toggle_bar_meshes(&game, &layout).unwrap();
    let color_of = |tint: &str| {
        let [r, g, b, a] = layout.finish("toggle", Some(tint)).unwrap().srgb();
        [r, g, b, a]
    };
    for (state, expected_tint) in [
        (ToggleState::Neutral, "yellow"),
        (ToggleState::Red, "red"),
        (ToggleState::Blue, "blue"),
    ] {
        let rot = Mat4::from_rotation_x(state.angle() as f32);
        let expected = color_of(expected_tint);
        let mut matched = 0usize;
        for mesh in &meshes {
            for tri in mesh.indices.as_chunks::<3>().0 {
                let v0 = &mesh.vertices[usize::from(tri[0])];
                let v1 = &mesh.vertices[usize::from(tri[1])];
                let v2 = &mesh.vertices[usize::from(tri[2])];
                let a = rot.transform_point3(v0.position);
                let b = rot.transform_point3(v1.position);
                let c = rot.transform_point3(v2.position);
                let centroid = (a + b + c) / 3.;
                let normal = (b - a).cross(c - a).normalize_or_zero();
                if normal.dot(TOGGLE_NEUTRAL_FACE) > 0.99
                    && centroid.dot(TOGGLE_NEUTRAL_FACE) > 0.02
                    && centroid.x.abs() < 0.28
                {
                    let actual = [
                        f32::from(v0.color[0]) / 255.,
                        f32::from(v0.color[1]) / 255.,
                        f32::from(v0.color[2]) / 255.,
                        f32::from(v0.color[3]) / 255.,
                    ];
                    for (got, want) in actual.into_iter().zip(expected) {
                        assert!(
                            (got - want).abs() <= 1. / 255. + 1e-5,
                            "{state:?} top face mismatch: got {actual:?}, expected {expected:?}"
                        );
                    }
                    matched += 1;
                }
            }
        }
        assert!(
            matched > 0,
            "expected outer top face triangles for {state:?}"
        );
    }
}

#[test]
fn gps_ink_sits_inside_all_four_cad_walls() {
    let layout = Layout::load().unwrap();
    let model = Model::bundled(field::FIELD).unwrap();
    for (width, length) in [(3.5668, 3.5668), (3.4, 3.8)] {
        let transform = layout.base(width, length)[0].transform;
        for (ink, normal) in field_strips(&layout, width, length).iter().zip([
            Vec3::X,
            Vec3::Z,
            Vec3::NEG_X,
            Vec3::NEG_Z,
        ]) {
            let wall = model.parts["perimeter"]
                .iter()
                .flat_map(|part| &part.mesh.vertices)
                .map(|v| transform.transform_point3(v.position))
                .filter(|p| {
                    (0.233..0.290).contains(&p.y)
                        && p.dot(normal) > 1.5
                        && p.dot(normal.cross(Vec3::Y)).abs() < 1.4
                })
                .map(|p| p.dot(normal))
                .reduce(f32::min)
                .unwrap();
            for v in &ink.vertices {
                let gap = wall - v.position.dot(normal);
                assert!(
                    (0.0002..0.0005).contains(&gap),
                    "{normal:?} ink clearance {gap} m"
                );
            }
        }
    }
}
