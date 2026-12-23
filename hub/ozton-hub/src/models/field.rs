//! Upload each distinct field part and material combination once.
use std::{collections::BTreeMap, path::Path};

use ozton_scene::field::{self, Layout, Piece, Placement};

use super::{gpu::GpuMesh, markers, Model};
use crate::{render3d::*, scene::FieldLayout};

pub struct Assets {
    base: Group,
    fixtures: Group,
    bars: Option<Bars>,
    carriages: Group,
    initial: [Vec<Piece>; 2],
    pins: Vec<GpuMesh>,
    cups: Vec<GpuMesh>,
}

struct Bars {
    faces: Vec<GpuMesh>,
    mounts: Vec<(String, Mat4)>,
}
#[derive(Default)]
struct Group {
    meshes: Vec<(GpuMesh, Vec<Mat4>)>,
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
            meshes.push((GpuMesh::from_meshes(&vertices)?, transforms));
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
            let mut faces = vec![];
            for tint in ["yellow", "red", "blue"] {
                faces.push(GpuMesh::from_meshes(&game.instance(
                    &layout,
                    "toggle_bar",
                    Some(tint),
                )?)?);
            }
            bars = Some(Bars {
                faces,
                mounts: field::toggle_mounts(),
            });
            initial = [field::pieces(false), field::pieces(true)];
        }
        let variants = |kind: &str, pairs: &[[String; 2]]| {
            pairs
                .iter()
                .map(|[lower, upper]| {
                    let mut pair =
                        model.instance(&layout, &format!("{kind}_lower"), Some(lower))?;
                    pair.extend(model.instance(&layout, &format!("{kind}_upper"), Some(upper))?);
                    GpuMesh::from_meshes(&pair)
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
        use ozton_sim_core::ToggleState;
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
            let index = match state {
                ToggleState::Neutral => 0,
                ToggleState::Red => 1,
                ToggleState::Blue => 2,
            };
            let [x, y, z] = score
                .and_then(|s| s.toggle_offsets_m.get(key))
                .copied()
                .unwrap_or_default()
                .map(|v| v as f32);
            let shift = Mat4::from_translation(crate::scene::ground(x, y, z));
            bars.faces[index].draw(shift * *mount * Mat4::from_rotation_x(angle as f32));
        }
    }

    pub fn draw_field_dynamic(&self, pieces: &[Piece]) {
        self.base.draw();
        self.fixtures.draw();
        GpuMesh::draw_instances(pieces.iter().filter_map(|p| {
            let variants = if p.is_cup { &self.cups } else { &self.pins };
            Some((variants.get(usize::from(p.variant))?, p.transform()))
        }));
    }
}
#[test]
fn bundled_field_shares_tile_and_game_piece_geometry() {
    let field = Assets::bundled(3.5668, 3.5668, true).unwrap();
    assert_eq!(field.base.meshes.len(), 4);
    assert_eq!(
        field
            .carriages
            .meshes
            .iter()
            .map(|(_, m)| m.len())
            .sum::<usize>(),
        4
    );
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

fn field_strips(layout: &Layout, width: f32, length: f32) -> [Mesh; 4] {
    markers::gps_strips(layout.perimeter_transform(width, length))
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
