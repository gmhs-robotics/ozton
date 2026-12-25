//! Upload each distinct field part and material combination once.
use std::{collections::BTreeMap, path::Path};

use ozton_scene::field::{Layout, Moving, Piece, Placement, Sectors};
use ozton_sim_core::{games::ProjectGame, MatchMode};

use super::{gpu::GpuMesh, markers, Model};
use crate::{render3d::*, scene::FieldLayout};

pub struct Assets {
    base: Group,
    fixtures: Group,
    layout: Layout,
    parts: Vec<Moving>,
    moving: Vec<Vec<GpuMesh>>,
    initial: [Vec<Piece>; 2],
    variants: BTreeMap<(u8, u8), Vec<GpuMesh>>,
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
    pub fn load(
        game: ProjectGame,
        dir: &Path,
        width: f32,
        length: f32,
        fixtures: bool,
    ) -> Result<Self, String> {
        let layout = Layout(game);
        let base = Model::load(&dir.join(layout.base_model().0))?;
        let model = fixtures
            .then(|| Model::load(&dir.join(layout.fixture_model().0)))
            .transpose()?;
        Self::assemble(layout, base, model, width, length)
    }
    pub fn bundled(
        game: ProjectGame,
        width: f32,
        length: f32,
        fixtures: bool,
    ) -> Result<Self, String> {
        let layout = Layout(game);
        let base = Model::bundled(layout.base_model().1)?;
        let model = fixtures
            .then(|| Model::bundled(layout.fixture_model().1))
            .transpose()?;
        Self::assemble(layout, base, model, width, length)
    }
    fn assemble(
        layout: Layout,
        model: Model,
        game: Option<Model>,
        width: f32,
        length: f32,
    ) -> Result<Self, String> {
        let strips = field_strips(&layout, width, length);
        let base = Group::prepare(
            &model,
            &layout,
            layout.base(width, length),
            strips.into_iter().collect(),
        )?;
        let mut fixtures = Group::default();
        let mut moving = vec![];
        let mut parts = vec![];
        let mut initial = Default::default();
        let mut game_variants = Vec::new();
        if let Some(game) = game {
            game_variants = layout.variants();
            let (fixed, dynamic) = layout.fixtures()?;
            fixtures = Group::prepare(&game, &layout, fixed, vec![])?;
            parts = dynamic;
            for motion in &parts {
                let root = motion.part.root;
                let meshes = if let Some(sectors) = layout.sectors(root) {
                    sector_meshes(&game, &layout, root, sectors)?
                } else {
                    game.instance(&layout, root, motion.part.finish)?
                };
                moving.push(split_opacity(meshes)?);
            }
            initial = [MatchMode::HeadToHead, MatchMode::DriverSkills].map(|mode| {
                layout
                    .initial(mode)
                    .iter()
                    .enumerate()
                    .map(|(i, p)| Piece::from_spec(i, p))
                    .collect()
            });
        }
        let mut variants = BTreeMap::new();
        for variant in game_variants {
            let mut meshes = vec![];
            for (root, tint) in variant.parts {
                meshes.extend(model.instance(&layout, root, Some(tint))?);
            }
            variants.insert((variant.kind_code, variant.variant), split_opacity(meshes)?);
        }
        Ok(Self {
            layout,
            base,
            fixtures,
            moving,
            parts,
            initial,
            variants,
        })
    }
    pub fn draw_field(&self, layout: FieldLayout) {
        match layout {
            FieldLayout::Empty => self.base.draw(),
            FieldLayout::Match | FieldLayout::Skills => {
                self.draw_field_dynamic(&self.initial[usize::from(layout == FieldLayout::Skills)]);
                self.draw_moving(None);
            }
        }
    }
    pub fn draw_moving(&self, score: Option<&ozton_sim_core::ScoreRecord>) {
        if self.parts.is_empty() {
            return;
        }
        let score = score.filter(|s| s.game_id == self.layout.0.id());
        let transforms = self.layout.transforms(&self.parts, score);
        for (group, transform) in self.moving.iter().zip(transforms) {
            for mesh in group {
                mesh.draw(transform)
            }
        }
    }

    pub fn draw_field_dynamic(&self, pieces: &[Piece]) {
        self.base.draw();
        self.fixtures.draw();
        GpuMesh::draw_instances(pieces.iter().flat_map(|p| {
            let xform = p.transform();
            self.variants
                .get(&(p.kind_code, p.variant))
                .into_iter()
                .flatten()
                .map(move |mesh| (mesh, xform))
        }));
    }
}
#[test]
fn bundled_field_shares_tile_and_game_piece_geometry() {
    let field = Assets::bundled(Default::default(), 3.5668, 3.5668, true).unwrap();
    // GPS ink + opaque perimeter + translucent polycarbonate perimeter + 2 tile tints.
    assert_eq!(field.base.meshes.len(), 5);
    assert!(field.moving.len() >= 2);
    assert_eq!(field.initial[0].len(), field.initial[1].len() + 5);
    for p in field.initial.iter().flatten() {
        assert!(p.transform().is_finite());
        assert!(field.variants.contains_key(&(p.kind_code, p.variant)));
    }
}

fn sector_meshes(
    model: &Model,
    layout: &Layout,
    root: &str,
    spec: Sectors,
) -> Result<Vec<Mesh>, String> {
    let parts = model
        .parts
        .get(root)
        .ok_or_else(|| format!("Missing {root} in field geometry"))?;
    let mut sectors = Vec::new();
    for (dir, tint) in spec.faces {
        sectors.push((dir, layout.finish(spec.material, Some(tint))?));
    }
    let mut meshes = Vec::with_capacity(parts.len());
    for part in parts {
        if part.material != spec.material {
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
            let sector = centroid;
            let (_, finish) = sectors
                .iter()
                .max_by(|a, b| sector.dot(a.0).total_cmp(&sector.dot(b.0)))
                .ok_or("missing sector finishes")?;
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
fn sector_colors_follow_the_game_face_normals() {
    let layout = Layout::default();
    let game = Model::bundled(layout.fixture_model().1).unwrap();
    let (_, parts) = layout.fixtures().unwrap();
    let mut tested = 0;
    for root in parts.iter().map(|m| m.part.root) {
        let Some(spec) = layout.sectors(root) else {
            continue;
        };
        let meshes = sector_meshes(&game, &layout, root, layout.sectors(root).unwrap()).unwrap();
        for (dir, tint) in spec.faces {
            let expected = layout.finish(spec.material, Some(tint)).unwrap().srgb();
            let mut matched = 0;
            for mesh in &meshes {
                for tri in mesh.indices.as_chunks::<3>().0 {
                    let [a, b, c] = tri.map(|i| &mesh.vertices[i as usize]);
                    let normal = (b.position - a.position)
                        .cross(c.position - a.position)
                        .normalize_or_zero();
                    let centroid = (a.position + b.position + c.position) / 3.;
                    if normal.dot(dir) > 0.99 && centroid.dot(dir) > 0.02 && centroid.x.abs() < 0.28
                    {
                        for (got, want) in a.color.into_iter().zip(expected) {
                            assert!((f32::from(got) / 255. - want).abs() <= 1. / 255. + 1e-5);
                        }
                        matched += 1;
                    }
                }
            }
            assert!(matched > 0, "{root}: missing {tint} face");
            tested += 1;
        }
    }
    assert!(tested > 0);
}

#[test]
fn gps_ink_sits_inside_all_four_cad_walls() {
    let layout = Layout::default();
    let model = Model::bundled(layout.base_model().1).unwrap();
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
