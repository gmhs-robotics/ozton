//! Upload each distinct field part and material combination once.
use std::{collections::BTreeMap, path::Path};

use ozton_scene::field::{Layout, Moving, Piece, Placement, Sectors};
use ozton_simulator::{games::ProjectGame, MatchMode};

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
fn split_opacity(meshes: Vec<Mesh>) -> Result<Vec<GpuMesh>, crate::HubError> {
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
    ) -> Result<Self, crate::HubError> {
        let colors = ink_colors(layout)?;
        let mut groups = BTreeMap::<_, Vec<Mat4>>::new();
        for part in placements {
            if let Some(tag) = part.tag {
                ink.extend(markers::goal_tags(
                    colors,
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
        for ((root, tint), mut transforms) in groups {
            let vertices = model.instance(layout, root, tint)?;
            if root == "tile" {
                let mut intact = vec![];
                for transform in transforms {
                    if let Some(chipped) = super::foam::chipped(&vertices, transform) {
                        meshes.push((GpuMesh::from_meshes(&chipped)?, vec![transform]));
                    } else {
                        intact.push(transform);
                    }
                }
                transforms = intact;
            }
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
    ) -> Result<Self, crate::HubError> {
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
    ) -> Result<Self, crate::HubError> {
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
    ) -> Result<Self, crate::HubError> {
        let strips = markers::gps_strips(
            ink_colors(&layout)?,
            layout.perimeter_transform(width, length),
        );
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
                self.draw_field_dynamic(self.initial_pieces(layout));
                self.draw_moving(None);
            }
        }
    }
    pub fn initial_pieces(&self, layout: FieldLayout) -> &[Piece] {
        &self.initial[usize::from(layout == FieldLayout::Skills)]
    }
    pub fn draw_moving(&self, score: Option<&ozton_simulator::ScoreRecord>) {
        for (group, transform) in self.moving_instances(score) {
            for mesh in group {
                mesh.draw(transform)
            }
        }
    }

    pub(crate) fn moving_instances(
        &self,
        score: Option<&ozton_simulator::ScoreRecord>,
    ) -> impl Iterator<Item = (&[GpuMesh], Mat4)> {
        self.moving
            .iter()
            .map(Vec::as_slice)
            .zip(self.layout.fixture_transforms(&self.parts, score))
    }

    pub fn draw_field_dynamic(&self, pieces: &[Piece]) {
        self.base.draw();
        self.fixtures.draw();
        self.draw_pieces(pieces);
    }

    pub fn piece_meshes(&self, piece: &Piece) -> &[GpuMesh] {
        self.variants
            .get(&(piece.kind_code, piece.variant))
            .map_or(&[], Vec::as_slice)
    }

    fn draw_pieces(&self, pieces: &[Piece]) {
        GpuMesh::draw_instances(pieces.iter().flat_map(|p| {
            let xform = p.transform();
            self.piece_meshes(p).iter().map(move |mesh| (mesh, xform))
        }));
    }
}

fn sector_meshes(
    model: &Model,
    layout: &Layout,
    root: &str,
    spec: Sectors,
) -> Result<Vec<Mesh>, crate::HubError> {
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
            let mut vertices = part.mesh.vertices.clone();
            for (vertex, &normal) in vertices.iter_mut().zip(&part.normals) {
                *vertex = Vertex::finished(vertex.position, normal, finish, part.axis);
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
            for i in idx {
                let pos = part.mesh.vertices[i].position;
                let normal = part.normals[i];
                let v = Vertex::finished(pos, normal, *finish, part.axis);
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

fn ink_colors(layout: &Layout) -> Result<markers::Ink, crate::HubError> {
    Ok([
        layout.finish("tagDark", None)?,
        layout.finish("tagLight", None)?,
    ])
}
