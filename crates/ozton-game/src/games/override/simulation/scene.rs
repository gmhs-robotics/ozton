//! Override geometry in glTF coordinates (+X right, +Y up, -Z forward), metres.
use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Mat4, Vec3, vec3};

pub use crate::catalog::stack::{CUP_NODES, PIN_NODES};
use crate::{
    catalog::{loader, render_geometry as geometry, stack},
    simulation::{
        field::{Alliance, CompetitionField, GamePieceKind, GamePieceSpec, MatchMode, ScoreRecord},
        games::{override_game::OverrideCompetitionField, scene::*},
    },
};
mod motion {
    use super::*;
    pub(super) fn transforms(parts: &[Moving], score: Option<&ScoreRecord>) -> Vec<Mat4> {
        let details = score
            .and_then(|s| {
                <super::super::wire::Details as serde::Deserialize>::deserialize(&s.state).ok()
            })
            .unwrap_or_default();
        parts
            .iter()
            .map(|m| {
                let mount = m.part.transform;
                if m.part.root == "loader_body" {
                    let pos = mount.transform_point3(Vec3::ZERO);
                    let height = details
                        .loaders
                        .as_ref()
                        .map_or(0., |s| s.height(pos.x > 0., pos.z < 0.));
                    return Mat4::from_translation(Vec3::Y * height as f32) * mount;
                }
                let state = details
                    .toggle_states
                    .get(&m.key)
                    .copied()
                    .unwrap_or_default();
                let angle = details
                    .toggle_angles_rad
                    .get(&m.key)
                    .copied()
                    .unwrap_or_else(|| state.angle());
                let [x, y, z] = details
                    .toggle_offsets_m
                    .get(&m.key)
                    .copied()
                    .unwrap_or_default()
                    .map(|v| v as f32);
                Mat4::from_translation(vec3(x, z, -y)) * mount * Mat4::from_rotation_x(angle as f32)
            })
            .collect()
    }
    pub(super) fn sectors(root: &str) -> Option<Sectors> {
        use super::super::ToggleState::*;
        let neutral = Vec3::new(0., 0.866_025_4, 0.5);
        (root == "toggle_bar").then(|| Sectors {
            material: "toggle",
            faces: [(Neutral, "yellow"), (Red, "red"), (Blue, "blue")]
                .into_iter()
                .map(|(state, id)| {
                    (
                        Mat4::from_rotation_x(-(state.angle() as f32)).transform_vector3(neutral),
                        id,
                    )
                })
                .collect(),
        })
    }

    /// Use the same positive rotation about local X as the physics hinge.
    pub(super) fn toggle_mounts() -> Vec<(String, Mat4)> {
        OverrideCompetitionField
            .build_spec(MatchMode::HeadToHead)
            .toggles
            .into_iter()
            .map(|t| {
                let [x, y, h] = t.center_m.map(|v| v as f32);
                let [dx, dy, _] = t.hinge_axis.map(|v| v as f32);
                (
                    t.quadrant,
                    Mat4::from_translation(vec3(x, h, -y)) * Mat4::from_rotation_y(dy.atan2(dx)),
                )
            })
            .collect()
    }
}
fn lookup<T: Copy>(table: &[(&str, T)], key: &str) -> Option<T> {
    table.iter().find(|(k, _)| *k == key).map(|(_, v)| *v)
}

pub const FIELD: &[u8] = include_bytes!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/fields/override/field.glb"
));
pub const FIXTURES: &[u8] = include_bytes!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/fields/override/override.glb"
));

pub struct Layout {
    pub pins: [[&'static str; 2]; stack::PIN_VARIANTS],
    pub cups: [[&'static str; 2]; 2],
    tags: &'static [(&'static str, usize)],
    bindings: &'static [(&'static str, &'static str)],
}

include!(concat!(env!("OUT_DIR"), "/layout.rs"));

/// Black cells, left to right, in the five Override tagCircle21h7 targets.
/// The full 9-cell grid includes the reversed border used by this family.
const APRIL_TAGS: [[u16; 9]; 5] = [
    [471, 511, 387, 395, 131, 170, 387, 511, 511],
    [479, 511, 387, 410, 155, 186, 387, 511, 463],
    [503, 511, 387, 162, 427, 386, 387, 511, 487],
    [511, 511, 387, 154, 442, 434, 387, 511, 471],
    [463, 511, 387, 170, 419, 155, 387, 511, 463],
];

impl Layout {
    const fn new(
        [yellow, blue, red, gray, clear]: [&'static str; 5],
        tags: &'static [(&'static str, usize)],
        bindings: &'static [(&'static str, &'static str)],
    ) -> Self {
        Self {
            pins: stack::pin_halves(yellow, blue, red),
            cups: stack::cup_halves(gray, clear),
            tags,
            bindings,
        }
    }
}
impl Scene for Layout {
    fn base_model(&self) -> (&'static str, &'static [u8]) {
        ("field.glb", FIELD)
    }
    fn fixture_model(&self) -> (&'static str, &'static [u8]) {
        ("override.glb", FIXTURES)
    }
    fn finish_id<'a>(&self, original: &'a str, tint: Option<&'a str>) -> &'a str {
        let id = lookup(self.bindings, original).unwrap_or(original);
        let tint = tint.filter(|_| {
            matches!(
                original,
                "alliance" | "toggle" | "perimeter" | "tile" | "pin" | "cup"
            ) || PIN_NODES.contains(&original)
                || CUP_NODES.contains(&original)
        });
        tint.unwrap_or(id)
    }
    /// All perimeter-mounted artwork shares the CAD reference span, including
    /// the difference between the wall centre and its inner optical face.
    fn perimeter_transform(&self, width: f32, length: f32) -> Mat4 {
        Mat4::from_scale(vec3(
            width / (crate::portable::WIDTH.value as f32),
            1.,
            length / (crate::portable::WIDTH.value as f32),
        ))
    }
    fn base(&self, width: f32, length: f32) -> Vec<Placement> {
        let scale = self.perimeter_transform(width, length);
        let mut placements = vec![Placement {
            root: "perimeter",
            transform: scale,
            finish: None,
            tag: None,
        }];
        for x in 0..6 {
            for z in 0..6 {
                let at = |n| (n as f32 - 2.5) * (geometry::TILE_PITCH as f32);
                let center = vec3(at(x), geometry::TILE_HEIGHT as f32, at(z));
                placements.push(Placement {
                    root: "tile",
                    transform: scale * Mat4::from_translation(center) * Mat4::from_rotation_x(PI),
                    finish: Some(if (x + z) % 2 == 0 { "tile" } else { "tile_alt" }),
                    tag: None,
                });
            }
        }
        placements
    }
    fn fixtures(&self) -> Result<(Vec<Placement>, Vec<Moving>), crate::simulation::GameError> {
        let spec = OverrideCompetitionField.build_spec(MatchMode::HeadToHead);
        let tr = |x, y, z| Mat4::from_translation(vec3(x, y, z));
        let mut out = vec![Placement {
            root: "tape",
            transform: tr(0., geometry::TAPE_HEIGHT as f32, 0.),
            finish: None,
            tag: None,
        }];
        for goal in spec.goals {
            let [x, y] = goal.center_m;
            let root = if goal.quadrant.is_none() {
                "goal_tall"
            } else if goal.alliance.is_some() {
                "goal_alliance"
            } else {
                "goal_short"
            };
            let finish = goal.alliance.map(|a| match a {
                Alliance::Blue => "blue",
                Alliance::Red => "red",
            });
            let tag = lookup(self.tags, &goal.id)
                .filter(|&i| i < 5)
                .ok_or_else(|| format!("Missing tag for {}", goal.id))?;
            out.push(Placement {
                root,
                transform: tr(x as f32, 0., -y as f32),
                finish,
                tag: Some(APRIL_TAGS[tag]),
            });
        }
        let mut moving = vec![];
        for (key, transform) in motion::toggle_mounts() {
            for root in ["toggle_mount", "toggle_bar"] {
                let part = Placement {
                    root,
                    transform,
                    finish: None,
                    tag: None,
                };
                if root == "toggle_bar" {
                    moving.push(Moving {
                        key: key.clone(),
                        part,
                    });
                } else {
                    out.push(part);
                }
            }
        }
        for side in [-1., 1.] {
            for along in [-1., 1.] {
                let transform = tr(
                    side * [loader::X as f32, loader::Y as f32][0],
                    0.,
                    along * [loader::X as f32, loader::Y as f32][1],
                ) * Mat4::from_rotation_y(side * FRAC_PI_2);
                let finish = Some(if side < 0. { "red" } else { "blue" });
                for root in ["loader_body", "loader_rail"] {
                    let part = Placement {
                        root,
                        transform,
                        finish,
                        tag: None,
                    };
                    if root == "loader_body" {
                        moving.push(Moving {
                            key: String::new(),
                            part,
                        });
                    } else {
                        out.push(part);
                    }
                }
            }
        }
        Ok((out, moving))
    }
    fn initial(&self, mode: MatchMode) -> Vec<GamePieceSpec> {
        OverrideCompetitionField.build_spec(mode).pieces
    }
    fn variants(&self) -> Vec<Variant> {
        let mut out = vec![];
        for (kind, nodes, variants) in [
            (GamePieceKind::Pin, PIN_NODES, self.pins.as_slice()),
            (GamePieceKind::Cup, CUP_NODES, self.cups.as_slice()),
        ] {
            for (i, colors) in variants.iter().enumerate() {
                out.push(Variant {
                    kind_code: kind.wire_code(),
                    variant: i as u8,
                    parts: nodes.into_iter().zip(*colors).collect(),
                });
            }
        }
        out
    }
    fn transforms(&self, parts: &[Moving], score: Option<&ScoreRecord>) -> Vec<Mat4> {
        motion::transforms(parts, score)
    }
    fn sectors(&self, root: &str) -> Option<Sectors> {
        motion::sectors(root)
    }
}
