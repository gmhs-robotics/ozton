//! Override geometry in glTF coordinates (+X right, +Y up, -Z forward), metres.
use std::f32::consts::{FRAC_PI_2, PI};

use glam::{Mat4, Quat, vec3};
pub use ozton_field::catalog::stack::{CUP_NODES, PIN_NODES};
use ozton_field::catalog::{loader, render_geometry as geometry, stack};
use ozton_sim_core::{
    field::{Alliance, CompetitionField, GamePieceKind, MatchMode},
    games::override_game::OverrideCompetitionField,
};

use crate::materials::lookup;

pub const FIELD: &[u8] = include_bytes!("../../../assets/fields/override/field.glb");
pub const FIXTURES: &[u8] = include_bytes!("../../../assets/fields/override/override.glb");

pub struct Layout {
    pub pins: [[&'static str; 2]; stack::PIN_VARIANTS],
    pub cups: [[&'static str; 2]; 2],
    tags: &'static [(&'static str, usize)],
    bindings: &'static [(&'static str, &'static str)],
}

include!(concat!(env!("OUT_DIR"), "/layout.rs"));

pub struct Placement {
    pub root: &'static str,
    pub transform: Mat4,
    pub finish: Option<&'static str>,
    pub tag: Option<usize>,
}

mod piece;
pub use piece::{Piece, pieces};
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

    pub fn load() -> Result<Self, String> {
        Ok(LAYOUT)
    }
    pub fn finish(
        &self,
        original: &str,
        tint: Option<&str>,
    ) -> Result<crate::materials::Finish, String> {
        let id = lookup(self.bindings, original).unwrap_or(original);
        let tint = tint.filter(|_| {
            matches!(
                original,
                "alliance" | "toggle" | "perimeter" | "tile" | "pin" | "cup"
            ) || PIN_NODES.contains(&original)
                || CUP_NODES.contains(&original)
        });
        crate::materials::library()?.get(tint.unwrap_or(id))
    }
    /// All perimeter-mounted artwork shares the CAD reference span, including
    /// the difference between the wall centre and its inner optical face.
    pub fn perimeter_transform(&self, width: f32, length: f32) -> Mat4 {
        Mat4::from_scale(vec3(
            width / (ozton_field::portable::WIDTH.value as f32),
            1.,
            length / (ozton_field::portable::WIDTH.value as f32),
        ))
    }
    pub fn base(&self, width: f32, length: f32) -> Vec<Placement> {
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
    pub fn fixtures(&self) -> Result<Vec<Placement>, String> {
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
                tag: Some(tag),
            });
        }
        for (_, transform) in toggle_mounts() {
            for root in ["toggle_mount", "toggle_bar"] {
                out.push(Placement {
                    root,
                    transform,
                    finish: None,
                    tag: None,
                });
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
                    out.push(Placement {
                        root,
                        transform,
                        finish,
                        tag: None,
                    });
                }
            }
        }
        Ok(out)
    }
}

/// Use the same positive rotation about local X as the physics hinge.
pub fn toggle_mounts() -> Vec<(String, Mat4)> {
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
