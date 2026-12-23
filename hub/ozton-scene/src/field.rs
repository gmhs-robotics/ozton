//! Override geometry in glTF coordinates (+X right, +Y up, -Z forward), metres.
use std::{
    collections::BTreeMap,
    f32::consts::{FRAC_PI_2, PI},
};

use glam::{Mat4, Quat, vec3};
use ozton_sim_core::{
    field::{Alliance, CompetitionField, GamePieceKind, MatchMode},
    games::override_game::OverrideCompetitionField,
};
use serde::Deserialize;

pub const FIELD: &[u8] = include_bytes!("../../../assets/fields/override/field.glb");
pub const FIXTURES: &[u8] = include_bytes!("../../../assets/fields/override/override.glb");

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Layout {
    span: f32,
    tile_pitch: f32,
    tile_height: f32,
    tape_height: f32,
    loader: [f32; 2],
    pub pins: [[String; 2]; 5],
    pub cups: [[String; 2]; 2],
    tags: BTreeMap<String, usize>,
    bindings: BTreeMap<String, String>,
}

pub struct Placement {
    pub root: &'static str,
    pub transform: Mat4,
    pub finish: Option<&'static str>,
    pub tag: Option<usize>,
}

mod piece;
pub use piece::{Piece, pieces};
impl Layout {
    pub fn load() -> Result<Self, String> {
        let layout: Self =
            toml::from_str(include_str!("../../../assets/fields/override/layout.toml"))
                .map_err(|e| e.to_string())?;
        let lib = crate::materials::library()?;
        for id in layout
            .bindings
            .values()
            .chain(layout.pins.iter().chain(&layout.cups).flatten())
        {
            lib.get(id)?;
        }
        Ok(layout)
    }
    pub fn finish(
        &self,
        original: &str,
        tint: Option<&str>,
    ) -> Result<crate::materials::Finish, String> {
        let id = self.bindings.get(original).map_or(original, String::as_str);
        let tint = tint.filter(|_| {
            matches!(
                original,
                "alliance"
                    | "toggle"
                    | "perimeter"
                    | "tile"
                    | "pin"
                    | "cup"
                    | "pin_lower"
                    | "pin_upper"
                    | "cup_lower"
                    | "cup_upper"
            )
        });
        crate::materials::library()?.get(tint.unwrap_or(id))
    }
    /// All perimeter-mounted artwork shares the CAD reference span, including
    /// the difference between the wall centre and its inner optical face.
    pub fn perimeter_transform(&self, width: f32, length: f32) -> Mat4 {
        Mat4::from_scale(vec3(width / self.span, 1., length / self.span))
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
                let at = |n| (n as f32 - 2.5) * self.tile_pitch;
                let center = vec3(at(x), self.tile_height, at(z));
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
            transform: tr(0., self.tape_height, 0.),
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
            let tag = self
                .tags
                .get(&goal.id)
                .copied()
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
                let transform = tr(side * self.loader[0], 0., along * self.loader[1])
                    * Mat4::from_rotation_y(side * FRAC_PI_2);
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
