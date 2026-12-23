//! SG11 and RSC2/RSC4. Both chutes draw from one alliance inventory.
use rapier3d_f64::math::Rotation;

use super::{Alliance, FieldSpec, is_skills, layout::*};
use crate::{
    ColliderShape, GamePieceSpec,
    field::{
        StaticObstacleSpec,
        judging::{Action, Frame, Phase},
    },
};

// Loader centerlines and upper lip measured on the supplied field mesh, metres.
const X: f64 = 1.7342;
const Y: f64 = 1.4926;
const TOP: f64 = 0.372865;

pub(super) fn install(field: &mut FieldSpec) {
    for x in [-X, X] {
        for y in [-Y, Y] {
            // Simple solid guides with a clear top and a robot-facing bottom exit.
            let mut guide = |pos_m, half_extents_m| {
                field.static_obstacles.push(StaticObstacleSpec {
                    id: format!("loader_{}", field.static_obstacles.len()),
                    pos_m,
                    quat_xyzw: Rotation::IDENTITY.to_array(),
                    shape: ColliderShape::Box { half_extents_m },
                    material: crate::ContactMaterial::FieldPlastic,
                    restitution: 0.14,
                });
            };
            for side in [-1., 1.] {
                guide([x, y + side * 0.052, TOP / 2.], [0.046, 0.004, TOP / 2.]);
            }
            guide([x.signum() * 1.690, y, TOP - 0.04], [0.002, 0.048, 0.04]);
        }
    }
}

#[derive(Default)]
pub(super) struct Stock {
    used: [u8; 3],
    pub last: Option<String>,
}

const COLORS: [(&str, u8); 3] = [
    ("red", PIN_VAR_RED_YELLOW),
    ("blue", PIN_VAR_BLUE_YELLOW),
    ("yellow", PIN_VAR_YELLOW),
];

impl Stock {
    pub fn actions(&self, f: &Frame<'_>) -> Vec<Action> {
        let skills = is_skills(f.field.mode);
        if f.phase == Phase::Disabled || !skills && f.phase != Phase::Driver {
            return Vec::new();
        }
        let counts: [u8; 3] = if skills {
            [3, 4, 0]
        } else if f.robot.alliance == Alliance::Red {
            [10, 0, 1]
        } else {
            [0, 10, 1]
        };
        let mut actions = vec![];
        for (i, (color, _)) in COLORS.iter().enumerate() {
            let remaining = counts[i].saturating_sub(self.used[i]);
            if remaining == 0 {
                continue;
            }
            for end in ["north", "south"] {
                actions.push(Action {
                    id: format!("{end}_{color}"),
                    label: format!("Drop {color}/yellow · {end}"),
                    remaining,
                });
            }
        }
        actions
    }

    pub fn drop_pin(&self, id: &str, f: &Frame<'_>) -> Result<GamePieceSpec, String> {
        if !self.actions(f).iter().any(|a| a.id == id) {
            return Err("Loader unavailable for this phase, alliance or inventory".into());
        }
        let x = if is_skills(f.field.mode) || f.robot.alliance == Alliance::Red {
            -X
        } else {
            X
        };
        let y = if id.starts_with("north_") { Y } else { -Y };
        let variant = COLORS[color_index(id)].1;
        let mut piece = pin(
            f.pieces.len(),
            [x, y, TOP],
            Rotation::IDENTITY,
            variant,
            None,
        );
        piece.pos_m[2] += piece.half_len_m;
        Ok(piece)
    }

    pub fn result(&mut self, id: &str, result: Result<(), &str>) {
        self.last = Some(match result {
            Ok(()) => {
                self.used[color_index(id)] += 1;
                format!("Dropped {id}")
            }
            Err(e) => e.to_string(),
        });
    }
}

fn color_index(id: &str) -> usize {
    COLORS
        .iter()
        .position(|(color, _)| id.ends_with(color))
        .expect("validated loader action")
}
