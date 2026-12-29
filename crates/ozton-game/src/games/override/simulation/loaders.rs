//! SG11 and RSC2/RSC4. The two stations on each side share one inventory.
mod delivery;
mod stock;
pub use delivery::{DropPlan, Entry, Flight, Lift, Loader, Pin};
use rapier3d_f64::math::Rotation;
use serde::{Deserialize, Serialize};
pub(super) use stock::Stock;

use super::*;
use crate::{
    catalog::loader,
    override_game::LoaderId,
    simulation::{
        ColliderShape,
        field::{
            StaticObstacleSpec,
            judging::{Frame, Phase, SlideSpec},
        },
    },
};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Status {
    /// West south, west north, east south, east north. Measured, not commanded.
    pub heights_m: [f64; 4],
    pub controls: Option<Controls>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Controls {
    pub lifts: [Lift; 2],
    pub pending: [u8; 2],
    pub pins: Vec<(Pin, u8)>,
    pub cups: u8,
    pub west: bool,
}

// The stroke remains an estimate for the hand-operated slide.
const X: f64 = loader::X;
const Y: f64 = loader::Y;
const FRONT: f64 = loader::FRONT;
const HALF_WIDTH: f64 = loader::HALF_WIDTH;
const TOP: f64 = loader::TOP;
const STROKE: f64 = loader::STROKE;
pub(super) fn install(field: &mut FieldSpec) {
    for station in LoaderId::ALL {
        let id = station.zone_id();
        let [x, y] = station.center_m();
        let mut guide = |pos_m, half_extents_m| {
            field.static_obstacles.push(StaticObstacleSpec {
                id: format!("{id}_{}", field.static_obstacles.len()),
                pos_m,
                quat_xyzw: Rotation::IDENTITY.to_array(),
                shape: ColliderShape::Box { half_extents_m },
                material: crate::simulation::surfaces::LOADER,
                restitution: crate::catalog::field::PIECE_RESTITUTION,
            });
        };
        let half_sheet = loader::SHEET_THICKNESS / 2.;
        for side in [-1., 1.] {
            guide(
                [x, y + side * (HALF_WIDTH + half_sheet), TOP / 2.],
                [X - FRONT + loader::SHEET_THICKNESS, half_sheet, TOP / 2.],
            );
        }
        // Front sheet. The perimeter closes the back until the chute rises.
        guide(
            [x.signum() * (FRONT - half_sheet), y, TOP / 2.],
            [half_sheet, HALF_WIDTH, TOP / 2.],
        );
    }
}

pub(super) fn slides(field: &FieldSpec) -> Vec<SlideSpec> {
    // Estimated hand-operated mechanism, critically damped with a finite
    // force limit so a piece or a mechanism can physically block descent.
    LoaderId::ALL
        .iter()
        .map(|station| SlideSpec {
            parts: field
                .static_obstacles
                .iter()
                .enumerate()
                .filter_map(|(i, o)| o.id.starts_with(station.zone_id()).then_some(i))
                .collect(),
            travel_m: STROKE,
            mass_kg: loader::CARRIAGE_MASS_KG,
            max_force_n: 12.,
            response_rad_s: 14.,
        })
        .collect()
}

fn west(f: &Frame) -> bool {
    is_skills(f.field.mode) || f.robot.alliance == Alliance::Red
}
fn enabled(f: &Frame) -> bool {
    f.phase == Phase::Driver || is_skills(f.field.mode) && f.phase == Phase::Autonomous
}
fn index(f: &Frame, end: usize) -> usize {
    if west(f) { end } else { end + 2 }
}

impl Status {
    pub fn height(&self, east: bool, north: bool) -> f64 {
        self.heights_m[2 * usize::from(east) + usize::from(north)]
    }
}

impl DropPlan {
    fn parse(id: &str) -> Result<Self, crate::simulation::GameError> {
        if id.starts_with('{') {
            return serde_json::from_str(id).map_err(Into::into);
        }
        let (end, piece) = id.split_once('_').ok_or("Unknown loader action")?;
        let loader = match end {
            "north" => Loader::North,
            "south" => Loader::South,
            _ => return Err("Unknown loader".into()),
        };
        let pin = match piece {
            "red" => Some(Pin::Red),
            "blue" => Some(Pin::Blue),
            "yellow" => Some(Pin::Yellow),
            "cup" => None,
            _ => return Err("Unknown match load".into()),
        };
        Ok(Self {
            loader,
            pin,
            cup: pin.is_none(),
            ..Self::default()
        })
    }
}
