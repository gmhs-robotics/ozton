mod placement;

use rapier3d_f64::math::Vector;

use super::*;
use crate::simulation::field::judging::Release;

#[derive(Clone, Copy, Debug, PartialEq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Loader {
    South,
    #[default]
    North,
}
#[derive(Clone, Copy, Debug, PartialEq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Lift {
    #[default]
    Auto,
    Up,
    Down,
}
#[derive(Clone, Copy, Debug, PartialEq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Entry {
    #[default]
    Top,
    Back,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Pin {
    Red,
    Blue,
    Yellow,
}

/// A desired free-flight point relative to release. Contacts always take precedence.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Flight {
    pub time_s: f64,
    pub inward_m: f64,
    pub north_m: f64,
    pub down_m: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct DropPlan {
    pub loader: Loader,
    /// Live actions carry a precondition. Authored sequences and legacy actions omit it.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub expected: Option<StationVersion>,
    pub lift: Option<Lift>,
    pub cancel: bool,
    pub pin: Option<Pin>,
    pub cup: bool,
    pub gray_up: bool,
    pub color_up: bool,
    pub pin_below: bool,
    pub entry: Entry,
    pub quantity: u8,
    pub interval_s: f64,
    pub inward_m: f64,
    pub north_m: f64,
    pub yaw_deg: f64,
    pub tilt_deg: f64,
    pub roll_deg: f64,
    /// Additional height above the lip, in metres.
    #[serde(skip_serializing_if = "is_zero")]
    pub up_m: f64,
    /// Piece offsets in [inward, north, up] metres.
    #[serde(skip_serializing_if = "zero_offset")]
    pub cup_offset_m: [f64; 3],
    #[serde(skip_serializing_if = "zero_offset")]
    pub pin_offset_m: [f64; 3],
    pub curve: Option<Flight>,
}

impl Default for DropPlan {
    fn default() -> Self {
        Self {
            loader: Loader::North,
            expected: None,
            lift: None,
            cancel: false,
            pin: None,
            cup: false,
            gray_up: false,
            color_up: false,
            pin_below: false,
            entry: Entry::Top,
            quantity: 1,
            interval_s: 0.5,
            inward_m: 0.,
            north_m: 0.,
            yaw_deg: 0.,
            tilt_deg: 0.,
            roll_deg: 0.,
            up_m: 0.,
            cup_offset_m: [0.; 3],
            pin_offset_m: [0.; 3],
            curve: None,
        }
    }
}

fn is_zero(value: &f64) -> bool {
    *value == 0.
}

fn zero_offset(offset: &[f64; 3]) -> bool {
    *offset == [0.; 3]
}

impl DropPlan {
    /// Editable hand release, shared by the Field inspector and behavior editor.
    /// Aim along the steep guide (about 21° from vertical). The cup center
    /// starts toward the operator so the leading pin clears the front sheet.
    /// The hand position and speed are estimates, never imposed after release.
    pub fn side_feed(west: bool) -> Self {
        let tilt_deg: f64 = 21.;
        let (inward, down) = tilt_deg.to_radians().sin_cos();
        let time_s = 0.1;
        let travel = 0.95 * time_s;
        Self {
            pin: Some(if west { Pin::Red } else { Pin::Blue }),
            cup: true,
            pin_below: true,
            entry: Entry::Back,
            tilt_deg: if west { -tilt_deg } else { tilt_deg },
            inward_m: -0.036,
            curve: Some(Flight {
                time_s,
                inward_m: inward * travel,
                north_m: 0.,
                down_m: down * travel + 0.5 * ozton_rigid_body::GRAVITY * time_s * time_s,
            }),
            ..Self::default()
        }
    }

    /// Keep the already selected piece first when adding the other piece.
    pub fn select_pieces(&mut self, pin: Option<Pin>, cup: bool) {
        if pin.is_some() && cup {
            match (self.pin.is_some(), self.cup) {
                (true, false) => self.pin_below = true,
                (false, true) => self.pin_below = false,
                _ => {}
            }
        }
        self.pin = pin;
        self.cup = cup;
    }

    pub(super) fn velocity(
        &self,
        fitted: Option<[f64; 3]>,
    ) -> Result<Vector, crate::simulation::GameError> {
        self.validate_pose()?;
        let v = if let Some([inward, north, down]) = fitted {
            Vector::new(inward, north, -down)
        } else if let Some(c) = self.curve {
            let t = c.time_s;
            if !(0.01..=1.).contains(&t) {
                return Err("Curve time must be 0.01–1 s".into());
            }
            Vector::new(
                c.inward_m / t,
                c.north_m / t,
                0.5 * ozton_rigid_body::GRAVITY * t - c.down_m / t,
            )
        } else {
            Vector::ZERO
        };
        // A gentle hand-off only. Don't launch pieces over the loader.
        if !v.is_finite()
            || v.z > 1e-9
            || v.length() > 1.0
            || (self.entry == Entry::Back && v.x < 0.)
        {
            return Err("Use a downward release at up to 1 m/s, inward through the back".into());
        }
        Ok(v)
    }

    pub(super) fn release(&self, f: &Frame, velocity: Vector) -> Option<Release> {
        let end = self.loader as usize;
        let h = f.slide_m[index(f, end)];
        if self.entry == Entry::Back && h < STROKE - 0.003 {
            return None;
        }
        Some(self.assembly(west(f), h, f.field.wall_height_m, f.pieces.len(), velocity))
    }

    /// Use the same nesting, rotations and lip clearance as the physical release.
    pub fn raised_preview(&self, west: bool, wall_height_m: f64) -> Release {
        self.assembly(west, STROKE, wall_height_m, 0, Vector::ZERO)
    }
}
