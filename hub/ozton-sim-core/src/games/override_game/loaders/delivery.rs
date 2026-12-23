use rapier3d_f64::math::Vector;

use super::*;
use crate::field::judging::Release;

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
    pub curve: Option<Flight>,
}

impl Default for DropPlan {
    fn default() -> Self {
        Self {
            loader: Loader::North,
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
            curve: None,
        }
    }
}

impl DropPlan {
    pub(super) fn velocity(&self, fitted: Option<[f64; 3]>) -> Result<Vector, String> {
        // Keep the center over the opening, including the nested pin's flange.
        let radius = if self.cup { 0.040 } else { 0.039 };
        if self.inward_m.abs() + radius > X - FRONT || self.north_m.abs() + radius > HALF_WIDTH {
            return Err("Center the release inside the loader opening".into());
        }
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
                0.5 * crate::physics::GRAVITY * t - c.down_m / t,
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

    fn assembly(
        &self,
        west: bool,
        h: f64,
        wall_height_m: f64,
        n: usize,
        velocity: Vector,
    ) -> Release {
        let end = self.loader as usize;
        let side = if west { -1. } else { 1. };
        let y = if end == 0 { -Y } else { Y };
        let q = Rotation::from_rotation_z(self.yaw_deg.to_radians())
            * Rotation::from_rotation_y(self.tilt_deg.to_radians())
            * Rotation::from_rotation_x(self.roll_deg.to_radians());
        let axis = q * Vector::Z;
        let mut pieces = Vec::with_capacity(2);
        if self.cup {
            pieces.push(layout::cup(n, [0.; 3], q, self.gray_up));
        }
        if let Some(color) = self.pin {
            let variant = match color {
                Pin::Red => layout::PIN_VAR_RED_YELLOW,
                Pin::Blue => layout::PIN_VAR_BLUE_YELLOW,
                Pin::Yellow => layout::PIN_VAR_YELLOW,
            };
            let offset = if !self.cup {
                0.
            } else if self.pin_below {
                -0.085
            } else {
                0.085
            };
            let orientation = if self.color_up {
                q * Rotation::from_rotation_x(std::f64::consts::PI)
            } else {
                q
            };
            pieces.push(layout::pin(
                n + pieces.len(),
                (axis * offset).to_array(),
                orientation,
                variant,
                self.cup.then_some(n),
            ));
        }
        // Place the lowest solid just above the lip, even for tipped and
        // inverted pairs. A back release starts just over the perimeter.
        let bottom = pieces
            .iter()
            .map(|p| p.pos_m[2] - axis.z.abs() * p.half_len_m - axis.truncate().length() * 0.045)
            .fold(f64::INFINITY, f64::min);
        let lip = match self.entry {
            Entry::Top => TOP + h,
            Entry::Back => wall_height_m,
        };
        let origin = Vector::new(
            side * (X - self.inward_m),
            y + self.north_m,
            lip + 0.003 - bottom,
        );
        for p in &mut pieces {
            p.pos_m = (origin + Vector::from(p.pos_m)).to_array();
        }
        Release {
            source: end,
            pieces,
            velocity_mps: [-side * velocity.x, velocity.y, velocity.z],
        }
    }
}
