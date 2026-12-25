mod catalog;
mod flex;
pub use flex::FlexWheel;
pub(crate) use flex::Tread;
pub mod omni;
pub mod traction;
pub use catalog::{WheelSize, fallback_mass_kg};
use serde::{Deserialize, Serialize};

use crate::{
    FrictionPair, PhysicsParams, WheelSurfaceKind, engineering::wheel,
    materials::DEFAULT_PEAK_SLIP_MPS,
};

pub const DEFAULT_ROLLING_RESISTANCE: f64 = wheel::DEFAULT_ROLLING_RESISTANCE;

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Wheel {
    pub peak_slip_mps: Option<f64>,
    pub rolling_resistance_coeff: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rollers: Option<omni::Rollers>,
    pub roller_viscous_drag: Option<f64>,
}
impl Wheel {
    pub(crate) fn drag(self, p: &PhysicsParams) -> f64 {
        if p.fidelity.drag_and_stiction {
            self.roller_viscous_drag.unwrap_or(p.roller_viscous_drag)
        } else {
            0.
        }
    }

    pub(crate) fn valid(self, kind: WheelSurfaceKind, radius_m: f64) -> bool {
        [self.rolling_resistance_coeff, self.roller_viscous_drag]
            .into_iter()
            .flatten()
            .all(|v| v.is_finite() && v >= 0.)
            && self
                .rollers
                .is_none_or(|r| kind == WheelSurfaceKind::Omni && r.valid(radius_m))
            && self.peak_slip_mps.is_none_or(|v| v.is_finite() && v > 0.)
    }

    pub(crate) fn traction(self, slip: f64, friction: FrictionPair) -> f64 {
        friction.at_slip(slip, self.peak_slip_mps.unwrap_or(DEFAULT_PEAK_SLIP_MPS))
    }

    /// A shifted normal reaction produces a moment opposing rotation on the floor.
    pub(crate) fn rolling_impulse(
        self,
        p: &PhysicsParams,
        normal_impulse: f64,
        radius_m: f64,
        spin: f64,
        inv_inertia: f64,
    ) -> f64 {
        if !p.fidelity.drag_and_stiction || inv_inertia <= 0. {
            return 0.;
        }
        let coefficient = self
            .rolling_resistance_coeff
            .unwrap_or(p.rolling_resistance_coeff)
            .max(0.);
        let cap = coefficient * normal_impulse * radius_m;
        (-spin / inv_inertia).clamp(-cap, cap)
    }
}

pub(crate) struct Contact {
    pub kind: WheelSurfaceKind,
    pub friction: FrictionPair,
    pub normal_impulse: f64,
    pub long_slip: f64,
    pub lateral_slip: f64,
    pub inv_mass_long: f64,
    pub inv_mass_lateral: f64,
}

impl Wheel {
    /// Resolve the traction ellipse at the contact patch in wheel coordinates.
    pub(crate) fn impulses(
        self,
        c: Contact,
        p: &PhysicsParams,
        dt: f64,
        roller: Option<omni::RollerContact<'_>>,
    ) -> [f64; 2] {
        let slip = match c.kind {
            WheelSurfaceKind::Omni => c.long_slip.abs(),
            WheelSurfaceKind::Traction => c.long_slip.hypot(c.lateral_slip),
        };
        let cap_long = if p.fidelity.wheel_slip {
            self.traction(slip, c.friction) * c.normal_impulse
        } else {
            f64::INFINITY
        };
        let long = (-c.long_slip / c.inv_mass_long).clamp(-cap_long, cap_long);
        let (lateral, lateral_cap) = match c.kind {
            WheelSurfaceKind::Omni => {
                let slip = roller.as_ref().map_or(0., |r| r.slip(c.lateral_slip));
                let grip = self.traction(slip, c.friction) * c.normal_impulse;
                (
                    omni::lateral(&c, p, self.drag(p) * dt, roller.as_ref(), grip),
                    grip,
                )
            }
            WheelSurfaceKind::Traction => {
                let cap = self.traction(slip, c.friction) * c.normal_impulse;
                ((-c.lateral_slip / c.inv_mass_lateral).clamp(-cap, cap), cap)
            }
        };
        let fraction = |x: f64, limit: f64| if limit > 0. { x / limit } else { 0. };
        let cone = fraction(long, cap_long)
            .hypot(fraction(lateral, lateral_cap))
            .max(1.);
        let impulse = [long / cone, lateral / cone];
        if let Some(r) = roller {
            r.apply(impulse[1], omni::resistance(&c, p));
        }
        impulse
    }
}

#[cfg(test)]
mod tests;
