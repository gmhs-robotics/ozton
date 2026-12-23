mod catalog;
pub mod omni;
pub mod traction;
pub use catalog::{WheelSize, fallback_mass_kg};
use serde::{Deserialize, Serialize};

use crate::{PhysicsParams, WheelSurfaceKind};

/// Provisional foam peak from the four 4-inch omniwheel incline runs.
/// <https://www.vexforum.com/t/anyone-have-friction-coefficient-of-vex-wheels/19261/19>
pub const DEFAULT_PEAK_GRIP: f64 = 0.7137;
/// The incline test measured breakaway only. Retain the previous sliding-to-peak ratio.
pub const DEFAULT_SLIDING_GRIP: f64 = DEFAULT_PEAK_GRIP * (0.84 / 0.98);
pub const DEFAULT_ROLLING_RESISTANCE: f64 = 0.035;

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Wheel {
    pub mu_slide: Option<f64>,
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
        [
            self.mu_slide,
            self.rolling_resistance_coeff,
            self.roller_viscous_drag,
        ]
        .into_iter()
        .flatten()
        .all(|v| v.is_finite() && v >= 0.)
            && self
                .rollers
                .is_none_or(|r| kind == WheelSurfaceKind::Omni && r.valid(radius_m))
            && self.peak_slip_mps.is_none_or(|v| v.is_finite() && v > 0.)
    }

    pub(crate) fn traction(self, slip: f64, peak: Option<f64>, p: &PhysicsParams) -> f64 {
        let peak = peak.unwrap_or(p.mu_long_peak).max(0.);
        let slide = self
            .mu_slide
            .unwrap_or(p.mu_long_slide * peak / p.mu_long_peak.max(0.1))
            .clamp(0., peak);
        let ratio = slip.abs() / self.peak_slip_mps.unwrap_or(0.06);
        if ratio <= 1. {
            peak
        } else {
            slide + (peak - slide) * (-0.9 * (ratio - 1.)).exp()
        }
    }
}

pub(crate) struct Contact {
    pub kind: WheelSurfaceKind,
    pub peak: Option<f64>,
    pub lateral: Option<f64>,
    pub normal_impulse: f64,
    /// Isotropic tangential impulse limit from the opposing surface.
    pub surface_cap: f64,
    pub long_slip: f64,
    pub lateral_slip: f64,
    pub inv_mass_long: f64,
    pub inv_mass_lateral: f64,
    pub inv_mass_hub: f64,
    pub hub_speed: f64,
    pub fixed_surface: bool,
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
        let cap_long = if p.fidelity.wheel_slip {
            (self.traction(c.long_slip, c.peak, p) * c.normal_impulse).max(0.)
        } else {
            f64::INFINITY
        };
        let long = (-c.long_slip / c.inv_mass_long).clamp(-cap_long, cap_long);
        let (lateral, lateral_cap) = match c.kind {
            WheelSurfaceKind::Omni => omni::lateral(&c, p, self.drag(p) * dt, roller.as_ref()),
            WheelSurfaceKind::Traction => traction::lateral(&c, p),
        };
        let fraction = |x: f64, limit: f64| if limit > 0. { x / limit } else { 0. };
        let cone = fraction(long, cap_long)
            .hypot(fraction(lateral, lateral_cap))
            .max(1.);
        let mut impulse = [long / cone, lateral / cone];
        if p.fidelity.drag_and_stiction && c.fixed_surface && c.hub_speed.abs() > 1e-4 {
            let cap = self
                .rolling_resistance_coeff
                .unwrap_or(p.rolling_resistance_coeff)
                * c.normal_impulse;
            impulse[0] += (-(c.hub_speed / c.inv_mass_hub) * (dt / 0.025).min(1.)).clamp(-cap, cap);
        }
        let magnitude = impulse[0].hypot(impulse[1]);
        if magnitude > c.surface_cap {
            let scale = c.surface_cap / magnitude;
            impulse[0] *= scale;
            impulse[1] *= scale;
        }
        if let Some(r) = roller {
            r.apply(impulse[1], omni::resistance(&c, p));
        }
        impulse
    }
}

#[cfg(test)]
mod tests;
