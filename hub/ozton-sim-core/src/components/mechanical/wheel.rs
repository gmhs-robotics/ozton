use serde::{Deserialize, Serialize};

use crate::PhysicsParams;

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Wheel {
    pub mu_slide: Option<f64>,
    pub peak_slip_mps: Option<f64>,
    pub rolling_resistance_coeff: Option<f64>,
    pub roller_viscous_drag: Option<f64>,
}
impl Wheel {
    pub(crate) fn valid(self) -> bool {
        [
            self.mu_slide,
            self.rolling_resistance_coeff,
            self.roller_viscous_drag,
        ]
        .into_iter()
        .flatten()
        .all(|v| v.is_finite() && v >= 0.)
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

use crate::WheelSurfaceKind;

pub(crate) struct Contact {
    pub kind: WheelSurfaceKind,
    pub peak: Option<f64>,
    pub lateral: Option<f64>,
    pub normal_impulse: f64,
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
    pub(crate) fn impulses(self, c: Contact, p: &PhysicsParams, dt: f64) -> [f64; 2] {
        let lat = c.lateral.unwrap_or(match c.kind {
            WheelSurfaceKind::Omni => p.mu_lat_omni,
            WheelSurfaceKind::Traction => p.mu_lat_traction,
        });
        let cap_long = if p.fidelity.wheel_slip {
            (self.traction(c.long_slip, c.peak, p) * c.normal_impulse).max(0.)
        } else {
            f64::INFINITY
        };
        let cap_lat = (lat * c.normal_impulse).max(0.);
        let mut long = (-c.long_slip / c.inv_mass_long).clamp(-cap_long, cap_long);
        // Viscous damping adds roller resistance. Never reverse the slip in one step.
        let drag = if matches!(c.kind, WheelSurfaceKind::Omni) && p.fidelity.drag_and_stiction {
            self.roller_viscous_drag.unwrap_or(p.roller_viscous_drag) * dt * c.lateral_slip.abs()
        } else {
            0.
        };
        let lateral_cap = cap_lat + drag;
        let mut lateral = (-c.lateral_slip / c.inv_mass_lateral).clamp(-lateral_cap, lateral_cap);
        let fraction = |x: f64, limit: f64| if limit > 0. { x / limit } else { 0. };
        let cone = fraction(long, cap_long)
            .hypot(fraction(lateral, lateral_cap))
            .max(1.);
        long /= cone;
        lateral /= cone;
        if p.fidelity.drag_and_stiction && c.fixed_surface && c.hub_speed.abs() > 1e-4 {
            let cap = self
                .rolling_resistance_coeff
                .unwrap_or(p.rolling_resistance_coeff)
                * c.normal_impulse;
            long += (-(c.hub_speed / c.inv_mass_hub) * (dt / 0.025).min(1.)).clamp(-cap, cap);
        }
        [long, lateral]
    }
}
