//! A continuous tread resists lateral movement directly at the contact patch.
use super::{Contact, WheelSize};
use crate::{PhysicsParams, WheelSurfaceKind::Traction};

pub const SIZES: &[WheelSize] = &[
    WheelSize::new("276-8098", Traction, 2.75, 44.),
    WheelSize::new("276-7771", Traction, 3.25, 58.),
    WheelSize::new("276-8103", Traction, 4., 74.),
    WheelSize::new("276-1496", Traction, 2.75, 50.),
    WheelSize::new("276-1497", Traction, 4., 90.),
];

/// Provisional rubber-on-tile coefficient. Calibrate on the intended surface.
pub const DEFAULT_GRIP: f64 = 0.90;

pub(super) fn lateral(c: &Contact, p: &PhysicsParams) -> (f64, f64) {
    let cap = c.lateral.unwrap_or(p.mu_lat_traction).max(0.) * c.normal_impulse;
    ((-c.lateral_slip / c.inv_mass_lateral).clamp(-cap, cap), cap)
}
