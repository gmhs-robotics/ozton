//! Nominal dimensions and per-item weights from https://www.vexrobotics.com/wheels.html
use super::{omni, traction};
use crate::{WheelSurfaceKind, spec::INCH_M};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelSize {
    pub sku: &'static str,
    pub kind: WheelSurfaceKind,
    pub radius_m: f64,
    pub mass_kg: f64,
}

impl WheelSize {
    pub(super) const fn new(
        sku: &'static str,
        kind: WheelSurfaceKind,
        inches: f64,
        mass_kg: f64,
    ) -> Self {
        Self {
            sku,
            kind,
            radius_m: inches * INCH_M / 2.,
            mass_kg,
        }
    }

    pub(super) const fn table<const N: usize>(
        kind: WheelSurfaceKind,
        rows: [(&'static str, f64, f64); N],
    ) -> [Self; N] {
        let mut sizes = [Self::new("", kind, 0., 0.); N];
        let mut index = 0;
        while index < N {
            let (sku, inches, mass_kg) = rows[index];
            sizes[index] = Self::new(sku, kind, inches, mass_kg);
            index += 1;
        }
        sizes
    }

    pub fn by_sku(sku: &str) -> Option<Self> {
        let sku = crate::engineering::WHEEL_ALIASES
            .iter()
            .find(|[alias, _]| *alias == sku)
            .map_or(sku, |[_, product]| *product);
        omni::SIZES
            .iter()
            .chain(traction::SIZES)
            .find(|s| s.sku == sku)
            .copied()
    }

    pub fn nominal(kind: WheelSurfaceKind, radius_m: f64) -> Option<Self> {
        sizes(kind)
            .iter()
            .find(|s| (s.radius_m - radius_m).abs() < 1e-9)
            .copied()
    }
}

fn sizes(kind: WheelSurfaceKind) -> &'static [WheelSize] {
    match kind {
        WheelSurfaceKind::Omni => omni::SIZES,
        WheelSurfaceKind::Traction => traction::SIZES,
    }
}

/// Compatibility for callers with only a radius. Prefer the current anti-static variant.
pub fn fallback_mass_kg(kind: WheelSurfaceKind, radius_m: f64) -> f64 {
    sizes(kind)
        .iter()
        .min_by(|a, b| {
            (a.radius_m - radius_m)
                .abs()
                .total_cmp(&(b.radius_m - radius_m).abs())
        })
        .expect("nonempty wheel family")
        .mass_kg
}
