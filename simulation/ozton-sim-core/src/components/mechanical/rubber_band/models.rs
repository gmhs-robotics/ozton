//! Nominal VEX Robotics and Office Depot rubber band models.
//!
//! Geometry comes from official VEX Robotics product specifications and standard ANSI/commercial
//! rubber band size tables (`#10` through `#117B`). Force-vs-spacing curves are synthesized from
//! a uniaxial Mooney-Rivlin + Gent finite-extensibility hyperelastic model for nominal new bands
//! and should be verified on a scale when high-precision mechanism tuning is required.

use serde::{Deserialize, Serialize};

use super::TensionSample;

const INCH_M: f64 = 0.0254;
const MPA_TO_PA: f64 = 1.0e6;

/// High-level brand / source family for grouping models in Hub menus.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RubberBandBrand {
    Vex,
    OfficeDepot,
}

include!(concat!(env!("OUT_DIR"), "/bands.rs"));

/// Physical dimensions and nominal elastomer parameters for one closed-loop rubber band.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RubberBandCatalogEntry {
    pub model: RubberBandModel,
    pub brand: RubberBandBrand,
    pub label: &'static str,
    pub short_label: &'static str,
    pub sku: Option<&'static str>,
    pub material: &'static str,
    /// Relaxed lay-flat length (half-circumference, pin-to-pin slack spacing at 1 wrap).
    pub flat_length_m: f64,
    /// Cross-section width.
    pub width_m: f64,
    /// Single-wall thickness (gauge).
    pub thickness_m: f64,
    /// First Mooney-Rivlin modulus constant (MPa).
    pub c1_mpa: f64,
    /// Second Mooney-Rivlin modulus constant (MPa).
    pub c2_mpa: f64,
    /// Gent finite-extensibility locking parameter `J_m`.
    pub gent_jm: f64,
    /// Recommended maximum working stretch ratio `L / L_slack`.
    pub max_working_stretch: f64,
}

impl RubberBandModel {
    pub const fn label(self) -> &'static str {
        self.entry().label
    }

    pub const fn short_label(self) -> &'static str {
        self.entry().short_label
    }

    pub const fn brand(self) -> RubberBandBrand {
        self.entry().brand
    }
}

/// Configured band model, parallel band count, and loop wrapping (single, doubled, tripled).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RubberBandSpec {
    pub model: RubberBandModel,
    /// Number of identical bands installed in parallel between the same anchors (`>= 1`).
    #[serde(default = "default_one_u16")]
    pub count: u16,
    /// Number of times each band is looped/folded between the anchors (`1` = single, `2` = doubled, `3` = tripled).
    #[serde(default = "default_one_u8")]
    pub wraps: u8,
}

const fn default_one_u16() -> u16 {
    1
}

const fn default_one_u8() -> u8 {
    1
}

impl RubberBandSpec {
    pub const fn new(model: RubberBandModel, count: u16, wraps: u8) -> Self {
        Self {
            model,
            count,
            wraps,
        }
    }

    /// Choose a sensible default wrapping (`1×`, `2×`, or `3×`) for a given pin-to-pin rest distance.
    pub fn default_for_spacing(model: RubberBandModel, spacing_m: f64) -> Self {
        let flat = model.entry().flat_length_m;
        let wraps = if spacing_m < flat * 0.42 {
            3
        } else if spacing_m < flat * 0.85 {
            2
        } else {
            1
        };
        Self {
            model,
            count: 1,
            wraps,
        }
    }

    pub fn effective_wraps(self) -> u8 {
        self.wraps.clamp(1, 4)
    }

    pub fn effective_count(self) -> u16 {
        self.count.max(1)
    }

    /// Slack pin-to-pin spacing where tension begins (`L_flat / wraps`).
    pub fn slack_spacing_m(self) -> f64 {
        self.model.entry().flat_length_m / f64::from(self.effective_wraps())
    }

    /// Recommended maximum working pin-to-pin spacing (`slack * max_working_stretch`).
    pub fn max_working_spacing_m(self) -> f64 {
        self.slack_spacing_m() * self.model.entry().max_working_stretch
    }

    /// Nominal pulling force (N) at `spacing_m` using uniaxial Mooney-Rivlin + Gent hyperelasticity.
    pub fn nominal_tension_n(self, spacing_m: f64) -> f64 {
        let entry = self.model.entry();
        let slack = self.slack_spacing_m();
        if !spacing_m.is_finite() || spacing_m <= slack {
            return 0.0;
        }
        let lambda = (spacing_m / slack).min(entry.max_working_stretch);
        let i1_minus_3 = lambda * lambda + 2.0 / lambda - 3.0;
        let gent = (entry.gent_jm / (entry.gent_jm - i1_minus_3).max(0.25)).max(1.0);
        let sigma_pa = 2.0
            * (entry.c1_mpa + entry.c2_mpa / lambda)
            * (lambda - 1.0 / (lambda * lambda))
            * gent
            * MPA_TO_PA;
        let total_strands =
            2.0 * f64::from(self.effective_wraps()) * f64::from(self.effective_count());
        let area_m2 = total_strands * entry.width_m * entry.thickness_m;
        (sigma_pa * area_m2).max(0.0)
    }

    /// Generate a smooth, strictly monotonic piecewise-linear `TensionSample` curve
    /// spanning from slack (`0 N`) up to the model's maximum working stretch.
    pub fn tension_curve(self) -> Vec<TensionSample> {
        const SEGMENTS: usize = 10;
        let slack = self.slack_spacing_m();
        let max_stretch = self.model.entry().max_working_stretch;
        let mut curve = Vec::with_capacity(SEGMENTS + 1);
        for i in 0..=SEGMENTS {
            let t = i as f64 / SEGMENTS as f64;
            let stretch = 1.0 + t * (max_stretch - 1.0);
            let spacing_m = ((slack * stretch) * 10_000.0).round() / 10_000.0;
            let tension_n = if i == 0 {
                0.0
            } else {
                (self.nominal_tension_n(spacing_m) * 1000.0).round() / 1000.0
            };
            curve.push(TensionSample {
                spacing_m,
                tension_n,
            });
        }
        curve
    }

    /// Compact display summary such as `2× OD #64 (2× loop)` or `VEX #32 Syn`.
    pub fn summary(self) -> String {
        let count = self.effective_count();
        let wraps = self.effective_wraps();
        let mut out = if count > 1 {
            format!("{count}× {}", self.model.short_label())
        } else {
            self.model.short_label().to_owned()
        };
        if wraps > 1 {
            out.push_str(match wraps {
                2 => " (2× loop)",
                3 => " (3× loop)",
                _ => " (4× loop)",
            });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::components::mechanical::rubber_band::RubberBand;

    #[test]
    fn all_catalog_models_generate_valid_monotonic_curves() {
        assert_eq!(
            RubberBandModel::VEX_MODELS.len() + RubberBandModel::OFFICE_DEPOT_MODELS.len(),
            RubberBandModel::ALL.len()
        );
        for model in RubberBandModel::ALL {
            for wraps in 1..=3 {
                for count in [1, 2, 4] {
                    let spec = RubberBandSpec::new(model, count, wraps);
                    let band = RubberBand::from_spec(["a".into(), "b".into()], spec);
                    assert!(
                        band.validate_curve().is_ok(),
                        "{model:?} count={count} wraps={wraps} failed validation"
                    );
                    assert_eq!(band.tension_at(0.0), 0.0);
                    assert_eq!(band.tension_at(spec.slack_spacing_m() * 0.5), 0.0);
                    assert!(band.tension_at(spec.slack_spacing_m() * 2.0) > 0.0);
                }
            }
        }
    }

    #[test]
    fn vex_64_exerts_double_the_force_of_vex_32_at_same_stretch() {
        let s32 = RubberBandSpec::new(RubberBandModel::Vex32Synthetic, 1, 1);
        let s64 = RubberBandSpec::new(RubberBandModel::Vex64Synthetic, 1, 1);
        let f32 = s32.nominal_tension_n(s32.slack_spacing_m() * 2.0);
        let f64 = s64.nominal_tension_n(s64.slack_spacing_m() * 2.0);
        assert!((f64 / f32 - 2.0).abs() < 1e-6);
    }

    #[test]
    fn office_depot_width_and_gauge_scaling_is_consistent() {
        // #19 (1/16"), #33 (1/8"), #64 (1/4"), #84 (1/2"), #94 (3/4") all share 3.5" length & 1/32" gauge.
        let s19 = RubberBandSpec::new(RubberBandModel::OfficeDepot19Crepe, 1, 1);
        let s33 = RubberBandSpec::new(RubberBandModel::OfficeDepot33Crepe, 1, 1);
        let s64 = RubberBandSpec::new(RubberBandModel::OfficeDepot64Crepe, 1, 1);
        let s84 = RubberBandSpec::new(RubberBandModel::OfficeDepot84Crepe, 1, 1);
        let s94 = RubberBandSpec::new(RubberBandModel::OfficeDepot94Crepe, 1, 1);
        let test_len = s64.slack_spacing_m() * 2.0;
        let f19 = s19.nominal_tension_n(test_len);
        let f33 = s33.nominal_tension_n(test_len);
        let f64 = s64.nominal_tension_n(test_len);
        let f84 = s84.nominal_tension_n(test_len);
        let f94 = s94.nominal_tension_n(test_len);
        assert!((f33 / f19 - 2.0).abs() < 1e-6);
        assert!((f64 / f33 - 2.0).abs() < 1e-6);
        assert!((f84 / f64 - 2.0).abs() < 1e-6);
        assert!((f94 / f64 - 3.0).abs() < 1e-6);

        // #107 (7" × 5/8" × 1/16" heavy-duty) has 10× the cross-section of #117B (7" × 1/8" × 1/32").
        let s117b = RubberBandSpec::new(RubberBandModel::OfficeDepot117BCrepe, 1, 1);
        let s107 = RubberBandSpec::new(RubberBandModel::OfficeDepot107Crepe, 1, 1);
        let f117b = s117b.nominal_tension_n(s117b.slack_spacing_m() * 2.0);
        let f107 = s107.nominal_tension_n(s107.slack_spacing_m() * 2.0);
        assert!((f107 / f117b - 10.0).abs() < 1e-6);
    }

    #[test]
    fn doubling_a_band_halves_slack_and_doubles_force_at_same_stretch() {
        let single = RubberBandSpec::new(RubberBandModel::OfficeDepot64Crepe, 1, 1);
        let doubled = RubberBandSpec::new(RubberBandModel::OfficeDepot64Crepe, 1, 2);
        assert!((doubled.slack_spacing_m() - single.slack_spacing_m() * 0.5).abs() < 1e-9);
        let f_single = single.nominal_tension_n(single.slack_spacing_m() * 2.0);
        let f_double = doubled.nominal_tension_n(doubled.slack_spacing_m() * 2.0);
        assert!((f_double / f_single - 2.0).abs() < 1e-6);
    }
}

#[test]
fn saved_band_identifiers_are_stable() {
    for (model, id) in [
        (RubberBandModel::Vex32Synthetic, "vex32_synthetic"),
        (
            RubberBandModel::OfficeDepot117ACrepe,
            "office_depot117_a_crepe",
        ),
    ] {
        assert_eq!(serde_json::to_value(model).unwrap(), id);
    }
}
