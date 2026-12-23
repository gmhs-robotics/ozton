//! Nominal VEX Robotics and Office Depot rubber band models.
//!
//! Geometry comes from official VEX Robotics product specifications and standard ANSI/commercial
//! rubber band size tables (`#10` through `#117B`). Force-vs-spacing curves are synthesized from
//! a uniaxial Mooney-Rivlin + Gent finite-extensibility hyperelastic model for nominal new bands
//! and should be verified on a scale when high-precision mechanism tuning is required.

use serde::{Deserialize, Serialize};

use super::TensionSample;
use crate::engineering::bands;

const INCH_M: f64 = 0.0254;
const MPA_TO_PA: f64 = 1.0e6;
const STANDARD_GAUGE_IN: f64 = bands::STANDARD_GAUGE_IN;
const HEAVY_GAUGE_IN: f64 = bands::HEAVY_GAUGE_IN;

/// High-level brand / source family for grouping models in Hub menus.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RubberBandBrand {
    Vex,
    OfficeDepot,
}

/// Catalog rubber band models covering VEX Robotics official specs and the complete Office Depot
/// natural crepe size lineup (`#10` through `#117B`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RubberBandModel {
    /// VEX #32 Synthetic / Latex-Free (SKU 275-1089): 3.125" × 1/8" × 1/32".
    Vex32Synthetic,
    /// VEX #32 EPDM Elastic (SKU 276-8076): 3.125" × 1/8" × 1/32".
    Vex32Epdm,
    /// VEX #32 Silicone (SKU 228-6633): 3.125" × 1/8" × 1/32".
    Vex32Silicone,
    /// VEX #64 Synthetic / Latex-Free (SKU 276-3990): 3.5" × 1/4" × 1/32".
    Vex64Synthetic,
    /// VEX #64 EPDM Elastic (SKU 276-8077): 3.5" × 1/4" × 1/32".
    Vex64Epdm,
    /// VEX #64 Silicone (SKU 228-6634): 3.5" × 1/4" × 1/32".
    Vex64Silicone,
    /// Office Depot #10 Natural Crepe: 1.25" × 1/16" × 1/32".
    OfficeDepot10Crepe,
    /// Office Depot #12 Natural Crepe: 1.75" × 1/16" × 1/32".
    OfficeDepot12Crepe,
    /// Office Depot #14 Natural Crepe: 2.0" × 1/16" × 1/32".
    OfficeDepot14Crepe,
    /// Office Depot #16 Natural Crepe: 2.5" × 1/16" × 1/32".
    OfficeDepot16Crepe,
    /// Office Depot #18 Natural Crepe: 3.0" × 1/16" × 1/32".
    OfficeDepot18Crepe,
    /// Office Depot #19 Natural Crepe: 3.5" × 1/16" × 1/32".
    OfficeDepot19Crepe,
    /// Office Depot #31 Natural Crepe: 2.5" × 1/8" × 1/32".
    OfficeDepot31Crepe,
    /// Office Depot #32 Natural Crepe: 3.0" × 1/8" × 1/32".
    OfficeDepot32Crepe,
    /// Office Depot #33 Natural Crepe: 3.5" × 1/8" × 1/32".
    OfficeDepot33Crepe,
    /// Office Depot #62 Natural Crepe: 2.5" × 1/4" × 1/32".
    OfficeDepot62Crepe,
    /// Office Depot #64 Natural Crepe: 3.5" × 1/4" × 1/32".
    OfficeDepot64Crepe,
    /// Office Depot #82 Natural Crepe: 2.5" × 1/2" × 1/32".
    OfficeDepot82Crepe,
    /// Office Depot #84 Natural Crepe: 3.5" × 1/2" × 1/32".
    OfficeDepot84Crepe,
    /// Office Depot #94 Natural Crepe: 3.5" × 3/4" × 1/32".
    OfficeDepot94Crepe,
    /// Office Depot #105 Natural Crepe (heavy-duty): 5.0" × 5/8" × 1/16".
    OfficeDepot105Crepe,
    /// Office Depot #107 Natural Crepe (heavy-duty): 7.0" × 5/8" × 1/16".
    OfficeDepot107Crepe,
    /// Office Depot #117A Natural Crepe: 7.0" × 1/16" × 1/32".
    OfficeDepot117ACrepe,
    /// Office Depot #117B Natural Crepe: 7.0" × 1/8" × 1/32".
    OfficeDepot117BCrepe,
}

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

const fn office_depot_crepe(
    model: RubberBandModel,
    label: &'static str,
    short_label: &'static str,
    flat_length_in: f64,
    width_in: f64,
    thickness_in: f64,
) -> RubberBandCatalogEntry {
    RubberBandCatalogEntry {
        model,
        brand: RubberBandBrand::OfficeDepot,
        label,
        short_label,
        sku: None,
        material: "Natural crepe rubber",
        flat_length_m: flat_length_in * INCH_M,
        width_m: width_in * INCH_M,
        thickness_m: thickness_in * INCH_M,
        c1_mpa: bands::CREPE_C1_MPA,
        c2_mpa: bands::CREPE_C2_MPA,
        gent_jm: bands::CREPE_GENT_JM,
        max_working_stretch: bands::CREPE_MAX_WORKING_STRETCH,
    }
}

impl RubberBandModel {
    pub const VEX_MODELS: [Self; 6] = [
        Self::Vex32Synthetic,
        Self::Vex32Epdm,
        Self::Vex32Silicone,
        Self::Vex64Synthetic,
        Self::Vex64Epdm,
        Self::Vex64Silicone,
    ];

    pub const OFFICE_DEPOT_MODELS: [Self; 18] = [
        Self::OfficeDepot10Crepe,
        Self::OfficeDepot12Crepe,
        Self::OfficeDepot14Crepe,
        Self::OfficeDepot16Crepe,
        Self::OfficeDepot18Crepe,
        Self::OfficeDepot19Crepe,
        Self::OfficeDepot31Crepe,
        Self::OfficeDepot32Crepe,
        Self::OfficeDepot33Crepe,
        Self::OfficeDepot62Crepe,
        Self::OfficeDepot64Crepe,
        Self::OfficeDepot82Crepe,
        Self::OfficeDepot84Crepe,
        Self::OfficeDepot94Crepe,
        Self::OfficeDepot105Crepe,
        Self::OfficeDepot107Crepe,
        Self::OfficeDepot117ACrepe,
        Self::OfficeDepot117BCrepe,
    ];

    pub const ALL: [Self; 24] = [
        Self::Vex32Synthetic,
        Self::Vex32Epdm,
        Self::Vex32Silicone,
        Self::Vex64Synthetic,
        Self::Vex64Epdm,
        Self::Vex64Silicone,
        Self::OfficeDepot10Crepe,
        Self::OfficeDepot12Crepe,
        Self::OfficeDepot14Crepe,
        Self::OfficeDepot16Crepe,
        Self::OfficeDepot18Crepe,
        Self::OfficeDepot19Crepe,
        Self::OfficeDepot31Crepe,
        Self::OfficeDepot32Crepe,
        Self::OfficeDepot33Crepe,
        Self::OfficeDepot62Crepe,
        Self::OfficeDepot64Crepe,
        Self::OfficeDepot82Crepe,
        Self::OfficeDepot84Crepe,
        Self::OfficeDepot94Crepe,
        Self::OfficeDepot105Crepe,
        Self::OfficeDepot107Crepe,
        Self::OfficeDepot117ACrepe,
        Self::OfficeDepot117BCrepe,
    ];

    pub const fn entry(self) -> RubberBandCatalogEntry {
        match self {
            Self::Vex32Synthetic => RubberBandCatalogEntry {
                model: self,
                brand: RubberBandBrand::Vex,
                label: "VEX #32 Synthetic (275-1089)",
                short_label: "VEX #32 Syn",
                sku: Some("275-1089"),
                material: "Synthetic latex-free",
                flat_length_m: bands::VEX32_SYNTHETIC_FLAT_LENGTH_IN * INCH_M,
                width_m: bands::VEX32_SYNTHETIC_WIDTH_IN * INCH_M,
                thickness_m: STANDARD_GAUGE_IN * INCH_M,
                c1_mpa: bands::VEX32_SYNTHETIC_C1_MPA,
                c2_mpa: bands::VEX32_SYNTHETIC_C2_MPA,
                gent_jm: bands::VEX32_SYNTHETIC_GENT_JM,
                max_working_stretch: bands::VEX32_SYNTHETIC_MAX_WORKING_STRETCH,
            },
            Self::Vex32Epdm => RubberBandCatalogEntry {
                model: self,
                brand: RubberBandBrand::Vex,
                label: "VEX #32 EPDM (276-8076)",
                short_label: "VEX #32 EPDM",
                sku: Some("276-8076"),
                material: "EPDM",
                flat_length_m: bands::VEX32_EPDM_FLAT_LENGTH_IN * INCH_M,
                width_m: bands::VEX32_EPDM_WIDTH_IN * INCH_M,
                thickness_m: STANDARD_GAUGE_IN * INCH_M,
                c1_mpa: bands::VEX32_EPDM_C1_MPA,
                c2_mpa: bands::VEX32_EPDM_C2_MPA,
                gent_jm: bands::VEX32_EPDM_GENT_JM,
                max_working_stretch: bands::VEX32_EPDM_MAX_WORKING_STRETCH,
            },
            Self::Vex32Silicone => RubberBandCatalogEntry {
                model: self,
                brand: RubberBandBrand::Vex,
                label: "VEX #32 Silicone (228-6633)",
                short_label: "VEX #32 Sil",
                sku: Some("228-6633"),
                material: "Silicone",
                flat_length_m: bands::VEX32_SILICONE_FLAT_LENGTH_IN * INCH_M,
                width_m: bands::VEX32_SILICONE_WIDTH_IN * INCH_M,
                thickness_m: STANDARD_GAUGE_IN * INCH_M,
                c1_mpa: bands::VEX32_SILICONE_C1_MPA,
                c2_mpa: bands::VEX32_SILICONE_C2_MPA,
                gent_jm: bands::VEX32_SILICONE_GENT_JM,
                max_working_stretch: bands::VEX32_SILICONE_MAX_WORKING_STRETCH,
            },
            Self::Vex64Synthetic => RubberBandCatalogEntry {
                model: self,
                brand: RubberBandBrand::Vex,
                label: "VEX #64 Synthetic (276-3990)",
                short_label: "VEX #64 Syn",
                sku: Some("276-3990"),
                material: "Synthetic latex-free",
                flat_length_m: bands::VEX64_SYNTHETIC_FLAT_LENGTH_IN * INCH_M,
                width_m: bands::VEX64_SYNTHETIC_WIDTH_IN * INCH_M,
                thickness_m: STANDARD_GAUGE_IN * INCH_M,
                c1_mpa: bands::VEX64_SYNTHETIC_C1_MPA,
                c2_mpa: bands::VEX64_SYNTHETIC_C2_MPA,
                gent_jm: bands::VEX64_SYNTHETIC_GENT_JM,
                max_working_stretch: bands::VEX64_SYNTHETIC_MAX_WORKING_STRETCH,
            },
            Self::Vex64Epdm => RubberBandCatalogEntry {
                model: self,
                brand: RubberBandBrand::Vex,
                label: "VEX #64 EPDM (276-8077)",
                short_label: "VEX #64 EPDM",
                sku: Some("276-8077"),
                material: "EPDM",
                flat_length_m: bands::VEX64_EPDM_FLAT_LENGTH_IN * INCH_M,
                width_m: bands::VEX64_EPDM_WIDTH_IN * INCH_M,
                thickness_m: STANDARD_GAUGE_IN * INCH_M,
                c1_mpa: bands::VEX64_EPDM_C1_MPA,
                c2_mpa: bands::VEX64_EPDM_C2_MPA,
                gent_jm: bands::VEX64_EPDM_GENT_JM,
                max_working_stretch: bands::VEX64_EPDM_MAX_WORKING_STRETCH,
            },
            Self::Vex64Silicone => RubberBandCatalogEntry {
                model: self,
                brand: RubberBandBrand::Vex,
                label: "VEX #64 Silicone (228-6634)",
                short_label: "VEX #64 Sil",
                sku: Some("228-6634"),
                material: "Silicone",
                flat_length_m: bands::VEX64_SILICONE_FLAT_LENGTH_IN * INCH_M,
                width_m: bands::VEX64_SILICONE_WIDTH_IN * INCH_M,
                thickness_m: STANDARD_GAUGE_IN * INCH_M,
                c1_mpa: bands::VEX64_SILICONE_C1_MPA,
                c2_mpa: bands::VEX64_SILICONE_C2_MPA,
                gent_jm: bands::VEX64_SILICONE_GENT_JM,
                max_working_stretch: bands::VEX64_SILICONE_MAX_WORKING_STRETCH,
            },
            Self::OfficeDepot10Crepe => office_depot_crepe(
                self,
                "Office Depot #10 (1¼\" × 1/16\")",
                "OD #10",
                bands::OFFICE_DEPOT_10_LENGTH_IN,
                bands::OFFICE_DEPOT_10_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot12Crepe => office_depot_crepe(
                self,
                "Office Depot #12 (1¾\" × 1/16\")",
                "OD #12",
                bands::OFFICE_DEPOT_12_LENGTH_IN,
                bands::OFFICE_DEPOT_12_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot14Crepe => office_depot_crepe(
                self,
                "Office Depot #14 (2\" × 1/16\")",
                "OD #14",
                bands::OFFICE_DEPOT_14_LENGTH_IN,
                bands::OFFICE_DEPOT_14_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot16Crepe => office_depot_crepe(
                self,
                "Office Depot #16 (2½\" × 1/16\")",
                "OD #16",
                bands::OFFICE_DEPOT_16_LENGTH_IN,
                bands::OFFICE_DEPOT_16_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot18Crepe => office_depot_crepe(
                self,
                "Office Depot #18 (3\" × 1/16\")",
                "OD #18",
                bands::OFFICE_DEPOT_18_LENGTH_IN,
                bands::OFFICE_DEPOT_18_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot19Crepe => office_depot_crepe(
                self,
                "Office Depot #19 (3½\" × 1/16\")",
                "OD #19",
                bands::OFFICE_DEPOT_19_LENGTH_IN,
                bands::OFFICE_DEPOT_19_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot31Crepe => office_depot_crepe(
                self,
                "Office Depot #31 (2½\" × 1/8\")",
                "OD #31",
                bands::OFFICE_DEPOT_31_LENGTH_IN,
                bands::OFFICE_DEPOT_31_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot32Crepe => office_depot_crepe(
                self,
                "Office Depot #32 (3\" × 1/8\")",
                "OD #32",
                bands::OFFICE_DEPOT_32_LENGTH_IN,
                bands::OFFICE_DEPOT_32_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot33Crepe => office_depot_crepe(
                self,
                "Office Depot #33 (3½\" × 1/8\")",
                "OD #33",
                bands::OFFICE_DEPOT_33_LENGTH_IN,
                bands::OFFICE_DEPOT_33_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot62Crepe => office_depot_crepe(
                self,
                "Office Depot #62 (2½\" × 1/4\")",
                "OD #62",
                bands::OFFICE_DEPOT_62_LENGTH_IN,
                bands::OFFICE_DEPOT_62_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot64Crepe => office_depot_crepe(
                self,
                "Office Depot #64 (3½\" × 1/4\")",
                "OD #64",
                bands::OFFICE_DEPOT_64_LENGTH_IN,
                bands::OFFICE_DEPOT_64_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot82Crepe => office_depot_crepe(
                self,
                "Office Depot #82 (2½\" × 1/2\")",
                "OD #82",
                bands::OFFICE_DEPOT_82_LENGTH_IN,
                bands::OFFICE_DEPOT_82_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot84Crepe => office_depot_crepe(
                self,
                "Office Depot #84 (3½\" × 1/2\")",
                "OD #84",
                bands::OFFICE_DEPOT_84_LENGTH_IN,
                bands::OFFICE_DEPOT_84_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot94Crepe => office_depot_crepe(
                self,
                "Office Depot #94 (3½\" × 3/4\")",
                "OD #94",
                bands::OFFICE_DEPOT_94_LENGTH_IN,
                bands::OFFICE_DEPOT_94_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot105Crepe => office_depot_crepe(
                self,
                "Office Depot #105 (5\" × 5/8\" HD)",
                "OD #105",
                bands::OFFICE_DEPOT_105_LENGTH_IN,
                bands::OFFICE_DEPOT_105_WIDTH_IN,
                HEAVY_GAUGE_IN,
            ),
            Self::OfficeDepot107Crepe => office_depot_crepe(
                self,
                "Office Depot #107 (7\" × 5/8\" HD)",
                "OD #107",
                bands::OFFICE_DEPOT_107_LENGTH_IN,
                bands::OFFICE_DEPOT_107_WIDTH_IN,
                HEAVY_GAUGE_IN,
            ),
            Self::OfficeDepot117ACrepe => office_depot_crepe(
                self,
                "Office Depot #117A (7\" × 1/16\")",
                "OD #117A",
                bands::OFFICE_DEPOT_117A_LENGTH_IN,
                bands::OFFICE_DEPOT_117A_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
            Self::OfficeDepot117BCrepe => office_depot_crepe(
                self,
                "Office Depot #117B (7\" × 1/8\")",
                "OD #117B",
                bands::OFFICE_DEPOT_117B_LENGTH_IN,
                bands::OFFICE_DEPOT_117B_WIDTH_IN,
                STANDARD_GAUGE_IN,
            ),
        }
    }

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
