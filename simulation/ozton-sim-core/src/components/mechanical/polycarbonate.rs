//! Custom-cut polycarbonate (Lexan / Makrolon) sheet component.
//!
//! Polycarbonate parts are typically custom Onshape extrusions rather than catalog SKUs, so they
//! are authored explicitly in `configuration.components.polycarbonates` (not auto-detected on
//! import). Under VEX V5RC rules (R19), legal custom non-shattering plastic sheets are up to
//! `0.070"` (`1.778 mm`) thick.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use crate::{ContactMaterial, SimRobotSpec, engineering::polycarbonate as sheet, spec::INCH_M};

/// VEX V5RC maximum legal custom polycarbonate thickness: `0.070"` (`1.778 mm`).
pub const VEX_MAX_LEGAL_THICKNESS_IN: f64 = sheet::VEX_MAX_LEGAL_THICKNESS_IN;
pub const VEX_MAX_LEGAL_THICKNESS_M: f64 = VEX_MAX_LEGAL_THICKNESS_IN * INCH_M;

/// Common VEX polycarbonate sheet gauges in metres.
pub const THICKNESS_1_32_IN_M: f64 = sheet::THICKNESS_1_32_IN * INCH_M;
pub const THICKNESS_1_16_IN_M: f64 = sheet::THICKNESS_1_16_IN * INCH_M;
pub const THICKNESS_0_070_IN_M: f64 = VEX_MAX_LEGAL_THICKNESS_M;

/// Standard engineering properties for Makrolon / Lexan polycarbonate sheet.
pub const DENSITY_KG_M3: f64 = crate::engineering::bulk::POLYCARBONATE.density_kg_m3();
pub const YOUNGS_MODULUS_PA: f64 = sheet::YOUNGS_MODULUS_PA;
pub const POISSON_RATIO: f64 = sheet::POISSON_RATIO;
pub const DEFAULT_RESTITUTION: f64 = sheet::RESTITUTION;
pub const DEFAULT_IOR: f64 = sheet::IOR;

/// Visual and optical finish of a polycarbonate sheet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PolycarbonateFinish {
    /// Standard transparent clear polycarbonate sheet (~89% visible/NIR transmittance).
    #[default]
    Clear,
    /// Smoked / tinted translucent polycarbonate sheet.
    Tinted,
    /// Matte / scuffed frosted translucent polycarbonate sheet.
    Frosted,
    /// Opaque black polycarbonate sheet.
    Black,
}

impl PolycarbonateFinish {
    pub const ALL: [Self; 4] = [Self::Clear, Self::Tinted, Self::Frosted, Self::Black];

    pub const fn label(self) -> &'static str {
        match self {
            Self::Clear => "Clear",
            Self::Tinted => "Tinted",
            Self::Frosted => "Frosted",
            Self::Black => "Black",
        }
    }

    /// Material catalog identifier in `common/ozton-game/catalog/finishes.toml`.
    pub const fn material_id(self) -> &'static str {
        match self {
            Self::Clear => "polycarbonate",
            Self::Tinted => "polycarbonate_tinted",
            Self::Frosted => "polycarbonate_frosted",
            Self::Black => "polycarbonate_black",
        }
    }

    /// Clear and lightly tinted polycarbonate transmit 940 nm ToF distance-sensor rays at
    /// near-normal incidence; frosted and black polycarbonate scatter/absorb them.
    pub const fn is_optically_clear(self) -> bool {
        matches!(self, Self::Clear | Self::Tinted)
    }
}

fn default_thickness_m() -> f64 {
    VEX_MAX_LEGAL_THICKNESS_M
}
fn default_density_kg_m3() -> f64 {
    DENSITY_KG_M3
}
fn default_contact_material() -> ContactMaterial {
    crate::engineering::bulk::POLYCARBONATE.contact_material()
}
fn default_restitution() -> f64 {
    DEFAULT_RESTITUTION
}
fn default_youngs_modulus_pa() -> f64 {
    YOUNGS_MODULUS_PA
}

/// Structured physical and visual specification for a custom-cut polycarbonate part.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Polycarbonate {
    /// Human-readable label shown in the sidebar and viewport.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub label: String,
    /// Rigid body ID this sheet is mounted to (e.g. `"chassis"`).
    pub body_id: String,
    /// Exact Onshape CAD occurrence path for this custom part.
    pub occurrence: Vec<String>,
    /// Sheet thickness in metres (defaults to VEX standard `0.070"` = `0.001778 m`).
    #[serde(default = "default_thickness_m")]
    pub thickness_m: f64,
    /// Optical/surface appearance finish.
    pub finish: PolycarbonateFinish,
    /// Bulk material density in `kg/m^3` (defaults to `1200.0 kg/m^3`).
    #[serde(default = "default_density_kg_m3")]
    pub density_kg_m3: f64,
    /// Surface contact material for Rapier friction pair resolution.
    #[serde(default = "default_contact_material")]
    pub material: ContactMaterial,
    /// Impact restitution coefficient (`0..=1`, defaults to `0.15`).
    #[serde(default = "default_restitution")]
    pub restitution: f64,
    /// Elastic modulus in Pascals (defaults to `2.35 GPa`).
    #[serde(default = "default_youngs_modulus_pa")]
    pub youngs_modulus_pa: f64,
    /// Optional planar sheet area (`m^2`) measured from the CAD mesh face so changing
    /// `thickness_m` or `density_kg_m3` updates body mass automatically.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub area_m2: Option<f64>,
    /// Optional CAD-imported mass baseline (`kg`) for this occurrence so the physics compiler
    /// applies the exact mass delta without double-counting the part's imported mass.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub baseline_mass_kg: Option<f64>,
    /// Optional direct measured mass override (`kg`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mass_kg: Option<f64>,
    /// Optional part centroid in Onshape assembly coordinates (m) used to locate the matching
    /// collider in bundles imported before per-collider occurrence tagging.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub collider_hint_onshape_m: Option<[f64; 3]>,
}

impl Default for Polycarbonate {
    fn default() -> Self {
        Self {
            label: String::new(),
            body_id: "chassis".into(),
            occurrence: Vec::new(),
            thickness_m: VEX_MAX_LEGAL_THICKNESS_M,
            finish: PolycarbonateFinish::Clear,
            density_kg_m3: DENSITY_KG_M3,
            material: crate::engineering::bulk::POLYCARBONATE.contact_material(),
            restitution: DEFAULT_RESTITUTION,
            youngs_modulus_pa: YOUNGS_MODULUS_PA,
            area_m2: None,
            baseline_mass_kg: None,
            mass_kg: None,
            collider_hint_onshape_m: None,
        }
    }
}

impl Polycarbonate {
    /// Whether this sheet meets the VEX V5RC legal thickness limit (`<= 0.070"`).
    pub fn is_vex_legal(&self) -> bool {
        self.thickness_m.is_finite()
            && self.thickness_m > 0.0
            && self.thickness_m <= VEX_MAX_LEGAL_THICKNESS_M + 1e-6
    }

    /// Thickness expressed in inches.
    pub fn thickness_in(&self) -> f64 {
        self.thickness_m / INCH_M
    }

    /// Mass per unit area (`kg/m^2`) of this sheet (`rho * h`).
    pub fn areal_density_kg_m2(&self) -> f64 {
        self.density_kg_m3 * self.thickness_m
    }

    /// Kirchhoff-Love plate flexural rigidity `D = E h^3 / (12 (1 - nu^2))` in `N*m`.
    pub fn flexural_rigidity_nm(&self) -> f64 {
        let h = self.thickness_m;
        self.youngs_modulus_pa * h * h * h / (12.0 * (1.0 - POISSON_RATIO * POISSON_RATIO))
    }

    /// Effective physical mass (`kg`) from an explicit override or `area_m2 * thickness_m * density`.
    pub fn effective_mass_kg(&self) -> Option<f64> {
        self.mass_kg
            .or_else(|| self.area_m2.map(|area| area * self.areal_density_kg_m2()))
    }

    /// Mass adjustment (`kg`) relative to the CAD-imported baseline mass for this occurrence.
    pub fn mass_delta_kg(&self) -> f64 {
        match (self.effective_mass_kg(), self.baseline_mass_kg) {
            (Some(effective), Some(baseline)) if effective.is_finite() && baseline.is_finite() => {
                effective - baseline
            }
            _ => 0.0,
        }
    }

    pub fn valid(&self) -> bool {
        !self.body_id.trim().is_empty()
            && !self.occurrence.is_empty()
            && self.thickness_m.is_finite()
            && self.thickness_m > 0.0
            && self.density_kg_m3.is_finite()
            && self.density_kg_m3 > 0.0
            && self.restitution.is_finite()
            && (0.0..=1.0).contains(&self.restitution)
            && self.youngs_modulus_pa.is_finite()
            && self.youngs_modulus_pa > 0.0
            && self.area_m2.is_none_or(|a| a.is_finite() && a > 0.0)
            && self
                .baseline_mass_kg
                .is_none_or(|m| m.is_finite() && m >= 0.0)
            && self.mass_kg.is_none_or(|m| m.is_finite() && m > 0.0)
            && self
                .collider_hint_onshape_m
                .is_none_or(|p| p.into_iter().all(f64::is_finite))
    }

    pub(crate) fn validate_all(
        items: &BTreeMap<String, Self>,
        robot: &SimRobotSpec,
    ) -> Result<(), crate::SimulationError> {
        let mut seen = BTreeSet::new();
        for (id, poly) in items {
            if id.trim().is_empty() || !poly.valid() {
                return Err(format!("invalid polycarbonate component '{id}'").into());
            }
            if !seen.insert(&poly.occurrence) {
                return Err(format!(
                    "polycarbonate component '{id}' duplicates an assigned CAD occurrence"
                )
                .into());
            }
            if !robot.bodies.iter().any(|body| body.id == poly.body_id) {
                return Err(format!(
                    "polycarbonate component '{id}' references missing rigid body '{}'",
                    poly.body_id
                )
                .into());
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vex_standard_thickness_and_plate_mechanics() {
        let sheet = Polycarbonate {
            label: "Alignment Bracket Half".into(),
            body_id: "chassis".into(),
            occurrence: vec!["occ_poly".into()],
            area_m2: Some(0.01),
            baseline_mass_kg: Some(0.025),
            ..Default::default()
        };
        assert!(sheet.valid());
        assert!(sheet.is_vex_legal());
        assert!((sheet.thickness_in() - 0.070).abs() < 1e-9);
        assert!((sheet.areal_density_kg_m2() - 2.1336).abs() < 1e-6);
        assert!((sheet.effective_mass_kg().unwrap() - 0.021336).abs() < 1e-6);
        assert!((sheet.mass_delta_kg() - (0.021336 - 0.025)).abs() < 1e-6);
        assert!(sheet.flexural_rigidity_nm() > 1.0 && sheet.flexural_rigidity_nm() < 2.0);
        assert_eq!(sheet.finish.material_id(), "polycarbonate");
        assert!(sheet.finish.is_optically_clear());

        let thick = Polycarbonate {
            thickness_m: 0.125 * INCH_M,
            ..sheet
        };
        assert!(thick.valid());
        assert!(!thick.is_vex_legal());
    }
}
