use super::*;
use crate::engineering::chassis;

/// Chassis mass properties and simulation fidelity.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct PhysicsParams {
    pub mass_kg: f64,
    /// Center of mass offset `[right, forward, up]` in drivetrain origin frame (m).
    pub com_offset_m: [f64; 3],
    /// Principal moments of inertia `[ixx, iyy, izz]` about CoM (kg*m^2).
    pub inertia_diag_kg_m2: [f64; 3],
    /// Toggleable physical limitations (thermal, battery sag, slip, noise, current limits, drag).
    #[serde(default)]
    pub fidelity: SimFidelity,
}

impl Default for PhysicsParams {
    fn default() -> Self {
        Self {
            mass_kg: chassis::MASS_KG,
            com_offset_m: chassis::COM_OFFSET_M,
            inertia_diag_kg_m2: chassis::INERTIA_DIAG_KG_M2,
            fidelity: SimFidelity::default(),
        }
    }
}
