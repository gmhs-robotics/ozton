//! A gear is located on a shaft. Compound shafts can carry different gears.
use crate::{MaterialKind, engineering::bulk};

type Product = (&'static str, u16, MaterialKind);

const fn sizes<const N: usize>(rows: &[Product]) -> [(&'static str, u16); N] {
    let mut sizes = [("", 0); N];
    let mut index = 0;
    while index < N {
        let (sku, teeth, _) = rows[index];
        sizes[index] = (sku, teeth);
        index += 1;
    }
    sizes
}

const fn material(rows: &[Product], teeth: u16) -> MaterialKind {
    let mut index = 0;
    while index < rows.len() {
        if rows[index].1 == teeth {
            return rows[index].2;
        }
        index += 1;
    }
    bulk::GEAR
}

mod hs;
pub use hs::SIZES as HS_SIZES;
pub mod hs_v2;
mod install;
mod spur;
pub mod standard;
use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};
pub use spur::{SpurGear, fallback_mass_kg};

use crate::spec::{ConnectionKind, MechanicalConnectionSpec, SimRobotSpec};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Gear {
    pub joint_id: String,
    /// Select one gear on a compound shaft by its CAD occurrence path.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub occurrence: Vec<String>,
    /// Explicit mate relations using these teeth, including both neighbors of an idler.
    pub meshes: Vec<String>,
    /// Full angular contribution of this gear to reversal travel, at its own shaft.
    #[serde(default)]
    pub backlash_rad: f64,
    /// Alternatively, full tangential free travel measured at the pitch circle.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub backlash_m: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size: Option<SpurGear>,
}

impl Gear {
    fn angular_clearance(&self) -> Option<f64> {
        match self.backlash_m {
            None => Some(self.backlash_rad),
            Some(distance) if self.backlash_rad == 0. => {
                Some(distance / self.size?.pitch_radius_m())
            }
            Some(_) => None,
        }
    }

    pub(crate) fn validate_all(
        gears: &BTreeMap<String, Self>,
        robot: &SimRobotSpec,
    ) -> Result<(), crate::SimulationError> {
        let mut used = std::collections::BTreeSet::new();
        let mut parts = std::collections::BTreeSet::new();
        for (name, g) in gears {
            if (!g.occurrence.is_empty() && !parts.insert(&g.occurrence))
                || name.trim().is_empty()
                || g.meshes.is_empty()
                || g.size.is_some_and(|size| !size.valid())
                || !g
                    .angular_clearance()
                    .is_some_and(|v| v.is_finite() && v >= 0.)
            {
                return Err(format!("invalid gear {name}").into());
            }
            for id in &g.meshes {
                if !used.insert((id, &g.joint_id))
                    || !robot.connections.iter().any(|r| {
                        r.id == *id
                            && matches!(r.kind, ConnectionKind::GearRelation { .. })
                            && (r.joint_a == g.joint_id || r.joint_b == g.joint_id)
                    })
                {
                    return Err(format!(
                        "gear {name} has an unknown or duplicate shaft on mesh {id}"
                    )
                    .into());
                }
            }
        }
        Ok(())
    }

    pub(crate) fn half_gap(
        gears: &BTreeMap<String, Self>,
        relation: &MechanicalConnectionSpec,
        ratio: f64,
    ) -> f64 {
        let clearance = |joint: &str| {
            gears
                .values()
                .find(|g| g.joint_id == joint && g.meshes.contains(&relation.id))
                .and_then(Self::angular_clearance)
                .unwrap_or_default()
        };
        0.5 * (clearance(&relation.joint_a) * ratio.abs() + clearance(&relation.joint_b))
    }
}

/// Frictionless tooth faces in the output gear's angular coordinates.
#[derive(Debug)]
pub(crate) struct GearMesh {
    pub a: usize,
    pub b: usize,
    pub ratio: f64,
    pub half_gap: f64,
    pub efficiency: f64,
}

impl GearMesh {
    /// Project the predicted relative velocity onto the free travel interval.
    /// At a face this is an inelastic impact. Never pull teeth together on release.
    pub fn impulse(&self, phase: f64, speed: f64, inverse_inertia: f64, dt: f64) -> f64 {
        let min = ((-self.half_gap - phase) / dt).min(0.0);
        let max = ((self.half_gap - phase) / dt).max(0.0);
        (speed.clamp(min, max) - speed) / inverse_inertia
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reversal_is_free_until_opposite_flank() {
        let mesh = GearMesh {
            a: 0,
            b: 1,
            efficiency: 1.,
            ratio: -2.0,
            half_gap: 0.05,
        };
        assert_eq!(mesh.impulse(0.05, -1., 2., 0.05), 0.);
        assert_eq!(mesh.impulse(-0.05, -1., 2., 0.05), 0.5);
        assert_eq!(mesh.impulse(0.06, -1., 2., 0.05), 0.);
        assert_eq!(mesh.impulse(0., 2., 2., 0.05), -0.5);
    }
}
