//! A gear is located on a shaft. Compound shafts can carry different gears.
use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::spec::{ConnectionKind, MechanicalConnectionSpec, SimRobotSpec};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Gear {
    pub joint_id: String,
    /// Select one gear on a compound shaft by its CAD occurrence path.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub occurrence: Vec<String>,
    /// Explicit mate relations using these teeth, including both neighbors of an idler.
    pub meshes: Vec<String>,
    /// Full angular contribution of this gear to reversal travel, at its own shaft.
    pub backlash_rad: f64,
}

impl Gear {
    /// A revolute mate identifies the rotating body. Only associate a CAD gear
    /// when that body has exactly one candidate. Compound shafts need explicit bindings.
    pub(crate) fn install(
        robot: &mut SimRobotSpec,
        parts: &[crate::CadGearMeta],
    ) -> Result<(), String> {
        if let Some(cad) = &robot.cad {
            for key in robot.components.gears.keys() {
                if cad.component_occurrences.contains_key(key) {
                    return Err(format!("gear ID {key} is already used by a device"));
                }
            }
        }
        let gears = &mut robot.components.gears;
        for r in &robot.connections {
            if !matches!(r.kind, ConnectionKind::GearRelation { .. }) {
                continue;
            }
            for joint_id in [&r.joint_a, &r.joint_b] {
                let Some(joint) = robot.joints.iter().find(|j| j.id == *joint_id) else {
                    continue;
                };
                let mut matches = parts.iter().filter(|p| p.body_id == joint.child_body);
                let part = matches.next().filter(|_| matches.next().is_none());
                let key = if let Some((name, _)) = gears
                    .iter()
                    .find(|(_, g)| g.joint_id == *joint_id && g.meshes.contains(&r.id))
                {
                    name.clone()
                } else {
                    let key = match part {
                        Some(p) => gears
                            .iter()
                            .find(|(_, g)| {
                                g.joint_id == *joint_id
                                    && (g.occurrence.is_empty() || g.occurrence == p.occurrence)
                            })
                            .map(|(id, _)| id.clone())
                            .unwrap_or_else(|| {
                                format!("gear:{}:{}", joint_id, p.occurrence.join("/"))
                            }),
                        None => format!("mesh:{}:{}", r.id, joint_id),
                    };
                    if robot
                        .cad
                        .as_ref()
                        .is_some_and(|cad| cad.component_occurrences.contains_key(&key))
                        && !gears.contains_key(&key)
                    {
                        return Err(format!("gear ID {key} is already used by a device"));
                    }
                    gears
                        .entry(key.clone())
                        .or_insert_with(|| Self {
                            joint_id: joint_id.clone(),
                            occurrence: Vec::new(),
                            meshes: Vec::new(),
                            backlash_rad: 0.,
                        })
                        .meshes
                        .push(r.id.clone());
                    key
                };
                let gear = gears.get_mut(&key).expect("installed gear");
                let part = if gear.occurrence.is_empty() {
                    part
                } else {
                    Some(
                        parts
                            .iter()
                            .find(|p| {
                                p.body_id == joint.child_body && p.occurrence == gear.occurrence
                            })
                            .ok_or_else(|| {
                                format!("gear {key} has no such CAD occurrence on shaft {joint_id}")
                            })?,
                    )
                };
                if let (Some(cad), Some(part)) = (&mut robot.cad, part) {
                    gear.occurrence.clone_from(&part.occurrence);
                    cad.component_occurrences
                        .insert(key, part.occurrence.clone());
                }
            }
        }
        Ok(())
    }

    pub(crate) fn validate_all(
        gears: &BTreeMap<String, Self>,
        robot: &SimRobotSpec,
    ) -> Result<(), String> {
        let mut used = std::collections::BTreeSet::new();
        let mut parts = std::collections::BTreeSet::new();
        for (name, g) in gears {
            if (!g.occurrence.is_empty() && !parts.insert(&g.occurrence))
                || name.trim().is_empty()
                || g.meshes.is_empty()
                || !g.backlash_rad.is_finite()
                || g.backlash_rad < 0.0
            {
                return Err(format!("invalid gear {name}"));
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
                    ));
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
                .map_or(0.0, |g| g.backlash_rad)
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
