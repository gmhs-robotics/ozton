use super::{Gear, SpurGear};
use crate::{ConnectionKind, SimRobotSpec};

impl Gear {
    /// A revolute mate identifies the rotating body. Only associate a CAD gear
    /// when that body has exactly one candidate. Compound shafts need explicit bindings.
    pub(crate) fn install(
        robot: &mut SimRobotSpec,
        parts: &[crate::CadGearMeta],
    ) -> Result<(), crate::SimulationError> {
        if let Some(cad) = &robot.cad {
            for key in robot.components.gears.keys() {
                if cad.component_occurrences.contains_key(key) {
                    return Err(format!("gear ID {key} is already used by a device").into());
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
                        return Err(format!("gear ID {key} is already used by a device").into());
                    }
                    gears
                        .entry(key.clone())
                        .or_insert_with(|| Self {
                            joint_id: joint_id.clone(),
                            ..Self::default()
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
                    let size = SpurGear::from_cad(part);
                    if gear.size.is_some_and(|requested| requested != size) {
                        return Err(format!("gear {key} size disagrees with its CAD part").into());
                    }
                    gear.size = Some(size);
                    gear.occurrence.clone_from(&part.occurrence);
                    cad.component_occurrences
                        .insert(key, part.occurrence.clone());
                }
            }
        }
        Ok(())
    }
}
