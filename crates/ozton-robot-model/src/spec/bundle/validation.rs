use ozton_robot::DeviceKind;

use super::{Attachment, GroupMember, RobotCadBundle, SpecError};

impl RobotCadBundle {
    pub fn validate_hardware(&self) -> Result<(), SpecError> {
        if self.hardware.wiring.is_some() {
            self.firmware_hardware(Default::default())?;
        } else {
            self.description().validate_model()?;
        }
        for (id, part) in &self.hardware.components {
            let error =
                |message: &str| SpecError::Validation(format!("component '{id}': {message}"));
            let recognized = self.constraints.component_kind(id);
            match &part.attachment {
                Attachment::Cad if recognized != Some(part.kind) => {
                    return Err(error(
                        "CAD occurrence is missing or has a different device kind",
                    ));
                }
                Attachment::Cad => {}
                _ if recognized.is_some() => {
                    return Err(error(
                        "ID belongs to a CAD occurrence; use a CAD attachment",
                    ));
                }
                Attachment::Surveyed { body, joint } => {
                    if !self
                        .constraints
                        .bodies
                        .iter()
                        .any(|candidate| candidate.id == *body)
                    {
                        return Err(error("surveyed attachment references a missing rigid body"));
                    }
                    let needs_joint = matches!(part.kind, DeviceKind::Motor | DeviceKind::Rotation);
                    match joint {
                        Some(joint)
                            if needs_joint
                                && self.constraints.joints.iter().any(|candidate| {
                                    candidate.id == *joint
                                        && (candidate.parent_body == *body
                                            || candidate.child_body == *body)
                                }) => {}
                        None if !needs_joint => {}
                        _ => {
                            return Err(error(
                                "surveyed attachment must specify a joint on its body for a motor or rotation sensor only",
                            ));
                        }
                    }
                }
                Attachment::Unmodeled => {}
            }
        }
        for (id, group) in &self.groups {
            if id.trim().is_empty() || group.label.trim().is_empty() {
                return Err(SpecError::Validation(
                    "group IDs and labels must not be empty".into(),
                ));
            }
            for member in &group.members {
                if !self.has_member(member) {
                    return Err(SpecError::Validation(format!(
                        "group '{id}' references missing member {member:?}"
                    )));
                }
            }
        }
        Ok(())
    }

    pub fn has_member(&self, member: &GroupMember) -> bool {
        match member {
            GroupMember::Component(id) => {
                self.constraints.component_kind(id).is_some()
                    || self.hardware.components.contains_key(id)
            }
            GroupMember::Body(id) => self.constraints.bodies.iter().any(|body| body.id == *id),
            GroupMember::Connector(id) => self
                .constraints
                .connectors
                .iter()
                .any(|connector| connector.id == *id),
            GroupMember::Joint(id) => self.constraints.joints.iter().any(|joint| joint.id == *id),
            GroupMember::GearRelation(id) => self
                .constraints
                .gear_relations
                .iter()
                .any(|relation| relation.id == *id),
            GroupMember::RubberBand(id) => self.overrides.components.rubber_bands.contains_key(id),
            GroupMember::Polycarbonate(id) => {
                self.overrides.components.polycarbonates.contains_key(id)
            }
        }
    }
}
