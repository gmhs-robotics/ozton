use ozton_robot::DeviceKind;

use super::{Attachment, RobotCadBundle, SpecError};

impl RobotCadBundle {
    pub fn validate_hardware(&self) -> Result<(), SpecError> {
        self.firmware_hardware(Default::default())?;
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
        Ok(())
    }
}
