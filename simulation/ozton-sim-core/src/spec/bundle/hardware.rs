use std::collections::BTreeSet;

pub use ozton_robot::ozcad::{Attachment, CadHardware, HardwareComponent};
use ozton_robot::{DeviceKind, Geometry, Length, Robot};
use serde::{Deserialize, Serialize};

use super::{CadConstraints, CadSensorKind, RobotCadBundle, SpecError};

/// Organizational groups reference the same mechanical graph used by the simulator.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct CadGroup {
    pub label: String,
    pub members: BTreeSet<GroupMember>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq, Ord, PartialOrd)]
#[serde(tag = "kind", content = "id", rename_all = "snake_case")]
pub enum GroupMember {
    Component(String),
    Body(String),
    Connector(String),
    Joint(String),
    GearRelation(String),
    RubberBand(String),
    Polycarbonate(String),
}

impl CadSensorKind {
    pub fn device_kind(self) -> DeviceKind {
        match self {
            Self::Radio => DeviceKind::Radio,
            Self::Imu => DeviceKind::Inertial,
            Self::Distance => DeviceKind::Distance,
            Self::Rotation => DeviceKind::Rotation,
        }
    }
}

impl CadConstraints {
    pub fn component_kind(&self, id: &str) -> Option<DeviceKind> {
        if self.motors.iter().any(|motor| motor.id == id) {
            Some(DeviceKind::Motor)
        } else {
            self.sensors
                .iter()
                .find(|sensor| sensor.id == id)
                .map(|sensor| sensor.kind.device_kind())
        }
    }

    pub fn chassis_id(&self) -> Option<&str> {
        self.bodies
            .iter()
            .find(|body| body.is_chassis)
            .map(|body| body.id.as_str())
    }
}

impl RobotCadBundle {
    /// Hardware projection shared by Hub, CLI, and analysis.
    pub fn description(&self) -> Robot {
        let mut robot = Robot::draft(self.manifest.name.clone());
        robot.geometry = self.hardware.geometry.unwrap_or_else(|| {
            let footprint = self.cad_footprint();
            Geometry {
                left: Length::M(footprint.left_m),
                right: Length::M(footprint.right_m),
                rear: Length::M(footprint.rear_m),
                front: Length::M(footprint.front_m),
                height: Some(Length::M(footprint.height_m)),
                tracking_origin: [Length::ZERO; 3],
            }
        });
        robot.devices = self
            .hardware
            .components
            .iter()
            .filter_map(|(id, part)| {
                let mut device = part.device()?;
                if device.label.is_none() && part.attachment == Attachment::Cad {
                    device.label = self
                        .constraints
                        .motors
                        .iter()
                        .find(|motor| motor.id == *id)
                        .map(|motor| motor.name.clone())
                        .or_else(|| {
                            self.constraints
                                .sensors
                                .iter()
                                .find(|sensor| sensor.id == *id)
                                .map(|sensor| sensor.name.clone())
                        });
                }
                Some((id.clone(), device))
            })
            .collect();
        robot
    }

    /// Save edits to the hardware projection while retaining physical attachment identities.
    pub fn update_description(&mut self, robot: &Robot) -> Result<(), SpecError> {
        robot.validate_model()?;
        let baseline = self.description();
        let mut candidate = self.clone();
        candidate.manifest.name.clone_from(&robot.name);
        if robot.geometry != baseline.geometry {
            candidate.hardware.geometry = Some(robot.geometry);
        }
        candidate.hardware.components.retain(|id, part| {
            if !baseline.devices.contains_key(id) || robot.devices.contains_key(id) {
                return true;
            }
            if part.attachment == Attachment::Cad {
                part.smart_port = None;
                return true;
            }
            false
        });
        for (id, device) in &robot.devices {
            if baseline.devices.get(id) == Some(device) {
                continue;
            }
            let attachment = candidate
                .hardware
                .components
                .get(id)
                .map(|part| part.attachment.clone())
                .unwrap_or_else(|| match device.kind {
                    DeviceKind::Motor | DeviceKind::Rotation => Attachment::Unmodeled,
                    _ => candidate
                        .constraints
                        .chassis_id()
                        .map_or(Attachment::Unmodeled, |id| Attachment::Surveyed {
                            body: id.into(),
                            joint: None,
                        }),
                });
            candidate.hardware.components.insert(
                id.clone(),
                HardwareComponent::from_device(attachment, device.clone()),
            );
        }
        let components = &candidate.hardware.components;
        for group in candidate.groups.values_mut() {
            group.members.retain(|member| match member {
                GroupMember::Component(id) if self.hardware.components.contains_key(id) => {
                    components.contains_key(id)
                }
                _ => true,
            });
        }
        candidate.validate_hardware()?;
        *self = candidate;
        Ok(())
    }

    pub fn can_wire_cad_port(&self, id: &str, port: u8) -> bool {
        (1..=21).contains(&port)
            && self.hardware.components.iter().all(|(other, part)| {
                other == id
                    || part.smart_port != Some(port)
                    || (part.attachment == Attachment::Unmodeled
                        && Some(part.kind) == self.constraints.component_kind(id))
            })
    }

    /// Wire a recognized component. An existing matching unmodeled port becomes this occurrence.
    pub fn wire_cad_component(&mut self, id: &str, port: Option<u8>) {
        let Some(kind) = self.constraints.component_kind(id) else {
            return;
        };
        if let Some(port) = port {
            if !self.can_wire_cad_port(id, port) {
                return;
            }
            let prior_id = self
                .hardware
                .components
                .iter()
                .find(|(other, part)| other.as_str() != id && part.smart_port == Some(port))
                .map(|(id, _)| id.clone());
            if let Some(prior_id) = prior_id
                && let Some(mut prior) = self.hardware.components.remove(&prior_id)
            {
                prior.attachment = Attachment::Cad;
                self.hardware.components.insert(id.into(), prior);
                for group in self.groups.values_mut() {
                    if group
                        .members
                        .remove(&GroupMember::Component(prior_id.clone()))
                    {
                        group.members.insert(GroupMember::Component(id.into()));
                    }
                }
                return;
            }
        }
        if port.is_none() && !self.hardware.components.contains_key(id) {
            return;
        }
        let gearset = self
            .constraints
            .motors
            .iter()
            .find(|motor| motor.id == id)
            .map(|motor| motor.default_gearset.robot_kind());
        let part = self
            .hardware
            .components
            .entry(id.into())
            .or_insert_with(|| HardwareComponent::unwired_cad(kind, gearset));
        if port.is_some() {
            part.gearset = part.gearset.or(gearset);
        }
        part.smart_port = port;
    }
}
