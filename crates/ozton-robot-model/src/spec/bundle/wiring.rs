use super::{Attachment, GroupMember, HardwareComponent, RobotCadBundle};

impl RobotCadBundle {
    /// Keep a device's configuration and field while replacing its CAD occurrence.
    /// The operator must choose the replacement in the port picker after import.
    pub fn detach_for_reimport(&mut self, id: &str) {
        if !self
            .hardware
            .wiring
            .as_ref()
            .is_some_and(|w| w.devices.contains_key(id))
            || !self
                .hardware
                .components
                .get(id)
                .is_some_and(|part| part.attachment == Attachment::Cad)
        {
            return;
        }
        let mut new_id = format!("unbound:{id}");
        while self.hardware.components.contains_key(&new_id) {
            new_id.insert_str(0, "unbound:");
        }
        self.move_component(id, &new_id, Attachment::Unmodeled);
    }

    fn move_component(&mut self, old: &str, new: &str, attachment: Attachment) {
        let Some(mut part) = self.hardware.components.remove(old) else {
            return;
        };
        if let Some(wiring) = &mut self.hardware.wiring {
            wiring.remap(old, new);
        }
        if self.hardware.drivetrain.excluded_sensors.remove(old) {
            self.hardware.drivetrain.excluded_sensors.insert(new.into());
        }
        part.attachment = attachment;
        self.hardware.components.insert(new.into(), part);
        for group in self.groups.values_mut() {
            if group.members.remove(&GroupMember::Component(old.into())) {
                group.members.insert(GroupMember::Component(new.into()));
            }
        }
    }

    /// CAD port tags cannot select a replacement for a named device.
    pub fn can_wire_cad_port(&self, id: &str, port: u8) -> bool {
        self.can_assign_cad_port(id, port)
            && !self.hardware.wiring.as_ref().is_some_and(|w| {
                w.devices.keys().any(|key| {
                    key != id
                        && self
                            .hardware
                            .components
                            .get(key)
                            .is_some_and(|p| p.smart_port == Some(port))
                })
            })
    }

    pub fn can_assign_cad_port(&self, id: &str, port: u8) -> bool {
        (1..=21).contains(&port)
            && self.hardware.components.iter().all(|(other, part)| {
                other == id
                    || part.smart_port != Some(port)
                    || (part.attachment == Attachment::Unmodeled
                        && Some(part.kind) == self.constraints.component_kind(id)
                        && !self
                            .hardware
                            .wiring
                            .as_ref()
                            .is_some_and(|w| w.devices.contains_key(id)))
            })
    }

    /// Wire a recognized component. An existing matching unmodeled port becomes this occurrence.
    pub fn wire_cad_component(&mut self, id: &str, port: Option<u8>) {
        let Some(kind) = self.constraints.component_kind(id) else {
            return;
        };
        if let Some(port) = port {
            if !self.can_assign_cad_port(id, port) {
                return;
            }
            let prior_id = self
                .hardware
                .components
                .iter()
                .find(|(other, part)| other.as_str() != id && part.smart_port == Some(port))
                .map(|(id, _)| id.clone());
            if let Some(prior_id) = prior_id {
                self.move_component(&prior_id, id, Attachment::Cad);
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
        if let Some(wiring) = &mut self.hardware.wiring
            && let Some(device) = part.device()
        {
            wiring.suggest(id, &device);
        }
    }
}
