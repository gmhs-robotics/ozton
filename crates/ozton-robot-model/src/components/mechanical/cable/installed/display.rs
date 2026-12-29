use super::*;

impl InstalledCable {
    /// Tension is solved before integration. Carry the contacts through the
    /// final displacement without applying another impulse or advancing time.
    pub fn save_contacts_at(
        &self,
        bodies: &RigidBodySet,
        cable: &mut Cable,
    ) -> Result<(), crate::ModelError> {
        let mut route = self.route.clone();
        route
            .follow(|i| *bodies[self.pulls[i].handle].position())
            .ok_or("Cannot resolve the final string contacts.")?;
        route.save_contacts(cable);
        Ok(())
    }

    /// World-space segments for a simulation frame, including newly acquired contacts.
    pub fn segments(&self, bodies: &RigidBodySet) -> Vec<[[f32; 3]; 2]> {
        let mut lines = Vec::new();
        if !self.state.broken && !self.state.unresolved {
            let length = self.route.segments(
                |i| *bodies[self.pulls[i].handle].position(),
                |a, b| {
                    lines.push([a, b].map(|v| v.map(|x| x as f32)));
                },
            );
            if length.is_none() {
                lines.clear();
            }
        }
        lines
    }
}
