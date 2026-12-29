use super::*;

impl InstalledCable {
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
