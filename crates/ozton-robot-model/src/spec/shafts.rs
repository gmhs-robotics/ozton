pub use ozton_robot::shafts::{Member, ShaftGraph, signed_ratio};

impl crate::SimRobotSpec {
    pub fn transmission(&self) -> ShaftGraph {
        let mut graph = ShaftGraph::new(self.joints.len());
        for coupling in &self.couplings {
            if coupling.half_gap_rad == 0. && coupling.tension_radius_m.is_none() {
                graph.connect(
                    coupling.joint_a,
                    coupling.joint_b,
                    coupling.ratio,
                    coupling.efficiency,
                );
            }
        }
        graph
    }
}
