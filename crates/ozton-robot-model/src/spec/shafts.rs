//! Signed angular ratios shared by import, starting poses and the runtime.
//! Callers choose which edges are rigid (e.g. slack chains stay separate).
pub use ozton_robot::shafts::{Member, ShaftGraph};

use crate::{
    ConnectionKind, SimRobotSpec,
    components::{
        gear::{Gear, GearMesh},
        mechanical::chain::Chain,
    },
};

impl SimRobotSpec {
    /// Classify each mate once. A CAD chain takes precedence over its mate.
    pub fn transmission(&self) -> (ShaftGraph, Vec<GearMesh>, Vec<GearMesh>) {
        let mut graph = ShaftGraph::new(self.joints.len());
        let mut meshes = Vec::new();
        let mut chains: Vec<_> = self
            .cad
            .iter()
            .flat_map(|cad| &cad.chain_runs)
            .map(|run| {
                let [a, b] = run.joints;
                GearMesh {
                    a,
                    b,
                    ratio: run.signs[0] * run.signs[1],
                    half_gap: f64::from(run.drive.slack()) / f64::from(run.drive.travel_per_rad()),
                    efficiency: 1.,
                }
            })
            .collect();
        for c in &self.connections {
            let [Some(a), Some(b)] =
                [&c.joint_a, &c.joint_b].map(|id| self.joints.iter().position(|j| j.id == *id))
            else {
                continue;
            };
            let Some(ratio) = c.kind.signed_ratio_b_per_a() else {
                continue;
            };
            let efficiency = c.efficiency.clamp(0.4, 1.);
            if let Some(chain) = chains
                .iter_mut()
                .find(|m| [m.a, m.b] == [a, b] || [m.b, m.a] == [a, b])
            {
                chain.efficiency = efficiency;
                if let ConnectionKind::Chain { slack_rad, .. } = c.kind {
                    chain.half_gap = Chain { slack_rad }.half_gap();
                }
                continue;
            }
            let half_gap = match c.kind {
                ConnectionKind::GearRelation { .. } => {
                    Gear::half_gap(&self.components.gears, c, ratio)
                }
                ConnectionKind::Chain { slack_rad, .. } => Chain { slack_rad }.half_gap(),
            };
            if half_gap > 0. {
                meshes.push(GearMesh {
                    a,
                    b,
                    ratio,
                    half_gap,
                    efficiency,
                });
            } else {
                graph.connect(a, b, ratio, efficiency);
            }
        }
        (graph, meshes, chains)
    }
}
