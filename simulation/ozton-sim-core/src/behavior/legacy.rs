//! Import phase-scoped graphs as explicit conditions on their effects.
use super::*;
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub(super) struct StoredProfile {
    phases: Option<Vec<Phase>>,
    nodes: Vec<Node>,
}

impl TryFrom<StoredProfile> for Profile {
    type Error = crate::SimulationError;
    fn try_from(stored: StoredProfile) -> Result<Self, Self::Error> {
        let mut profile = Profile {
            nodes: stored.nodes,
        };
        let Some(phases) = stored.phases else {
            return Ok(profile);
        };
        if phases.is_empty() || phases.contains(&Phase::Disabled) {
            return Err("Invalid legacy phase selection".into());
        }
        let phase = phases[0];
        if phases.iter().any(|p| *p != phase) {
            return Ok(profile);
        }
        let mut ids = profile
            .nodes
            .iter()
            .map(|n| n.id.clone())
            .collect::<std::collections::BTreeSet<_>>();
        let mut fresh = |label: &str| {
            (1..)
                .map(|i| format!("{label} {i}"))
                .find(|id| ids.insert(id.clone()))
                .unwrap()
        };
        let gate = fresh("Phase");
        let mut extra = vec![];
        for node in &mut profile.nodes {
            let [x, y] = node.xy;
            if matches!(node.op, Op::Assert { .. }) && node.inputs.len() == 1 {
                node.inputs.insert(0, gate.clone());
            } else if matches!(
                node.op,
                Op::Assert { .. } | Op::Fail { .. } | Op::Partner { .. } | Op::Action { .. }
            ) {
                let Some(trigger) = node.inputs.first_mut() else {
                    return Err(format!("{} needs a trigger", node.id).into());
                };
                let id = fresh("And");
                extra.push(Node {
                    id: id.clone(),
                    inputs: vec![gate.clone(), trigger.clone()],
                    xy: [x - 0.23, y + 0.16],
                    op: Op::All,
                });
                *trigger = id;
            }
        }
        let left = profile.nodes.iter().map(|n| n.xy[0]).fold(0., f32::min);
        profile.nodes.push(Node {
            id: gate,
            inputs: vec![],
            xy: [left - 0.25, 0.],
            op: Op::During { phase },
        });
        profile.nodes.extend(extra);
        Ok(profile)
    }
}
