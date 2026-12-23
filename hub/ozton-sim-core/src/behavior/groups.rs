//! A group imports just the inputs of one named condition. Each use gets its own timers.
use std::collections::BTreeSet;

use super::*;

impl Library {
    pub(super) fn expand(&self, source: &Profile) -> Result<Profile, String> {
        let mut nodes = Vec::new();
        for n in &source.nodes {
            if n.id.contains('/') || n.inputs.iter().any(|v| v.contains('/')) {
                return Err("The / separator is reserved for groups".into());
            }
            let Op::Group { profile, output } = &n.op else {
                nodes.push(n.clone());
                continue;
            };
            if !n.inputs.is_empty() {
                return Err(format!(
                    "{}: group inputs come from the source profile",
                    n.id
                ));
            }
            let p = self
                .profiles
                .get(profile)
                .ok_or_else(|| format!("Missing group profile {profile}"))?;
            let mut visited = BTreeSet::new();
            let mut queue = vec![output];
            let scoped = |id: &String| {
                if id == output {
                    n.id.clone()
                } else {
                    format!("{}/{id}", n.id)
                }
            };
            while let Some(id) = queue.pop() {
                if !visited.insert(id) {
                    continue;
                }
                let original = p
                    .nodes
                    .iter()
                    .find(|v| v.id == *id)
                    .ok_or_else(|| format!("Unknown condition {profile}/{id}"))?;
                if !original.op.group_condition() {
                    return Err(format!(
                        "{profile}/{id}: groups can only include conditions and logic"
                    ));
                }
                queue.extend(&original.inputs);
                nodes.push(Node {
                    id: scoped(id),
                    inputs: original.inputs.iter().map(scoped).collect(),
                    xy: n.xy,
                    op: original.op.clone(),
                });
                if nodes.len() > 256 {
                    return Err("Expanded profile exceeds 256 nodes".into());
                }
            }
        }
        Ok(Profile {
            phases: source.phases.clone(),
            nodes,
        })
    }
}
impl Op {
    pub fn group_condition(&self) -> bool {
        use Op::*;
        matches!(
            self,
            Elapsed { .. }
                | Region { .. }
                | Rect { .. }
                | Near { .. }
                | Approaching { .. }
                | Heading { .. }
                | Stationary { .. }
                | All
                | Any
                | Not
                | Branch
                | Edge
                | Stable { .. }
                | Cooldown { .. }
                | Count { .. }
        )
    }
}
