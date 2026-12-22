use std::{
    collections::{BTreeMap, BTreeSet},
    path::Path,
};

use ozton_analysis::project::CadJoint;

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Selector {
    Node(usize),
    Occurrence(Vec<String>),
}

impl Selector {
    pub(super) fn from_joint(joint: &CadJoint) -> Self {
        joint.gltf_node.map_or_else(
            || Self::Occurrence(joint.onshape_occurrence.clone()),
            Self::Node,
        )
    }

    pub(super) fn assign(&self, joint: &mut CadJoint) {
        match self {
            Self::Node(index) => {
                joint.gltf_node = Some(*index);
                joint.onshape_occurrence.clear();
            }
            Self::Occurrence(path) => {
                joint.gltf_node = None;
                joint.onshape_occurrence.clone_from(path);
            }
        }
    }
}

pub(super) fn load(path: &Path, occurrences: bool) -> Result<Vec<(Selector, String)>, String> {
    let model = gltf::Gltf::open(path).map_err(|error| error.to_string())?;
    let scene = model
        .default_scene()
        .or_else(|| model.scenes().next())
        .ok_or("No GLB scene")?;
    let mut labels = BTreeMap::new();
    let mut rendered = BTreeSet::new();
    let mut visited = BTreeSet::new();
    let mut pending: Vec<_> = scene
        .nodes()
        .map(|node| (node, Vec::new(), Vec::new()))
        .collect();
    while let Some((node, mut ancestors, mut occurrence)) = pending.pop() {
        let index = node.index();
        if !visited.insert(index) {
            return Err("Model contains a cycle or a repeated node".into());
        }
        let name = node.name().unwrap_or("Unnamed node");
        if occurrences {
            if let Some(ids) =
                ozton_sim_onshape::resolve_node_occurrence(&node, !occurrence.is_empty())
            {
                let part = ids.last().expect("nonempty occurrence");
                labels.insert(
                    Selector::Occurrence(ids.clone()),
                    format!("{name} · {part}"),
                );
                occurrence = ids;
            }
        } else {
            ancestors.push(index);
            labels.insert(Selector::Node(index), format!("{name} · #{index}"));
        }
        if node.mesh().is_some_and(|mesh| {
            mesh.primitives()
                .any(|primitive| primitive.mode() == gltf::mesh::Mode::Triangles)
        }) {
            if occurrences {
                rendered.extend(
                    (1..=occurrence.len()).map(|n| Selector::Occurrence(occurrence[..n].to_vec())),
                );
            } else {
                rendered.extend(ancestors.iter().copied().map(Selector::Node));
            }
        }
        pending.extend(
            node.children()
                .map(|child| (child, ancestors.clone(), occurrence.clone())),
        );
    }
    let mut choices: Vec<_> = labels
        .into_iter()
        .filter(|(key, _)| rendered.contains(key))
        .collect();
    choices.sort_by(|(_, left), (_, right)| left.cmp(right));
    Ok(choices)
}
