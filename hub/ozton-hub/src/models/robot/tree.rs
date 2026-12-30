//! Reuse the validated scene traversal and picking indices. Onshape names and IDs can
//! contain slashes, so neither is a reliable way to split a flattened path.
use std::collections::{HashMap, HashSet};

use ozton_onshape_import::vex_catalog::clean_display_name;
use ozton_scene::cad::Instance;

pub(crate) struct Node {
    pub name: String,
    pub search: String,
    pub parent: Option<usize>,
    pub children: Vec<usize>,
    pub part: Option<usize>,
}

pub(crate) struct Hierarchy {
    pub nodes: Vec<Node>,
    pub roots: Vec<usize>,
    pub by_occurrence: HashMap<Vec<String>, usize>,
}

impl Hierarchy {
    pub(super) fn new(doc: &gltf::Gltf, instances: &[Instance]) -> Self {
        let used: HashSet<_> = instances
            .iter()
            .flat_map(|i| i.nodes.iter().copied())
            .collect();
        let mut nodes: Vec<_> = doc
            .nodes()
            .map(|node| {
                let name = clean_display_name(node.name().unwrap_or_default());
                let name = if name.is_empty() {
                    format!("Node {}", node.index() + 1)
                } else {
                    name
                };
                Node {
                    search: name.to_lowercase(),
                    name,
                    parent: None,
                    part: None,
                    children: node
                        .children()
                        .map(|n| n.index())
                        .filter(|i| used.contains(i))
                        .collect(),
                }
            })
            .collect();
        for idx in 0..nodes.len() {
            for n in 0..nodes[idx].children.len() {
                let child = nodes[idx].children[n];
                nodes[child].parent = Some(idx);
            }
        }
        let meshes: HashSet<_> = instances
            .iter()
            .filter_map(|i| i.nodes.last().copied())
            .collect();
        let mut by_occurrence = HashMap::new();
        for (index, instance) in instances.iter().enumerate() {
            let Some(&mesh) = instance.nodes.last() else {
                continue;
            };
            // A part instance wrapping one mesh is a single selectable occurrence.
            let owner = nodes[mesh]
                .parent
                .filter(|&i| {
                    !meshes.contains(&i)
                        && nodes[i].children.len() == 1
                        && nodes[i].parent.is_some()
                        && nodes[mesh].children.is_empty()
                })
                .unwrap_or(mesh);
            if owner != mesh {
                nodes[owner].children.clear();
            }
            let node = &mut nodes[owner];
            node.part = Some(index);
            node.search.push(' ');
            node.search.push_str(&instance.label.to_lowercase());
            if !instance.path.is_empty() {
                by_occurrence.entry(instance.path.clone()).or_insert(owner);
            }
        }
        for node in doc
            .nodes()
            .filter(|node| used.contains(&node.index()) && node.mesh().is_none())
        {
            if let Some(path) = ozton_onshape_import::resolve_node_occurrence(&node, true) {
                by_occurrence.entry(path).or_insert(node.index());
            }
        }
        let roots = doc
            .default_scene()
            .or_else(|| doc.scenes().next())
            .into_iter()
            .flat_map(|s| s.nodes())
            .map(|n| n.index())
            .filter(|i| used.contains(i))
            .collect();
        Self {
            nodes,
            roots,
            by_occurrence,
        }
    }
}
