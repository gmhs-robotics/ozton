use std::collections::HashMap;

use ozton_robot_model::RobotCadBundle;

use super::{rows::Row, Branch, Item, State};
use crate::models::robot::tree::Hierarchy;

impl State {
    pub(super) fn assembly(
        &self,
        rows: &mut Vec<Row>,
        model: &Hierarchy,
        index: usize,
        depth: usize,
        query: &str,
        attached: &mut HashMap<usize, Vec<Row>>,
    ) {
        let node = &model.nodes[index];
        let matches = node.search.contains(query);
        let branch = Branch::Cad(index);
        let expanded = (!node.children.is_empty()).then(|| self.expanded(branch));
        if expanded.is_none() && !matches && !attached.contains_key(&index) {
            return;
        }
        let start = rows.len();
        rows.push(Row {
            depth,
            name: node.name.clone(),
            glyph: if expanded.is_some() {
                "folder"
            } else {
                "layers"
            },
            note: if expanded.is_some() {
                node.children.len().to_string()
            } else {
                String::new()
            },
            item: if expanded.is_some() {
                Item::Branch(branch)
            } else {
                Item::Part(index)
            },
            expanded,
        });
        if expanded != Some(false) {
            for mut property in attached.remove(&index).unwrap_or_default() {
                if matches
                    || property.name.to_lowercase().contains(query)
                    || property.note.to_lowercase().contains(query)
                {
                    property.depth = depth + 1;
                    rows.push(property);
                }
            }
        }
        if expanded == Some(true) {
            for &child in &node.children {
                self.assembly(
                    rows,
                    model,
                    child,
                    depth + 1,
                    if matches { "" } else { query },
                    attached,
                );
            }
        }
        if !matches && rows.len() == start + 1 {
            rows.pop();
        }
    }
}

impl Item {
    pub(super) fn owner(&self, model: &Hierarchy, bundle: &RobotCadBundle) -> Option<usize> {
        let constraints = &bundle.constraints;
        let common = |indices: Vec<usize>| {
            let mut ancestor = *indices.first()?;
            for &index in &indices {
                let mut current = Some(index);
                while current != Some(ancestor) {
                    if let Some(i) = current {
                        current = model.nodes[i].parent;
                    } else {
                        ancestor = model.nodes[ancestor].parent?;
                        current = Some(index);
                    }
                }
            }
            Some(ancestor)
        };
        let body = |id: &str| {
            let body = constraints.bodies.iter().find(|body| body.id == id)?;
            common(
                body.occurrences
                    .iter()
                    .filter_map(|path| model.by_occurrence.get(path).copied())
                    .collect(),
            )
        };
        let anchor = |id: &str| {
            if let Some(connector) = constraints.connectors.iter().find(|c| c.id == id) {
                return body(&connector.body_id);
            }
            let start = id.find('[')?;
            let path = serde_json::Deserializer::from_str(&id[start..])
                .into_iter::<Vec<String>>()
                .next()?
                .ok()?;
            model.by_occurrence.get(&path).copied()
        };
        let components = &bundle.overrides.components;
        match self {
            Item::Part(i) | Item::Branch(Branch::Cad(i)) => model.nodes.get(*i)?.parent,
            Item::Feature(Branch::Joints, index) => {
                body(&constraints.joints.get(*index)?.child_body)
            }
            Item::Feature(Branch::Connectors, index) => {
                body(&constraints.connectors.get(*index)?.body_id)
            }
            Item::Feature(Branch::Gears, index) => {
                let gear = constraints.gear_relations.get(*index)?;
                body(
                    &constraints
                        .joints
                        .iter()
                        .find(|j| j.id == gear.joint_a)?
                        .child_body,
                )
            }
            Item::Band(id) => common(
                components
                    .rubber_bands
                    .get(id)?
                    .anchors
                    .iter()
                    .filter_map(|id| anchor(id))
                    .collect(),
            ),
            Item::String(id) => {
                let cable = components.cables.get(id)?;
                common(
                    [&cable.start, &cable.end]
                        .into_iter()
                        .filter_map(|id| anchor(id))
                        .collect(),
                )
            }
            Item::Contact(path) => model.by_occurrence.get(path).copied(),
            _ => None,
        }
    }
}
