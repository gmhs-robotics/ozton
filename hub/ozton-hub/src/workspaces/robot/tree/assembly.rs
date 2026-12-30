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
    ) {
        let node = &model.nodes[index];
        let matches = node.search.contains(query);
        let branch = Branch::Cad(index);
        let expanded = (!node.children.is_empty()).then(|| self.expanded(branch));
        if expanded.is_none() && !matches {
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
        if expanded == Some(true) {
            for &child in &node.children {
                self.assembly(
                    rows,
                    model,
                    child,
                    depth + 1,
                    if matches { "" } else { query },
                );
            }
        }
        if !matches && rows.len() == start + 1 {
            rows.pop();
        }
    }

    pub(super) fn features(&self, rows: &mut Vec<Row>, bundle: &RobotCadBundle, query: &str) {
        let c = &bundle.constraints;
        for (key, name, count) in [
            (Branch::Joints, "Revolute mates", c.joints.len()),
            (Branch::Gears, "Gear relations", c.gear_relations.len()),
            (Branch::Connectors, "Mate connectors", c.connectors.len()),
        ] {
            if count == 0 {
                continue;
            }
            let expanded = self.expanded(key);
            let start = rows.len();
            rows.push(Row {
                depth: 0,
                name: name.into(),
                glyph: "nodes",
                note: count.to_string(),
                item: Item::Branch(key),
                expanded: Some(expanded),
            });
            if !expanded {
                continue;
            }
            let all = name.to_lowercase().contains(query);
            for index in 0..count {
                let label = match key {
                    Branch::Joints => &c.joints[index].name,
                    Branch::Gears => &c.gear_relations[index].name,
                    _ => &c.connectors[index].name,
                };
                if !all && !label.to_lowercase().contains(query) {
                    continue;
                }
                let mut row = Row::leaf(
                    super::super::sim_config::compact_cad_label(label),
                    "link",
                    "",
                    Item::Feature(key, index),
                );
                if row.name.is_empty() {
                    row.name = format!("{name} {}", index + 1);
                }
                row.depth = 1;
                rows.push(row);
            }
            if !all && rows.len() == start + 1 {
                rows.pop();
            }
        }
    }
}
