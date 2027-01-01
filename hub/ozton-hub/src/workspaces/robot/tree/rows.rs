use ozton_robot_model::RobotCadBundle;

use super::{Branch, Item, State};
use crate::models::robot::tree::Hierarchy;

pub(super) struct Row {
    pub depth: usize,
    pub name: String,
    pub glyph: &'static str,
    pub note: String,
    pub item: Item,
    pub expanded: Option<bool>,
}

impl Row {
    pub(super) fn leaf(
        name: impl Into<String>,
        glyph: &'static str,
        note: impl Into<String>,
        item: Item,
    ) -> Self {
        Self {
            depth: 2,
            name: name.into(),
            glyph,
            note: note.into(),
            item,
            expanded: None,
        }
    }
}

impl State {
    pub(super) fn rows(
        &self,
        model: Option<&Hierarchy>,
        bundle: &RobotCadBundle,
        tags: &[ozton_analysis::project::RobotTag],
    ) -> Vec<Row> {
        let query = self.query.trim().to_lowercase();
        let mut rows = Vec::new();
        let Some(model) = model else {
            return rows;
        };
        let mut attached = std::collections::HashMap::<usize, Vec<Row>>::new();
        let mut add = |mut row: Row| {
            if let Some(owner) = row.item.owner(model, bundle).or_else(|| {
                model
                    .roots
                    .first()
                    .copied()
                    .filter(|_| model.roots.len() == 1)
            }) {
                attached.entry(owner).or_default().push(row);
            } else if row.name.to_lowercase().contains(&query)
                || row.note.to_lowercase().contains(&query)
            {
                row.depth = 0;
                rows.push(row);
            }
        };
        let components = &bundle.overrides.components;
        for (id, cable) in &components.cables {
            add(Row::leaf(
                id,
                "link",
                format!("{:.1} mm", cable.length_m * 1000.),
                Item::String(id.clone()),
            ));
        }
        for (id, band) in &components.rubber_bands {
            add(Row::leaf(
                id,
                "circle",
                band.spec.map_or("Custom", |s| s.model.short_label()),
                Item::Band(id.clone()),
            ));
        }
        for id in components.slides.keys() {
            add(Row::leaf(id, "ruler", "", Item::Slide(id.clone())));
        }
        for (id, sheet) in &components.polycarbonates {
            add(Row::leaf(
                if sheet.label.is_empty() {
                    id
                } else {
                    &sheet.label
                },
                "layers",
                "Sheet",
                Item::Sheet(id.clone()),
            ));
        }
        for contact in &bundle.overrides.contact_materials {
            add(Row::leaf(
                contact.material.id().replace('_', " "),
                "layers",
                "Contact",
                Item::Contact(contact.occurrence.clone()),
            ));
        }
        for (index, tag) in tags.iter().enumerate() {
            add(Row::leaf(
                format!("Tag {}", tag.id),
                "tag",
                format!("{:.1} mm", tag.size_m * 1000.),
                Item::Tag(index),
            ));
        }
        let c = &bundle.constraints;
        for (kind, count) in [
            (Branch::Joints, c.joints.len()),
            (Branch::Gears, c.gear_relations.len()),
            (Branch::Connectors, c.connectors.len()),
        ] {
            for i in 0..count {
                let (name, note) = match kind {
                    Branch::Joints => (&c.joints[i].name, "Revolute"),
                    Branch::Gears => (&c.gear_relations[i].name, "Gearing"),
                    _ => (&c.connectors[i].name, "Connector"),
                };
                let item = Item::Feature(kind, i);
                if item.owner(model, bundle).is_some() || model.roots.len() == 1 {
                    add(Row::leaf(name, "link", note, item));
                }
            }
        }
        for &index in &model.roots {
            self.assembly(&mut rows, model, index, 0, &query, &mut attached);
        }
        rows
    }
}
