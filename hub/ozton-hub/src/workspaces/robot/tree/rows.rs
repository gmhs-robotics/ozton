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
        let mut group = |key: Branch, label: &str, glyph, items: Vec<Row>| {
            let mut items = items;
            if !query.is_empty() && !label.to_lowercase().contains(&query) {
                items.retain(|i| {
                    i.name.to_lowercase().contains(&query) || i.note.to_lowercase().contains(&query)
                });
            }
            if items.is_empty() {
                return;
            }
            let expanded = self.expanded(key);
            rows.push(Row {
                depth: 1,
                name: label.into(),
                glyph,
                note: items.len().to_string(),
                item: Item::Branch(key),
                expanded: Some(expanded),
            });
            if expanded {
                rows.extend(items);
            }
        };
        let p = &bundle.overrides.components;
        group(
            Branch::Strings,
            "Strings",
            "link",
            p.cables
                .iter()
                .map(|(id, c)| {
                    Row::leaf(
                        id,
                        "link",
                        format!("{:.1} mm", c.length_m * 1000.),
                        Item::String(id.clone()),
                    )
                })
                .collect(),
        );
        group(
            Branch::Bands,
            "Rubber bands",
            "circle",
            p.rubber_bands
                .iter()
                .map(|(id, b)| {
                    Row::leaf(
                        id,
                        "circle",
                        b.spec.map_or("Custom", |s| s.model.short_label()),
                        Item::Band(id.clone(), false),
                    )
                })
                .chain(p.rubber_band_nets.iter().map(|(id, b)| {
                    Row::leaf(
                        id,
                        "circle",
                        b.model.short_label(),
                        Item::Band(id.clone(), true),
                    )
                }))
                .collect(),
        );
        group(
            Branch::Slides,
            "Linear guides",
            "ruler",
            p.slides
                .keys()
                .map(|id| Row::leaf(id, "ruler", "", Item::Slide(id.clone())))
                .collect(),
        );
        group(
            Branch::Materials,
            "Materials",
            "layers",
            p.polycarbonates
                .iter()
                .map(|(id, s)| {
                    Row::leaf(
                        if s.label.is_empty() { id } else { &s.label },
                        "layers",
                        "Sheet",
                        Item::Sheet(id.clone()),
                    )
                })
                .chain(bundle.overrides.contact_materials.iter().map(|c| {
                    let name = model
                        .and_then(|m| {
                            m.by_occurrence
                                .get(&c.occurrence)
                                .map(|i| m.nodes[*i].name.as_str())
                        })
                        .unwrap_or("CAD part");
                    Row::leaf(
                        name,
                        "layers",
                        c.material.id().replace('_', " "),
                        Item::Contact(c.occurrence.clone()),
                    )
                }))
                .collect(),
        );
        group(
            Branch::Tags,
            "AprilTags",
            "tag",
            tags.iter()
                .enumerate()
                .map(|(i, t)| {
                    Row::leaf(
                        format!("Tag {}", t.id),
                        "tag",
                        format!("{:.1} mm", t.size_m * 1000.),
                        Item::Tag(i),
                    )
                })
                .collect(),
        );
        if !rows.is_empty() {
            let expanded = self.expanded(Branch::Components);
            if !expanded {
                rows.clear();
            }
            rows.insert(
                0,
                Row {
                    depth: 0,
                    name: "Components".into(),
                    glyph: "layers",
                    note: String::new(),
                    item: Item::Branch(Branch::Components),
                    expanded: Some(expanded),
                },
            );
        }
        if let Some(model) = model {
            for &index in &model.roots {
                self.assembly(&mut rows, model, index, 0, &query);
            }
        }
        self.features(&mut rows, bundle, &query);
        rows
    }
}
