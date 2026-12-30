//! Attachment browser. Keep the edit draft separate until Apply.
use gpui::prelude::*;

use super::{Draft, Editor, Form, RobotCadBundle};
use crate::workspaces::robot::{RobotInteraction, RobotSection, RobotSelection};

impl Editor {
    pub(super) fn list(
        &mut self,
        ui: &mut Form,
        bundle: &RobotCadBundle,
        state: &mut RobotInteraction,
    ) {
        let components = &bundle.overrides.components;
        if ui.text(&mut state.attachment_query, "Find attachment") {
            state.hovered_string = None;
        }
        let query = state.attachment_query.trim().to_lowercase();
        let matches = |id: &str| id.to_lowercase().contains(&query);
        let strings = components
            .cables
            .iter()
            .filter(|(id, _)| matches(id))
            .collect::<Vec<_>>();
        let guides = components
            .slides
            .iter()
            .filter(|(id, _)| matches(id))
            .collect::<Vec<_>>();
        let bands = components
            .rubber_bands
            .iter()
            .map(|(id, b)| {
                (
                    id,
                    b.spec.map_or("Custom", |s| s.model.short_label()),
                    false,
                )
            })
            .chain(
                components
                    .rubber_band_nets
                    .iter()
                    .map(|(id, b)| (id, b.model.short_label(), true)),
            )
            .filter(|(id, _, _)| matches(id))
            .collect::<Vec<_>>();
        if strings.is_empty() && bands.is_empty() && guides.is_empty() {
            ui.weak(if query.is_empty() {
                "No attachments yet"
            } else {
                "No matching attachments"
            });
        }
        if !strings.is_empty() {
            group(ui, "Strings", strings.len(), true, &query, |ui| {
                ui.readout("String", "Rest length");
                for (id, cable) in strings {
                    let name = id.clone();
                    let hover = ui.cx.listener(move |hub, over: &bool, _, cx| {
                        let current = &mut hub.model.robot_ui.hovered_string;
                        if *over {
                            *current = Some(name.clone());
                        } else if current.as_ref() == Some(&name) {
                            *current = None;
                        }
                        cx.notify();
                    });
                    if ui.item_with_hover(
                        id,
                        &format!("{:.1} mm", cable.length_m * 1000.),
                        "link",
                        |row| row.on_hover(hover),
                    ) {
                        state.hovered_string = None;
                        self.open(id, cable);
                    }
                }
            });
        }
        if !bands.is_empty() {
            group(
                ui,
                "Rubber bands",
                bands.len(),
                components.cables.is_empty(),
                &query,
                |ui| {
                    for (id, model, net) in bands {
                        if ui.item(id, model, "circle") {
                            state.selection = Some(if net {
                                RobotSelection::RubberBandNet(id.clone())
                            } else {
                                RobotSelection::RubberBand(id.clone())
                            });
                            state.set_section(RobotSection::Part);
                        }
                    }
                },
            );
        }
        if !guides.is_empty() {
            group(ui, "Linear guides", guides.len(), true, &query, |ui| {
                for (id, slide) in guides {
                    if ui.item(id, "", "ruler") {
                        self.draft = Some(Draft::Slide(id.clone(), slide.clone()));
                    }
                }
            });
        }
        if super::super::mate_connectors(&bundle.constraints.connectors)
            .take(2)
            .count()
            < 2
        {
            ui.weak("Add named mate connectors on the supports and moving stages in Onshape, then reimport.");
        }
    }
}

fn group(
    ui: &mut Form,
    label: &str,
    count: usize,
    expanded: bool,
    query: &str,
    body: impl FnOnce(&mut Form),
) {
    ui.scope(label, |ui| {
        let title = format!("{label} · {count}");
        if query.is_empty() {
            ui.section(title, expanded, |ui| ui.item_list(body));
        } else {
            ui.strong(title);
            ui.item_list(body);
        }
    });
}
