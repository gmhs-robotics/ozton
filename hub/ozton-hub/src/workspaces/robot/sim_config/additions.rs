use super::{materials, Form, RobotInteraction, SimConfigPanel};
use crate::workspaces::robot::{Addition, RobotSection, RobotSelection};
impl SimConfigPanel {
    pub(crate) fn additions_ui(&mut self, ui: &mut Form, interaction: &mut RobotInteraction) {
        let Some(bundle) = self.bundle.as_mut() else {
            return;
        };
        let mut edited = false;
        if let Some(kind) = interaction.adding {
            ui.heading(kind.title());
            ui.weak(kind.hint());
            if let Some((_, msg)) = &interaction.notice {
                ui.colored_label(ui.p.yellow, msg);
            }
            if !matches!(kind, Addition::Roller | Addition::Tags) {
                ui.toggle(
                    &mut interaction.show_all_cad_connectors,
                    "Show all CAD connectors",
                );
                if kind == Addition::Tie {
                    use crate::ui::form::units::LengthUnit;
                    ui.weak("Pick the two ends of the exposed strap. This clamps the parts in their current pose.");
                    ui.quantity_unit("Width", &mut interaction.tie_width_m, LengthUnit::Mm, None);
                    ui.quantity_unit(
                        "Thickness",
                        &mut interaction.tie_thickness_m,
                        LengthUnit::Mm,
                        None,
                    );
                }
                let points = &interaction.connectors;
                for (i, id) in points.iter().enumerate() {
                    if let Some(c) = bundle.constraints.connectors.iter().find(|c| c.id == *id) {
                        ui.label(format!("{} · {}", i + 1, c.name));
                    }
                }
                if points.len() > 1 {
                    ui.weak("Click an anchor again to remove it.");
                }
                let ready = match kind {
                    Addition::Tie => points.len() == 2,
                    Addition::Guide => points.len() == 3,
                    Addition::String => points.len() >= 2,
                    _ => false,
                };
                if ready && ui.primary("Finish") {
                    if kind == Addition::Tie {
                        let ties = &mut bundle.overrides.components.zip_ties;
                        let id = (1..)
                            .map(|n| format!("Zip tie {n}"))
                            .find(|id| !ties.contains_key(id))
                            .unwrap();
                        ties.insert(
                            id.clone(),
                            ozton_robot_model::components::ZipTie {
                                anchors: [points[0].clone(), points[1].clone()],
                                width_m: interaction.tie_width_m,
                                thickness_m: interaction.tie_thickness_m,
                            },
                        );
                        if let Err(e) = bundle.compile() {
                            bundle.overrides.components.zip_ties.remove(&id);
                            interaction.notice = Some((false, e.to_string()));
                            return;
                        }
                        edited = true;
                    } else {
                        self.cable_editor
                            .begin(bundle, points, kind == Addition::Guide);
                    }
                    interaction.clear_modes();
                }
            }
            if kind == Addition::Roller
                && ui
                    .section("Choose named grooves", false, |ui| {
                        self.band_pattern_editor.show(ui, bundle)
                    })
                    .unwrap_or_default()
            {
                edited = true;
                interaction.clear_modes();
            }
            if ui.button("Cancel") {
                interaction.clear_modes();
            }
        } else {
            ui.heading("Attachments");
            ui.weak("Shift+A in the viewport adds an attachment.");
            let mut pick = None;
            let properties = &bundle.overrides.components;
            for (id, legacy) in properties
                .rubber_bands
                .keys()
                .map(|id| (id, false))
                .chain(properties.rubber_band_nets.keys().map(|id| (id, true)))
            {
                if ui.button(id) {
                    pick = Some((id.clone(), legacy));
                }
            }
            if let Some((id, legacy)) = pick {
                interaction.selection = Some(if legacy {
                    RobotSelection::RubberBandNet(id)
                } else {
                    self.band_editor.select_band(&id, bundle);
                    RobotSelection::RubberBand(id)
                });
                interaction.set_section(RobotSection::Part);
            }
            let mut remove = None;
            for id in properties.zip_ties.keys() {
                ui.row(|ui| {
                    ui.label(id);
                    if ui.destructive("Remove") {
                        remove = Some(id.clone());
                    }
                });
            }
            if let Some(id) = remove {
                bundle.overrides.components.zip_ties.remove(&id);
                edited = true;
            }
            let count = bundle.pending_ozton_band_pairs();
            if count > 0 && ui.button(format!("Connect {count} named anchor pairs")) {
                let report = bundle.auto_connect_ozton_bands();
                edited |= !report.connected.is_empty();
                for warning in report.warnings {
                    ui.colored_label(ui.p.yellow, warning);
                }
            }
            let previous = interaction.selection.clone();
            materials::select_saved(ui, bundle, interaction);
            if previous != interaction.selection {
                interaction.set_section(RobotSection::Part);
            }
        }
        if interaction.adding.is_none() {
            edited |= self.cable_editor.show(ui, bundle, self.spec.as_ref());
        }
        if edited {
            self.dirty = true;
            self.revision += 1;
            let snapshot = bundle.clone();
            self.recompile(&snapshot);
        }
    }
}
