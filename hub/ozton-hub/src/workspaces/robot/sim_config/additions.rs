use super::{materials, Form, RobotInteraction, SimConfigPanel};
use crate::workspaces::robot::{Addition, RobotSection, RobotSelection};
impl SimConfigPanel {
    pub(crate) fn additions_ui(&mut self, ui: &mut Form, interaction: &mut RobotInteraction) {
        let Some(bundle) = self.bundle.as_mut() else {
            return;
        };
        let mut edited = false;
        if let Some(kind) = interaction.adding {
            if kind == Addition::String {
                ui.heading(
                    interaction
                        .drawing
                        .as_ref()
                        .map_or("1 / 3   Select points", |d| d.step()),
                );
            } else {
                ui.heading(kind.title());
            }
            ui.weak(
                interaction
                    .drawing
                    .as_ref()
                    .map_or(kind.hint(), |d| d.hint()),
            );
            if let Some((_, msg)) = &interaction.notice {
                ui.colored_label(ui.p.yellow, msg);
            }
            if kind != Addition::Tags {
                interaction.context.controls(ui);
            }
            if let Some(drawing) = &mut interaction.drawing {
                ui.separator();
                if let Some(start) = drawing
                    .start
                    .as_ref()
                    .and_then(|id| bundle.constraints.connectors.iter().find(|c| &c.id == id))
                {
                    ui.colored_label(ui.p.green, format!("Start · {}", start.display_name()));
                }
                let turns = drawing.start_turns();
                if turns > 0. {
                    ui.monospace(format!("Wrap at start · {turns:.2} turns"));
                }
                ui.weak("Scroll to zoom · Drag to navigate · Backspace to restart");
                if ui.button("Side view") {
                    drawing.align_requested = true;
                }
                if drawing.start.is_some() && ui.button("Restart pull") {
                    drawing.restart();
                    interaction.notice = None;
                }
                if ui.button("Edit points") {
                    interaction.drawing = None;
                    interaction.notice = None;
                }
            } else if !matches!(kind, Addition::Roller | Addition::Tags) {
                ui.toggle(
                    &mut interaction.show_all_cad_connectors,
                    "Show all CAD connectors",
                );
                let points = &mut interaction.connectors;
                if !points.is_empty() {
                    ui.row(|ui| {
                        ui.strong(format!("Selected · {}", points.len()));
                        if ui.button("Undo last") {
                            points.pop();
                        }
                        if ui.button("Clear") {
                            points.clear();
                        }
                    });
                }
                for (i, id) in points.iter().enumerate() {
                    if let Some(c) = bundle.constraints.connectors.iter().find(|c| c.id == *id) {
                        if kind == Addition::String {
                            use ozton_robot_model::components::mechanical::cable::route::{
                                connector, support,
                            };
                            let col = self
                                .spec
                                .as_ref()
                                .and_then(|spec| support(spec, connector(spec, id).ok()?));
                            let shape = col.map_or_else(
                                || "Point endpoint".into(),
                                |p| format!("Ø {:.2} mm", p.radius_m * 2000.),
                            );
                            ui.label(format!("{} · {shape}", c.name));
                        } else {
                            ui.label(format!("{} · {}", i + 1, c.name));
                        }
                    }
                }
                if points.len() > 1 {
                    ui.weak("Click an anchor again to remove it.");
                }
                if kind == Addition::Guide && points.len() == 3 && ui.primary("Finish") {
                    self.cable_editor.begin_guide(bundle, points);
                    interaction.clear_modes();
                } else if kind == Addition::String && points.len() >= 2 && ui.primary("Draw string")
                {
                    match self
                        .spec
                        .as_ref()
                        .ok_or_else(|| crate::HubError::from("Resolve the CAD errors first."))
                        .and_then(|spec| super::super::routing::Drawing::new(spec, points))
                    {
                        Ok(drawing) => {
                            interaction.drawing = Some(drawing);
                            interaction.notice = None;
                            interaction.show_all_cad_connectors = true;
                        }
                        Err(e) => interaction.notice = Some((false, e.to_string())),
                    }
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
            if ui.button(if interaction.redrawing {
                "Cancel redraw"
            } else {
                "Cancel"
            }) {
                interaction.clear_modes();
            }
        } else if !self.cable_editor.active() {
            ui.heading("Attachments");
            ui.row(|ui| {
                for kind in [
                    Addition::String,
                    Addition::Band,
                    Addition::Guide,
                    Addition::Roller,
                ] {
                    ui.command_button(
                        true,
                        false,
                        format!("+ {}", kind.title()),
                        crate::shell::commands::Command::AddRobot(kind),
                    );
                }
            });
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
            edited |= self
                .cable_editor
                .show(ui, bundle, self.spec.as_ref(), interaction);
        }
        if edited {
            self.dirty = true;
            self.revision += 1;
            let snapshot = bundle.clone();
            self.recompile(&snapshot);
        }
    }
}
