use egui_macroquad::egui as eg;
use ozton_hub::{
    planner::{Route, Segment},
    project::Config,
};

use super::{Handle, Planner};
use crate::theme;

impl Planner {
    pub fn ui(&mut self, ctx: &eg::Context, cfg: &Config, recording: Option<&crate::log::Session>) {
        let keyboard = !ctx.wants_keyboard_input();
        if keyboard && ctx.input(|i| i.modifiers.command && i.key_pressed(eg::Key::Z)) {
            if ctx.input(|i| i.modifiers.shift) {
                self.redo();
            } else {
                self.undo();
            }
        }
        if keyboard && ctx.input(|i| i.modifiers.command && i.key_pressed(eg::Key::S)) {
            self.save(false);
        }
        eg::TopBottomPanel::top("planner_toolbar").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                theme::eyebrow(ui, "PATH PLANNER");
                if ui.button("Open plan").clicked() {
                    if let Some(p) = rfd::FileDialog::new()
                        .add_filter("Plan JSON", &["json"])
                        .pick_file()
                    {
                        if self.dirty {
                            self.pending_load = Some(p);
                        } else {
                            self.load(p);
                        }
                    }
                }
                if ui
                    .button(if self.dirty { "Save *" } else { "Save" })
                    .clicked()
                {
                    self.save(false);
                }
                if ui.button("Save as").clicked() {
                    self.save(true);
                }
                if ui
                    .add_enabled(!self.undo.is_empty(), eg::Button::new("Undo"))
                    .clicked()
                {
                    self.undo();
                }
                if ui
                    .add_enabled(!self.redo.is_empty(), eg::Button::new("Redo"))
                    .clicked()
                {
                    self.redo();
                }
                ui.separator();
                if theme::primary(ui, "Export Rust").clicked() {
                    self.export();
                }
                if ui.button("Copy Rust").clicked() {
                    match self.plan.rust() {
                        Ok(code) => {
                            ctx.copy_text(code);
                            self.message = "Host-side Rust copied".into();
                        }
                        Err(e) => self.message = e,
                    }
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.selectable_value(&mut self.cubic, true, "Cubic");
                ui.selectable_value(&mut self.cubic, false, "Line");
                ui.checkbox(&mut self.show_footprint, "Chassis footprint");
                ui.checkbox(&mut self.show_samples, "Samples");
                if !self.built_paths.is_empty() {
                    ui.checkbox(&mut self.show_built, "Built path");
                    eg::ComboBox::from_id_salt("built_path").selected_text(&self.built_paths[self.built_index].name).show_ui(ui, |ui| {
                        for (i, path) in self.built_paths.iter().enumerate() { ui.selectable_value(&mut self.built_index, i, &path.name); }
                    });
                }
                if recording.is_some() {
                    ui.checkbox(&mut self.show_reference, "Recorded plan");
                    ui.checkbox(&mut self.show_measured, "Measured trace");
                }
                ui.checkbox(&mut self.feet, "Inches");
                if ui
                    .button("Fit field")
                    .on_hover_text("Center and fit the entire CAD field")
                    .clicked()
                {
                    self.view.reset();
                }
                ui.label(&self.message);
            });
        });
        eg::SidePanel::left("planner_tree")
            .resizable(true)
            .default_width(190.0)
            .show(ctx, |ui| {
                theme::eyebrow(ui, "PATH TREE");
                if theme::primary(ui, "Add path").clicked() && self.plan.routes.len() < 100 {
                    self.checkpoint();
                    let name = format!("Path {}", self.plan.routes.len() + 1);
                    self.plan.routes.push(Route {
                        name,
                        ..Default::default()
                    });
                    self.route = self.plan.routes.len() - 1;
                    self.selected = Handle::Start;
                }
                eg::ScrollArea::vertical().show(ui, |ui| {
                    for i in 0..self.plan.routes.len() {
                        let label = self.plan.routes[i].name.clone();
                        if theme::tile(ui, &label, i == self.route).clicked() {
                            self.route = i;
                            self.selected = Handle::Start;
                        }
                        if i == self.route {
                            if ui
                                .selectable_label(self.selected == Handle::Start, "Start")
                                .clicked()
                            {
                                self.selected = Handle::Start;
                            }
                            for j in 0..self.plan.routes[i].segments.len() {
                                let kind = if matches!(
                                    self.plan.routes[i].segments[j],
                                    Segment::Cubic { .. }
                                ) {
                                    "Cubic"
                                } else {
                                    "Line"
                                };
                                if ui
                                    .selectable_label(
                                        self.selected == Handle::End(j),
                                        format!("{:02}  {kind}", j + 1),
                                    )
                                    .clicked()
                                {
                                    self.selected = Handle::End(j);
                                }
                            }
                        }
                    }
                });
            });
        eg::SidePanel::right("planner_control")
            .resizable(true)
            .default_width(285.0)
            .show(ctx, |ui| {
                eg::ScrollArea::vertical().show(ui, |ui| self.inspector(ui, cfg));
            });
        eg::CentralPanel::default()
            .frame(eg::Frame::NONE)
            .show(ctx, |ui| self.canvas(ui, cfg, recording));
        if let Some(path) = self.pending_load.clone() {
            let mut action = 0;
            let modal = eg::Modal::new(eg::Id::new("unsaved_path_changes")).show(ctx, |ui| {
                ui.label("Discard unsaved edits and open the selected plan?");
                ui.horizontal(|ui| {
                    if ui.button("Discard and open").clicked() {
                        action = 1;
                    }
                    if ui.button("Cancel").clicked() {
                        action = 2;
                    }
                });
            });
            if modal.should_close() && action == 0 {
                action = 2;
            }
            if action != 0 {
                self.pending_load = None;
                if action == 1 {
                    self.load(path);
                }
            }
        }
    }
}
