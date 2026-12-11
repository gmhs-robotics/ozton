//! Overview, project switcher and shared 3D viewport.
use std::path::Path;

use eg::RichText;
use egui_macroquad::egui as eg;

use crate::{
    desktop_shell::Page,
    theme::{self, Palette},
    App,
};

impl App {
    pub(crate) fn home(&mut self, ctx: &eg::Context) {
        eg::CentralPanel::default()
            .frame(eg::Frame::NONE.inner_margin(eg::Margin::same(24)))
            .show(ctx, |ui| {
                eg::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        let p = Palette::from_ui(ui);
                        self.overview_header(ui, p);
                        ui.add_space(9.0);
                        let available = ui.available_width();
                        let height = (ui.available_height() - 2.0).clamp(445.0, 690.0);
                        if available >= 850.0 {
                            let right = (available * 0.30).clamp(285.0, 360.0);
                            ui.horizontal_top(|ui| {
                                ui.allocate_ui_with_layout(
                                    eg::vec2(available - right - 12.0, height),
                                    eg::Layout::top_down(eg::Align::Min),
                                    |ui| self.overview_field(ui, height),
                                );
                                ui.add_space(4.0);
                                ui.allocate_ui_with_layout(
                                    eg::vec2(right, 0.0),
                                    eg::Layout::top_down(eg::Align::Min),
                                    |ui| self.overview_sidebar(ui, p),
                                );
                            });
                        } else {
                            self.overview_field(ui, 395.0);
                            self.overview_sidebar(ui, p);
                        }
                    });
            });
    }

    fn overview_header(&mut self, ui: &mut eg::Ui, p: Palette) {
        let title = self
            .project
            .as_ref()
            .map(|project| project.name.as_str())
            .unwrap_or("Robot workspace");
        ui.add(eg::Label::new(RichText::new(title.to_uppercase()).size(34.0)).truncate());
        ui.label(
            RichText::new(if self.project.is_some() {
                "Configure your robot, stage firmware, and review recorded runs."
            } else {
                "Open a robot project to start, or replay a recording on the field."
            })
            .color(p.dim),
        );
        ui.add_space(4.0);
        ui.horizontal_wrapped(|ui| {
            if theme::primary(ui, "Open project…")
                .on_hover_text("Choose a Rust application folder with Cargo.toml")
                .clicked()
            {
                self.pick_project();
            }
            if ui
                .button("New project…")
                .on_hover_text("Set up Ozton in an existing Rust application folder")
                .clicked()
            {
                self.new_project();
            }
            if ui
                .button("Open recording…")
                .on_hover_text("Open a binary Ozton .log recording")
                .clicked()
            {
                self.open_recording();
            }
            if ui.button("View live robot")
                .on_hover_text("View localization from a V5 Controller connected by USB")
                .clicked()
            {
                self.page = Page::Live;
            }
        });
    }

    fn overview_field(&mut self, ui: &mut eg::Ui, height: f32) {
        self.field_view(
            ui,
            "Field preview",
            "Drag to orbit · Shift+drag or 2-finger to pan · Pinch / scroll to zoom",
            height - 83.0,
        );
        if let Some(project) = &self.project {
            let p = Palette::from_ui(ui);
            let surveyed = project.geometry_measured;
            let width = ((ui.available_width() - 2.0 * ui.spacing().item_spacing.x) / 3.0)
                .clamp(128.0, 245.0);
            ui.horizontal_wrapped(|ui| {
                for (label, value, color) in [
                    ("Recordings", self.runs.len().to_string(), p.text),
                    (
                        "Range mounts",
                        project.scene.sensors.len().to_string(),
                        p.text,
                    ),
                    (
                        "Geometry",
                        if surveyed {
                            "Surveyed".into()
                        } else {
                            "Unsurveyed".into()
                        },
                        if surveyed { p.green } else { p.yellow },
                    ),
                ] {
                    theme::panel(ui).show(ui, |ui| {
                        ui.vertical(|ui| {
                            ui.set_min_width(width - 30.0);
                            theme::eyebrow(ui, label);
                            ui.label(RichText::new(value).size(22.0).color(color));
                        });
                    });
                }
            });
        }
    }

    fn overview_sidebar(&mut self, ui: &mut eg::Ui, p: Palette) {
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.heading("Project");
            if let Some(project) = &self.project {
                ui.add(eg::Label::new(RichText::new(&project.name).strong()).truncate());
                if let Some(path) = self.root() {
                    let path = path.display().to_string();
                    ui.add(eg::Label::new(RichText::new(&path).small().color(p.dim)).truncate()).on_hover_text(path);
                }
                if ui.button("Robot setup").on_hover_text("Review hardware, dimensions and sensor mounts").clicked() {
                    self.page = Page::Robot;
                }
            } else {
                ui.label(RichText::new("No project selected").color(p.dim));
                ui.label("Choose a folder with a Cargo.toml. Ozton keeps its project settings with the robot.");
            }
        });
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.heading("Recordings");
            if let Some(run) = &self.recordings.loaded {
                let filename = run.path.file_name().unwrap_or_default().to_string_lossy();
                ui.add(eg::Label::new(RichText::new(filename.as_ref()).strong()).truncate())
                    .on_hover_text(run.path.display().to_string());
                ui.label(RichText::new(format!("{} session(s)", run.sessions.len())).color(p.dim));
                if ui.button("Open in 3D replay").clicked() {
                    self.page = Page::Replay;
                }
            } else {
                ui.label(RichText::new("No active recording").color(p.dim));
                if ui.button("Browse run library").clicked() {
                    self.page = Page::Runs;
                }
            }
        });
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.heading("Recent projects");
            if self.prefs.recent.is_empty() {
                ui.label(RichText::new("Opened projects appear here.").color(p.dim));
            }
            let mut selected = None;
            eg::ScrollArea::vertical()
                .id_salt("recent_projects")
                .max_height(212.0)
                .show(ui, |ui| {
                    for path in &self.prefs.recent {
                        let active = self.manifest.as_ref() == Some(path);
                        let folder_name = path
                            .parent()
                            .and_then(Path::file_name)
                            .unwrap_or_default()
                            .to_string_lossy();
                        let name = self
                            .project
                            .as_ref()
                            .filter(|_| active)
                            .map_or(folder_name.as_ref(), |project| &project.name);
                        if theme::tile(ui, name, active)
                            .on_hover_text(path.display().to_string())
                            .clicked()
                            && !active
                        {
                            selected = Some(path.clone());
                        }
                    }
                });
            if let Some(path) = selected {
                self.open_project(path);
            }
        });
    }

    pub(crate) fn field_view(&mut self, ui: &mut eg::Ui, title: &str, hint: &str, height: f32) {
        let p = Palette::from_ui(ui);
        eg::Frame::new()
            .stroke(eg::Stroke::new(1.0_f32, p.border))
            .inner_margin(eg::Margin::same(1))
            .show(ui, |ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                eg::Frame::new()
                    .fill(p.panel)
                    .inner_margin(eg::Margin::symmetric(13, 7))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(title).strong());
                            ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                                if ui
                                    .small_button("Reset camera")
                                    .on_hover_text(hint)
                                    .clicked()
                                {
                                    self.replay.reset_camera();
                                }
                                ui.add(
                                    eg::Label::new(RichText::new(hint).small().color(p.dim))
                                        .truncate(),
                                );
                            });
                        });
                    });
                let size = eg::vec2(ui.available_width(), (height - 53.0).max(180.0));
                let (rect, response) = ui.allocate_exact_size(size, eg::Sense::click_and_drag());
                let visible_rect = rect.intersect(ui.clip_rect());
                if visible_rect.is_positive() {
                    self.viewport = Some(visible_rect);
                    self.replay.camera_input(ui, &response, visible_rect);
                }
            });
    }
}
