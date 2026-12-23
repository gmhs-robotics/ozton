//! Project launcher (shown only when no project is open) and shared 3D field viewport.
use eframe::egui as eg;
use eg::RichText;

use crate::{
    theme::{self, Palette},
    App,
};

impl App {
    pub(crate) fn launcher(&mut self, ctx: &eg::Context) {
        eg::CentralPanel::default()
            .frame(
                eg::Frame::new()
                    .fill(Palette::from_ui_context(ctx).bg)
                    .inner_margin(16),
            )
            .show(ctx, |ui| {
                let height = ui.available_height();
                eg::ScrollArea::vertical()
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        let id = ui.id().with("start_height");
                        let measured = ui.data(|data| data.get_temp::<f32>(id)).unwrap_or_default();
                        ui.add_space(((height - measured) * 0.5).max(0.0));
                        let width = ui.available_width().min(472.0);
                        let content = ui.vertical_centered(|ui| {
                            ui.allocate_ui_with_layout(
                                eg::vec2(width, 0.0),
                                eg::Layout::top_down(eg::Align::Min),
                                |ui| {
                                    ui.set_width(width);
                                    self.launcher_content(ui);
                                },
                            );
                        });
                        let actual = content.response.rect.height();
                        if (actual - measured).abs() > 0.5 {
                            ui.data_mut(|data| data.insert_temp(id, actual));
                            ctx.request_discard("Center project list");
                        }
                    });
            });
    }

    fn launcher_content(&mut self, ui: &mut eg::Ui) {
        theme::section(
            ui,
            "Robot projects",
            "Open a VEX V5 Rust application folder or add Ozton settings to an existing app.",
        );
        ui.horizontal_wrapped(|ui| {
            if theme::primary(ui, "Open project…").clicked() {
                self.pick_project();
            }
            if theme::v2_button(ui, "New project…", theme::ButtonVariant::Secondary).clicked() {
                self.new_project();
            }
        });
        if !self.prefs.recent.is_empty() {
            ui.add_space(16.0);
            self.recent_projects(ui);
        }
        ui.add_space(12.0);
        ui.separator();
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(!self.recordings.busy(), eg::Button::new("Open recording…"))
                .on_hover_text("Ctrl+O")
                .clicked()
            {
                self.open_recording();
            }
            ui.weak("Use Field for live USB sessions.");
        });
    }

    pub(crate) fn recent_projects(&mut self, ui: &mut eg::Ui) {
        theme::inspector_eyebrow(ui, "RECENT PROJECTS");
        let mut selected = None;
        for path in self
            .prefs
            .recent
            .iter()
            .filter(|path| Some(*path) != self.manifest.as_ref())
        {
            let dir = path.parent().unwrap_or(path);
            let name = dir.file_name().unwrap_or_default().to_string_lossy();
            let (rect, response) =
                ui.allocate_exact_size(eg::vec2(ui.available_width(), 48.0), eg::Sense::click());
            let p = Palette::from_ui(ui);
            let visuals = ui.style().interact(&response);
            ui.painter().rect(
                rect,
                6.0,
                if response.hovered() || response.has_focus() {
                    visuals.bg_fill
                } else {
                    p.panel
                },
                visuals.bg_stroke,
                eg::StrokeKind::Inside,
            );
            let text = ui
                .painter()
                .with_clip_rect(rect.shrink2(eg::vec2(12.0, 0.0)));
            let origin = rect.left_center() + eg::vec2(12.0, 0.0);
            text.text(
                origin - eg::vec2(0.0, 9.0),
                eg::Align2::LEFT_CENTER,
                &name,
                eg::FontId::proportional(14.0),
                p.text,
            );
            text.text(
                origin + eg::vec2(0.0, 9.0),
                eg::Align2::LEFT_CENTER,
                dir.display(),
                eg::FontId::monospace(11.5),
                p.muted,
            );
            response.widget_info(|| eg::WidgetInfo::labeled(eg::WidgetType::Button, true, &name));
            if response.on_hover_text(dir.display().to_string()).clicked() {
                selected = Some(path.clone());
            }
        }
        if let Some(path) = selected {
            self.open_project(path);
        }
    }

    pub(crate) fn robot_view(&mut self, ui: &mut eg::Ui, title: &str, hint: &str, height: f32) {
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
                            ui.label(RichText::new(title).strong()).on_hover_text(hint);
                            ui.with_layout(eg::Layout::right_to_left(eg::Align::Center), |ui| {
                                if ui
                                    .toggle_value(&mut self.preview_field, "Field")
                                    .on_hover_text("Show the competition field around the robot")
                                    .changed()
                                {
                                    self.preview.reset_camera();
                                }
                            });
                        });
                    });
                let size = eg::vec2(
                    ui.available_width(),
                    (height - ui.min_rect().height() - 4.0).max(2.0),
                );
                let (rect, response) = ui.allocate_exact_size(size, eg::Sense::click_and_drag());
                let visible_rect = rect.intersect(ui.clip_rect());
                if visible_rect.is_positive() {
                    self.viewport = Some(visible_rect);
                    let view = if self.preview_field {
                        crate::desktop_replay::SceneView::Field
                    } else {
                        crate::desktop_replay::SceneView::Robot
                    };
                    self.preview.scene_camera_input(ui, &response, rect, view);
                    self.paint_robot_preview(ui, &response, rect);
                    self.preview.navigation(ui, visible_rect);
                }
            });
    }
}

#[test]
fn first_run_centers_actions_and_keeps_the_mark_in_both_themes() {
    let mut app = App::default();
    app.prefs.recent.clear();
    for (light, size) in [
        (true, eg::vec2(640.0, 420.0)),
        (false, eg::vec2(1280.0, 720.0)),
    ] {
        let ctx = eg::Context::default();
        theme::install_fonts(&ctx);
        theme::apply(&ctx, light, theme::Accent::Cyan);
        let screen = eg::Rect::from_min_size(eg::Pos2::ZERO, size);
        let output = ctx.run(
            eg::RawInput {
                screen_rect: Some(screen),
                ..Default::default()
            },
            |ctx| app.ui(ctx),
        );
        let label = |name: &str| {
            output.shapes.iter().find_map(|shape| match &shape.shape {
                eg::Shape::Text(t) if t.galley.text() == name => Some(t.visual_bounding_rect()),
                _ => None,
            })
        };
        for action in ["Open project…", "New project…", "Open recording…"] {
            assert!(screen.contains_rect(label(action).unwrap()), "{action}");
        }
        assert!(label("RECENT PROJECTS").is_none());
        let top = label("Robot projects").unwrap().top();
        let bottom = label("Open recording…").unwrap().bottom();
        assert!(
            ((top + bottom) - (size.y + 48.0)).abs() < 32.0,
            "{top} to {bottom}"
        );
        assert!(output.shapes.iter().any(|shape| matches!(&shape.shape,
            eg::Shape::Mesh(m) if m.vertices.len() == 18 &&
                m.vertices.iter().all(|v| v.color == theme::rgb(0xF5C518))
        )));
    }
}
