//! Desktop feedback for completed actions and background operations.
use std::{collections::VecDeque, time::Instant};

use egui_macroquad::egui as eg;

use crate::theme::{self, Palette};

struct Notice {
    id: u64,
    text: String,
    error: bool,
    since: Instant,
}

#[derive(Default)]
pub struct Feedback {
    toasts: VecDeque<Notice>,
    next: u64,
    last_error: Option<String>,
    details: bool,
}

impl Feedback {
    pub fn showing_details(&self) -> bool {
        self.details
    }
    pub fn success(&mut self, text: String) {
        self.push(text, false);
    }

    pub fn error(&mut self, text: String) {
        self.last_error = Some(text.clone());
        self.push(text, true);
    }

    fn push(&mut self, text: String, error: bool) {
        crate::desktop_journal::event(if error { "ERROR" } else { "INFO" }, "ui", &text);
        self.next += 1;
        self.toasts.push_front(Notice {
            id: self.next,
            text,
            error,
            since: Instant::now(),
        });
        self.toasts.truncate(3);
    }

    pub fn status(&mut self, ui: &mut eg::Ui) {
        let path = crate::desktop_journal::path();
        if ui
            .add_enabled(path.is_some(), eg::Button::new("Hub log…"))
            .on_hover_text(path.map_or_else(
                || "Diagnostic log unavailable".into(),
                |p| p.display().to_string(),
            ))
            .clicked()
        {
            if let Some(destination) = rfd::FileDialog::new()
                .set_file_name("ozton-hub-diagnostics.jsonl")
                .add_filter("Hub diagnostics", &["jsonl"])
                .save_file()
            {
                match crate::desktop_journal::export(&destination) {
                    Ok(()) => self.success(format!("Hub log saved to {}", destination.display())),
                    Err(error) => self.error(format!("Could not export Hub log: {error}")),
                }
            }
        }
        if self.last_error.is_some()
            && ui
                .small_button("Last error")
                .on_hover_text("View and copy the most recent error")
                .clicked()
        {
            self.details = true;
        }
    }

    pub fn show(&mut self, ctx: &eg::Context, obscured: bool) {
        if self.details && !obscured {
            if let Some(error) = &self.last_error {
                let modal = eg::Modal::new(eg::Id::new("error_details")).show(ctx, |ui| {
                    ui.set_width(475.0);
                    ui.heading("Error details");
                    eg::ScrollArea::vertical().max_height(265.0).show(ui, |ui| {
                        ui.add(eg::Label::new(eg::RichText::new(error).monospace()).wrap());
                    });
                    ui.horizontal(|ui| {
                        if ui.button("Copy details").clicked() {
                            ctx.copy_text(error.clone());
                        }
                        ui.button("Close").clicked()
                    })
                    .inner
                });
                if modal.inner || modal.should_close() {
                    self.details = false;
                }
            }
        }
        self.toasts
            .retain(|notice| notice.since.elapsed().as_secs_f32() < notice.lifetime());
        if self.toasts.is_empty() || obscured {
            return;
        }
        eg::Area::new(eg::Id::new("notifications"))
            .order(eg::Order::Foreground)
            .anchor(eg::Align2::RIGHT_BOTTOM, [-18.0, -42.0])
            .show(ctx, |ui| {
                for notice in &self.toasts {
                    let age = notice.since.elapsed().as_secs_f32();
                    let remaining = notice.lifetime() - age;
                    ui.push_id(notice.id, |ui| {
                        let opacity = (age / 0.16).min(remaining / 0.25).clamp(0.0, 1.0);
                        ui.set_opacity(opacity);
                        let p = Palette::from_ui(ui);
                        theme::panel(ui).show(ui, |ui| {
                            ui.set_width(300.0_f32.min(ctx.screen_rect().width() - 56.0).max(80.0));
                            let color = if notice.error { p.red } else { p.green };
                            ui.colored_label(
                                color,
                                if notice.error {
                                    "Action failed"
                                } else {
                                    "Completed"
                                },
                            );
                            ui.add(
                                eg::Label::new(notice.text.lines().next().unwrap_or("")).truncate(),
                            );
                            if notice.error && ui.small_button("View details").clicked() {
                                self.last_error = Some(notice.text.clone());
                                self.details = true;
                            }
                            ui.add(
                                eg::ProgressBar::new(remaining / notice.lifetime())
                                    .desired_height(2.0)
                                    .fill(color),
                            );
                        });
                    });
                    ctx.request_repaint_after(std::time::Duration::from_millis(50));
                }
            });
    }
}

impl Notice {
    fn lifetime(&self) -> f32 {
        if self.error {
            9.0
        } else {
            4.5
        }
    }
}

pub fn progress(ui: &mut eg::Ui, width: f32, fraction: Option<f32>) {
    let p = Palette::from_ui(ui);
    if let Some(fraction) = fraction {
        let fraction = ui
            .ctx()
            .animate_value_with_time(ui.next_auto_id(), fraction, 0.20);
        ui.add(
            eg::ProgressBar::new(fraction)
                .desired_width(width)
                .desired_height(4.0)
                .fill(p.accent),
        );
    } else {
        let (rect, _) = ui.allocate_exact_size(eg::vec2(width, 4.0), eg::Sense::hover());
        ui.painter().rect_filled(rect, 2.0, p.raised);
        let t = ui.input(|input| input.time) as f32;
        let start = rect.left() + (0.5 - 0.5 * (t * 4.0).cos()) * rect.width() * 0.70;
        let active = eg::Rect::from_min_size(
            eg::pos2(start, rect.top()),
            eg::vec2(rect.width() * 0.30, 4.0),
        );
        ui.painter().rect_filled(active, 2.0, p.accent);
        ui.ctx().request_repaint();
    }
}
