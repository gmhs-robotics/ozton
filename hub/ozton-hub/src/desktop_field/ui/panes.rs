use gpui::{div, prelude::*, px, FontWeight};

use super::super::{Data, Source, Tab};
use crate::{theme, Form};

impl Tab {
    /// Compact 3-column live pose summary (less visual clutter, monospace numbers).
    pub(super) fn summary_inspector(&mut self, ui: &mut Form) {
        if let Some(Data::Telemetry(data)) = &self.data {
            let pose = data.session.as_ref().and_then(|s| {
                crate::sim_events::sim_truth_at(s, self.replay.t)
                    .map(|tr| (tr.pose.x, tr.pose.y, tr.pose.heading))
                    .or_else(|| {
                        crate::scene::estimate_at(s, self.replay.t).map(|p| (p.x, p.y, p.h))
                    })
            });
            let pose = pose.or_else(|| data.fallback_pose.map(|[x, y, h]| (x, y, h)));
            let p = ui.p;
            let (xv, yv, hv, ok) = match pose {
                Some((x, y, h)) => (
                    format!("{:.1}\"", x * 39.3701),
                    format!("{:.1}\"", y * 39.3701),
                    format!("{:.0}°", h.to_degrees()),
                    true,
                ),
                None => ("—".into(), "—".into(), "—".into(), false),
            };
            let cell = |label: &'static str, value: String| {
                div()
                    .flex_1()
                    .min_w_0()
                    .flex()
                    .flex_col()
                    .items_center()
                    .py_1p5()
                    .px_1()
                    .rounded_md()
                    .bg(p.bg)
                    .border_1()
                    .border_color(p.border)
                    .child(div().text_size(px(10.)).text_color(p.dim).child(label))
                    .child(
                        div()
                            .font_family(theme::mono_font())
                            .text_size(px(12.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(if ok { p.text } else { p.dim })
                            .child(value),
                    )
            };
            ui.push(
                div()
                    .flex()
                    .w_full()
                    .gap_1p5()
                    .child(cell("X", xv))
                    .child(cell("Y", yv))
                    .child(cell("ANGLE", hv)),
            );
        }
    }

    pub(super) fn display_card(&mut self, ui: &mut Form) {
        if let Some(Data::Telemetry(data)) = &self.data {
            let default_view = self.default_view();
            let layout = data.layout;
            ui.card_section("Display", false, |ui| {
                self.replay
                    .display_inspector_rows(ui, default_view, layout);
                self.replay.overlay_menu(ui);
            });
        }
    }

    pub(super) fn properties(&mut self, ui: &mut Form) {
        match &self.data {
            Some(Data::Telemetry(data)) => {
                if let Source::Simulation(sim) = &mut self.source {
                    sim.controls_panel(ui, data.session.is_some());
                }
                if let Source::Replay { run, index } = &self.source {
                    if let Some(streams) = run.stream_timing.get(*index) {
                        ui.card_section("Timing", false, |ui| {
                            self.replay.recording_timing(ui, streams);
                        });
                    }
                }
                if let (Some(session), Some(report)) = (&data.session, &data.report) {
                    ui.card_section("Details & logs", false, |ui| {
                        self.replay.inspector(ui, session, report);
                    });
                } else if let Source::Usb(live) = &self.source {
                    ui.card_section("USB details", false, |ui| {
                        live.inspector(ui);
                    });
                }
            }
            Some(Data::Camera(camera)) => {
                if let Source::Camera(view) = &mut self.source {
                    view.inspector(ui, camera);
                }
            }
            None => {}
        }
    }
}
