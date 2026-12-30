use gpui::{div, prelude::*, FontWeight};

use super::super::{Data, Source, Tab};
use crate::{
    shell::commands::{CameraCommand, Command},
    theme,
    theme::ui_px,
    Form,
};

impl Tab {
    /// Compact 3-column live pose summary (monospace numbers).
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
                    .child(div().text_size(ui_px(10.)).text_color(p.dim).child(label))
                    .child(
                        div()
                            .font_family(theme::mono_font())
                            .text_size(ui_px(12.))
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

    pub(super) fn control_section(&mut self, ui: &mut Form) {
        match &self.data {
            Some(Data::Telemetry(_)) => {
                if let Source::Simulation(sim) = &mut self.source {
                    sim.hardware_panel(ui, self.id);
                } else if let Source::Usb(live) = &self.source {
                    live.inspector(ui);
                }
            }
            Some(Data::Camera(camera)) => {
                if let Source::Camera(view) = &mut self.source {
                    ui.row(|ui| {
                        ui.command_button(
                            true,
                            false,
                            view.follow_label(),
                            Command::Camera(self.id, CameraCommand::FollowPhone),
                        );
                        if camera.frame.is_some() {
                            view.controls(ui);
                        }
                    });
                    ui.collapsing("Camera details", |ui| view.inspector(ui, camera));
                }
            }
            None => {}
        }
    }

    pub(super) fn display_section(&mut self, ui: &mut Form) {
        match &self.data {
            Some(Data::Telemetry(data)) => {
                let default_view = self.default_view();
                let layout = data.layout;
                let simulation = matches!(self.source, Source::Simulation(_));
                ui.panel(|ui| {
                    self.replay.display_inspector_rows(ui, default_view);
                    if simulation {
                        if let Some(layout) = layout {
                            theme::inspector_row(ui, "Field", layout.label(), false);
                        }
                    } else {
                        self.replay.field_picker(ui, self.geometry.game, layout);
                    }
                    if data.simulator
                        && self.replay.field_layout(layout) != crate::scene::FieldLayout::Empty
                    {
                        ui.toggle(&mut self.replay.scoring, "Scoring");
                    }
                });
            }
            Some(Data::Camera(camera)) => {
                if let Source::Camera(view) = &mut self.source {
                    ui.panel(|ui| self.replay.field_picker(ui, self.geometry.game, None));
                    view.controls(ui);
                    view.inspector(ui, camera);
                }
            }
            None => {
                ui.panel(|ui| ui.weak("No active telemetry view."));
            }
        }
    }

    pub(super) fn telemetry_section(&mut self, ui: &mut Form) {
        if let Some(Data::Telemetry(data)) = &self.data {
            if let (Some(session), Some(_)) = (&data.session, &data.report) {
                self.replay.telemetry_inspector(ui, session);
                if let Some(robot) = self.geometry.robot() {
                    robot.motion_inspector(
                        ui,
                        ozton_scene::replay::Frame::at(session, self.replay.t)
                            .with_policy(self.replay.policy),
                    );
                }
                return;
            }
        }
        ui.panel(|ui| ui.weak("Start a simulation or open a recording to inspect telemetry."));
    }

    pub(super) fn logs_section(&mut self, ui: &mut Form) {
        if let Source::Replay {
            run,
            index,
            loader: None,
        } = &self.source
        {
            if let Some(streams) = run.stream_timing.get(*index) {
                ui.card_section("Stream timing", false, |ui| {
                    self.replay.recording_timing(ui, streams);
                });
            }
        }
        if let Some(Data::Telemetry(data)) = &self.data {
            if let (Some(session), Some(report)) = (&data.session, &data.report) {
                self.replay.initialize_channels(session);
                self.replay.logs_and_graphs_inspector(ui, session, report);
                if self.replay.show_plots {
                    self.replay.plots(ui, session);
                }
                return;
            }
        }
        ui.panel(|ui| ui.weak("No active telemetry session."));
    }
}
