use super::super::{Data, Source, Tab};
use crate::{theme, Form};

impl Tab {
    /// Plate 02 structured top summary in the Inspector: ROBOT POSE (X, Y, Heading) + DISPLAY.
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
            theme::inspector_eyebrow(ui, "ROBOT POSE");
            match pose {
                Some((x, y, h)) => {
                    theme::inspector_row(ui, "X", &format!("{:.1} in", x * 39.3701), true);
                    theme::inspector_row(ui, "Y", &format!("{:.1} in", y * 39.3701), true);
                    theme::inspector_row(ui, "Heading", &format!("{:.1}°", h.to_degrees()), true);
                }
                None => {
                    theme::inspector_row(ui, "X", "—", false);
                    theme::inspector_row(ui, "Y", "—", false);
                    theme::inspector_row(ui, "Heading", "—", false);
                }
            }

            theme::inspector_eyebrow(ui, "DISPLAY");
            self.replay
                .display_inspector_rows(ui, self.default_view(), data.layout);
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
                        self.replay.recording_timing(ui, streams);
                    }
                }
                if let (Some(session), Some(report)) = (&data.session, &data.report) {
                    let interactive = matches!(&self.source, Source::Simulation(_))
                        && data.streaming
                        && self.replay.follow_live;
                    if let Some((x, y)) = self.replay.brain_screen.panel(ui, interactive) {
                        if let Source::Simulation(sim) = &self.source {
                            sim.touch(x, y);
                        }
                    }
                    self.replay.inspector(ui, session, report);
                } else if let Source::Usb(live) = &self.source {
                    live.inspector(ui);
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
