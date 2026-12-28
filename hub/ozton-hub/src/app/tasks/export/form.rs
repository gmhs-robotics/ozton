use super::{Dialog, ExportCommand};
use crate::{app::tasks::blender::settings::View, shell::commands::Command, ui::Button, Form};

impl Dialog {
    pub(super) fn form(&mut self, ui: &mut Form) {
        let settings = &mut self.blend.settings;
        ui.heading("Export to Blender");
        ui.weak(&self.title);
        ui.segmented(|ui| {
            ui.seg(&mut self.page, 0, "Cameras");
            ui.seg(&mut self.page, 1, "Render");
            ui.seg(&mut self.page, 2, "Recording");
        });
        ui.separator();
        if self.page == 2 {
            ui.strong("Recording");
            let duration = settings.duration;
            let sessions = settings.sessions;
            ui.weak(if sessions > 1 {
                format!("{duration:.3} s across {sessions} sessions")
            } else {
                format!("{duration:.3} s")
            });
            ui.segmented(|ui| {
                ui.seg(&mut settings.trimmed, false, "Full recording");
                ui.seg(&mut settings.trimmed, true, "Custom range");
            });
            if settings.trimmed {
                ui.row(|ui| {
                    ui.label("Start (s)");
                    ui.text(&mut settings.start, "Start in seconds");
                    ui.label("End (s)");
                    ui.text(&mut settings.end, "End in seconds");
                });
            }
            ui.separator();
            ui.strong("Blender executable");
            ui.row(|ui| {
                ui.weak(settings.blender.display());
                ui.command_button(
                    true,
                    false,
                    "Browse…",
                    Command::ExportDialog(ExportCommand::Browse),
                );
            });
        } else if self.page == 0 {
            ui.strong("Camera direction");
            ui.segmented(|ui| {
                ui.seg(&mut settings.view, View::Director, "Auto cuts");
                ui.seg(&mut settings.view, View::Follow, "Follow");
                ui.seg(&mut settings.view, View::Scoring, "Scoring");
            });
            ui.segmented(|ui| {
                ui.seg(&mut settings.view, View::Overview, "Whole field");
                ui.seg(&mut settings.view, View::Top, "Top down");
                ui.seg(&mut settings.view, View::Viewport, "Current view");
            });
            ui.weak(match settings.view {
                View::Director => "Cut between the whole field, robot and scoring plays.",
                View::Scoring => "Frame the robot and nearby moving pieces around score changes.",
                View::Follow => "Follow the robot with smooth camera motion.",
                View::Overview => "Fit the entire field in a three-quarter view.",
                View::Top => "Look straight down with an orthographic camera.",
                View::Viewport => "Use the angle and projection in the active viewport.",
            });
            ui.strong("Tracking shot");
            ui.segmented(|ui| {
                ui.seg(&mut settings.framing, 0, "Tight");
                ui.seg(&mut settings.framing, 1, "Medium");
                ui.seg(&mut settings.framing, 2, "Wide");
            });
            ui.toggle(&mut settings.focus, "Depth of field on tracking shots");
            ui.weak("All five cameras remain editable in the .blend file.");
        } else {
            ui.strong("Engine and samples");
            ui.segmented(|ui| {
                ui.seg(&mut settings.cycles, true, "Cycles");
                ui.seg(&mut settings.cycles, false, "EEVEE");
            });
            ui.segmented(|ui| {
                for n in [64, 192, 512] {
                    ui.seg(&mut settings.samples, n, format!("{n} samples"));
                }
            });
            ui.strong("Lighting and exposure");
            ui.segmented(|ui| {
                for (i, label) in ["Studio", "Arena", "Dusk"].into_iter().enumerate() {
                    ui.seg(&mut settings.lighting, i, label);
                }
            });
            ui.segmented(|ui| {
                for value in [-1, 0, 1] {
                    ui.seg(&mut settings.exposure, value, format!("{value:+} EV"));
                }
            });
            ui.toggle(&mut settings.motion_blur, "Motion blur");
            ui.strong("Animation output");
            ui.segmented(|ui| {
                for (i, label) in ["PNG 16-bit", "EXR half", "MP4"].into_iter().enumerate() {
                    ui.seg(&mut settings.output, i, label);
                }
            });
        }
        ui.separator();
        ui.segmented(|ui| {
            ui.seg(&mut settings.size, 0, "1080p");
            ui.seg(&mut settings.size, 1, "4K");
            ui.seg(&mut settings.size, 2, "Vertical");
        });
        ui.segmented(|ui| {
            for fps in [24, 30, 60] {
                ui.seg(&mut settings.fps, fps, format!("{fps} fps"));
            }
        });
        let range = settings.range();
        if let Some(error) = range
            .as_ref()
            .err()
            .map(ToString::to_string)
            .or_else(|| self.error.clone())
        {
            ui.label(error);
        }
        ui.dialog_actions(|ui| {
            ui.command_button(
                true,
                false,
                "Cancel",
                Command::ExportDialog(ExportCommand::Cancel),
            );
            ui.command_button_kind(
                range.is_ok(),
                Button::Primary,
                "Save .blend…",
                Command::ExportDialog(ExportCommand::Save),
            );
        });
    }
}
