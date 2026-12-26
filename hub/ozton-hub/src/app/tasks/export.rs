use std::path::PathBuf;

use super::{
    blender::{settings::View, Export},
    Job,
};
use crate::{App, Form};

pub(crate) struct Dialog {
    title: String,
    blend: Export,
    error: Option<String>,
}

impl Dialog {
    fn form(&mut self, ui: &mut Form) -> Action {
        let settings = &mut self.blend.settings;
        ui.heading("Export");
        ui.weak(&self.title);
        ui.row(|ui| {
            ui.strong("Format");
            ui.label("Blender Scene (.blend)");
        });
        ui.separator();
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
        ui.strong("Camera");
        ui.segmented(|ui| {
            ui.seg(&mut settings.view, View::Overview, "Overview");
            ui.seg(&mut settings.view, View::Top, "Top down");
            ui.seg(&mut settings.view, View::Viewport, "Current view");
        });
        ui.toggle(&mut settings.follow, "Follow robot");

        ui.separator();
        ui.strong("Render");
        ui.segmented(|ui| {
            ui.seg(&mut settings.cycles, true, "Cycles");
            ui.seg(&mut settings.cycles, false, "EEVEE");
        });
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
        ui.separator();
        ui.strong("Blender executable");
        ui.row(|ui| {
            ui.weak(settings.blender.display());
            if ui.button("Browse…") {
                if let Some(path) = rfd::FileDialog::new()
                    .set_title("Choose Blender 4.5 or later")
                    .pick_file()
                {
                    settings.blender = path;
                }
            }
        });

        let range = settings.range();
        if let Some(error) = range.as_ref().err().or(self.error.as_ref()) {
            ui.label(error);
        }
        ui.dialog_actions(|ui| {
            if ui.button("Cancel") {
                Action::Close
            } else if ui.enabled(range.is_ok(), |ui| ui.primary("Save .blend…")) {
                Action::Save
            } else {
                Action::Keep
            }
        })
    }
}

enum Action {
    Keep,
    Close,
    Save,
}

impl App {
    pub(crate) fn open_export(&mut self, id: u64) {
        if self.recordings.busy() {
            return self.fail("Wait for the current recording task to finish");
        }
        let Some(tab) = self.field.tabs.iter().find(|tab| tab.id == id) else {
            return;
        };
        if tab.is_loading() {
            return self.fail("Wait for the recording to finish loading");
        }
        match Export::snapshot(tab) {
            Ok(blend) => {
                self.export = Some(Dialog {
                    title: tab.title(),
                    blend,
                    error: None,
                })
            }
            Err(error) => self.fail(error),
        }
    }

    pub(crate) fn export_dialog(&mut self, ui: &mut Form) {
        let Some(mut dialog) = self.export.take() else {
            return;
        };
        match dialog.form(ui) {
            Action::Close => {}
            Action::Keep => self.export = Some(dialog),
            Action::Save => match destination() {
                Ok(Some(path)) => self
                    .recordings
                    .start(Job::Blender(Box::new(dialog.blend), path)),
                Ok(None) => self.export = Some(dialog),
                Err(error) => {
                    dialog.error = Some(error);
                    self.export = Some(dialog);
                }
            },
        }
    }
}

fn destination() -> Result<Option<PathBuf>, String> {
    let Some(mut path) = rfd::FileDialog::new()
        .set_title("Save Blender Scene")
        .set_file_name("recording.blend")
        .add_filter("Blender Scene", &["blend"])
        .save_file()
    else {
        return Ok(None);
    };
    if path.extension().is_none() {
        path.set_extension("blend");
    }
    if !path
        .extension()
        .is_some_and(|ext| ext.eq_ignore_ascii_case("blend"))
    {
        return Err("Choose a filename ending in .blend".into());
    }
    if path.exists() {
        return Err("Choose a new filename to keep the existing file".into());
    }
    Ok(Some(path))
}
