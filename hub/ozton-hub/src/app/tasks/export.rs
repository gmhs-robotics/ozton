mod form;
use std::path::PathBuf;

use super::{blender::Export, Job};
use crate::{App, Form};

pub(crate) struct Dialog {
    title: String,
    page: usize,
    blend: Export,
    error: Option<String>,
}

#[derive(Clone, Copy)]
pub(crate) enum ExportCommand {
    Browse,
    Cancel,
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
            Ok(mut blend) => {
                blend.settings.lighting = match self.prefs.world {
                    crate::render3d::World::Flat => crate::render3d::World::Studio,
                    world => world,
                };
                self.export = Some(Dialog {
                    title: tab.title(),
                    page: 0,
                    blend,
                    error: None,
                })
            }
            Err(error) => self.fail(error),
        }
    }

    pub(crate) fn export_dialog(&mut self, ui: &mut Form) {
        if let Some(dialog) = self.export.as_mut() {
            dialog.form(ui);
        }
    }

    pub(crate) fn dispatch_export(&mut self, action: ExportCommand) {
        let Some(dialog) = self.export.as_mut() else {
            return;
        };
        match action {
            ExportCommand::Browse => {
                if let Some(path) = rfd::FileDialog::new()
                    .set_title("Choose Blender 4.5 or later")
                    .pick_file()
                {
                    dialog.blend.settings.blender = path;
                }
            }
            ExportCommand::Cancel => self.export = None,
            ExportCommand::Save => {
                if self.recordings.busy() {
                    dialog.error = Some("Wait for the current recording task to finish".into());
                    return;
                }
                if dialog.blend.settings.range().is_err() {
                    return;
                }
                match destination() {
                    Ok(Some(path)) => {
                        if let Some(dialog) = self.export.take() {
                            self.recordings
                                .start(Job::Blender(Box::new(dialog.blend), path));
                        }
                    }
                    Ok(None) => {}
                    Err(error) => dialog.error = Some(error.to_string()),
                }
            }
        }
    }
}

fn destination() -> Result<Option<PathBuf>, crate::HubError> {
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
