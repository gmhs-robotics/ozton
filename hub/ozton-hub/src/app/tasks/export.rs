use std::path::PathBuf;

use super::{blender::Export, Job};
use crate::{workspaces::field::Source, App};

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
        let export = match Export::snapshot(tab, self.prefs.world) {
            Ok(export) => export,
            Err(error) => return self.fail(error),
        };
        let suggested = match &tab.source {
            Source::Replay { run, .. } => run.path.with_extension("blend"),
            _ => PathBuf::from("recording.blend"),
        };
        let Some(mut path) = rfd::FileDialog::new()
            .set_title("Save Blender scene and render MP4")
            .set_file_name(suggested.file_name().unwrap_or_default().to_string_lossy())
            .add_filter("Blender Scene", &["blend"])
            .save_file()
        else {
            return;
        };
        if path.extension().is_none() {
            path.set_extension("blend");
        }
        self.recordings.start(Job::Blender(Box::new(export), path));
    }
}
