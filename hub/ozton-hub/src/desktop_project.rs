//! Project selection, metadata, and persisted desktop preferences.
use std::{
    fs,
    path::{Path, PathBuf},
};

use serde::{Deserialize, Serialize};

use crate::{desktop_tasks::Runs, project, theme, App, Page};

#[derive(Default, Serialize, Deserialize)]
#[serde(default)]
pub(crate) struct Preferences {
    pub(crate) recent: Vec<PathBuf>,
    pub(crate) light: bool,
    pub(crate) last_project: Option<PathBuf>,
    pub(crate) accent: theme::Accent,
    pub(crate) scale: Option<f32>,
}

impl Preferences {
    pub(crate) fn ui_scale(&self) -> f32 {
        self.scale
            .filter(|v| v.is_finite())
            .unwrap_or(1.25)
            .clamp(0.8, 2.0)
    }
}

pub(crate) fn prefs_path() -> PathBuf {
    std::env::var_os("XDG_CONFIG_HOME")
        .map(PathBuf::from)
        .or_else(|| std::env::var_os("HOME").map(|p| PathBuf::from(p).join(".config")))
        .or_else(|| std::env::var_os("APPDATA").map(PathBuf::from))
        .unwrap_or_else(|| PathBuf::from("."))
        .join("ozton-hub/settings.json")
}

pub(crate) fn write_json(path: &Path, value: &impl Serialize) -> Result<(), String> {
    let mut temp = tempfile::NamedTempFile::new_in(path.parent().unwrap_or(Path::new(".")))
        .map_err(|e| e.to_string())?;
    serde_json::to_writer_pretty(temp.as_file_mut(), value).map_err(|e| e.to_string())?;
    temp.as_file().sync_all().map_err(|e| e.to_string())?;
    temp.persist(path).map_err(|e| e.to_string())?;
    Ok(())
}

impl App {
    pub(crate) fn new() -> Self {
        let prefs = fs::File::open(prefs_path())
            .ok()
            .and_then(|file| serde_json::from_reader(file).ok())
            .unwrap_or_default();
        let mut app = Self {
            prefs,
            #[cfg(unix)]
            ipc: ozton_cli::instance::HubServer::start(),
            ..Self::default()
        };
        if let Some(path) = app.prefs.last_project.clone() {
            if path.exists()
                || path
                    .parent()
                    .is_some_and(|dir| dir.join("Cargo.toml").is_file())
            {
                app.open_project(path);
            }
        }
        app
    }

    pub(crate) fn persist_preferences(&mut self) {
        let path = prefs_path();
        if let Some(parent) = path.parent() {
            if let Err(error) = fs::create_dir_all(parent) {
                self.fail(error);
                return;
            }
        }
        if let Err(error) = write_json(&path, &self.prefs) {
            self.fail(error);
        }
    }

    pub(crate) fn open_project(&mut self, path: PathBuf) {
        if self.description.has_changes() {
            self.fail("Save or reload the robot description before switching projects");
            return;
        }
        if self.busy() || self.field.usb_active() {
            self.fail("Wait for active tasks to finish before switching projects");
            return;
        }
        let path = project::manifest_for(&path);
        if self.dirty {
            self.pending_project = Some(path);
            return;
        }
        self.load_project(path);
    }

    pub(crate) fn load_project(&mut self, path: PathBuf) {
        match project::load(&path) {
            Ok(project) => {
                self.project = Some(project);
                self.deployment.set_root(path.parent());
                self.dirty = false;
                self.recordings = Runs::default();
                self.field.reset_project();
                self.tuning = Default::default();
                self.editor = Default::default();
                self.sim_config = Default::default();
                self.description
                    .open(path.parent().unwrap_or(Path::new(".")));
                self.preview_geometry = Default::default();
                self.prefs.recent.retain(|recent| recent != &path);
                self.prefs.recent.insert(0, path.clone());
                self.prefs.recent.truncate(12);
                self.prefs.last_project = Some(path.clone());
                self.manifest = Some(path);
                self.refresh_runs();
                self.persist_preferences();
                self.page = Page::Robot;
                self.succeed("Project opened");
            }
            Err(error) => self.fail(error),
        }
    }

    pub(crate) fn close_project(&mut self) {
        if self.description.has_changes() || self.dirty {
            self.fail("Save or discard edits before closing the project");
            return;
        }
        if self.busy() || self.field.usb_active() {
            self.fail("Wait for active tasks to finish before closing the project");
            return;
        }
        self.project = None;
        self.manifest = None;
        self.dirty = false;
        self.deployment.set_root(None);
        self.recordings = Runs::default();
        self.runs.clear();
        self.field.reset_project();
        self.tuning = Default::default();
        self.editor = Default::default();
        self.sim_config = Default::default();
        self.description = Default::default();
        self.preview_geometry = Default::default();
        self.prefs.last_project = None;
        self.persist_preferences();
        self.page = Page::Robot;
    }

    pub(crate) fn save(&mut self) -> bool {
        let (Some(project), Some(path)) = (&self.project, &self.manifest) else {
            return true;
        };
        match project
            .validate()
            .and_then(|_| project::metadata_value(project, path))
            .and_then(|value| write_json(path, &value))
        {
            Ok(()) => {
                self.dirty = false;
                self.succeed("Project saved");
                true
            }
            Err(error) => {
                self.fail(error);
                false
            }
        }
    }

    pub(crate) fn root(&self) -> Option<&Path> {
        self.manifest.as_deref()?.parent()
    }
}
