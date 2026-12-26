//! Project selection, metadata, and changes of project ownership.
use std::path::{Path, PathBuf};

use crate::{desktop_tasks::Runs, project, write_json, App, Page, Preferences};

impl App {
    pub(crate) fn new() -> Self {
        let mut app = Self {
            prefs: Preferences::load(),
            ipc: ozton_workspace::instance::HubServer::start(),
            ..Self::default()
        };
        app.apply_viewport_prefs();
        if app.prefs.reopen_last_project() {
            if let Some(path) = app.prefs.last_project.clone() {
                if path.exists()
                    || path
                        .parent()
                        .is_some_and(|dir| dir.join("Cargo.toml").is_file())
                {
                    app.open_project(path);
                }
            }
        }
        app
    }

    pub(crate) fn apply_viewport_prefs(&mut self) {
        let ortho = self.prefs.default_orthographic();
        let effects = crate::render3d::Effects {
            high_quality: self.prefs.render_high_quality(),
            detail: self.prefs.render_detail(),
            reflections: self.prefs.render_reflections(),
            shadows: self.prefs.render_shadows(),
            full_cad: self.prefs.render_full_cad(),
        };
        let stats = self.prefs.show_render_stats();
        self.preview_field = self.prefs.show_preview_field();
        self.preview.apply_render_prefs(ortho, effects, stats);
        // Field playback normally starts with the lightweight renderer. Carry
        // explicit rendering choices into new sessions without raising that cost.
        self.field.effects = crate::render3d::Effects {
            high_quality: effects.high_quality,
            detail: self.prefs.render_detail.unwrap_or(effects.high_quality),
            reflections: self
                .prefs
                .render_reflections
                .unwrap_or(effects.high_quality),
            shadows: self.prefs.render_shadows.unwrap_or(effects.high_quality),
            full_cad: effects.full_cad,
        };
        for tab in &mut self.field.tabs {
            tab.replay.apply_render_prefs(ortho, effects, stats);
        }
    }

    fn reset_project_views(&mut self) {
        self.dirty = false;
        self.recordings = Runs::default();
        self.runs.clear();
        self.field.reset_project();
        self.behaviors = Default::default();
        self.editor = Default::default();
        self.sim_config = Default::default();
        self.description = Default::default();
        self.preview_geometry = Default::default();
        self.page = Page::Robot;
    }

    pub(crate) fn open_project(&mut self, path: PathBuf) {
        if self.behaviors.dirty() {
            self.fail("Save or reload behavior profiles before switching projects");
            return;
        }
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
                self.deployment.apply_defaults(
                    self.prefs.default_slot,
                    self.prefs.default_logging_build,
                    self.prefs.default_cold_upload,
                );
                self.reset_project_views();
                self.description
                    .open(path.parent().unwrap_or(Path::new(".")));
                self.prefs.remember(&path);
                self.manifest = Some(path);
                self.refresh_runs();
                self.persist_preferences();
                self.succeed("Project opened");
            }
            Err(error) => self.fail(error),
        }
    }

    pub(crate) fn close_project(&mut self) {
        if self.behaviors.dirty() || self.description.has_changes() || self.dirty {
            self.fail("Save or discard edits before closing the project");
            return;
        }
        if self.busy() || self.field.usb_active() {
            self.fail("Wait for active tasks to finish before closing the project");
            return;
        }
        self.project = None;
        self.manifest = None;
        self.deployment.set_root(None);
        self.reset_project_views();
        self.prefs.last_project = None;
        self.persist_preferences();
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
                self.behaviors.set_game(project.game);
                for sim in self.field.sims() {
                    if sim.game != project.game {
                        sim.force_refresh_routes(path.parent());
                    }
                }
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
