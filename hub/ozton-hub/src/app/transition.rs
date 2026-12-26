//! One path for leaving a project via a menu, a shortcut or the window manager.
use std::path::PathBuf;

use crate::{workspaces::field::Source, App, Form};

#[derive(Clone)]
pub(crate) enum Transition {
    Open(PathBuf),
    Close,
    Quit,
    ReloadRobot,
    ReloadProfiles,
}

impl App {
    pub(crate) fn recordings_active(&self) -> bool {
        self.field.tabs.iter().any(|tab| {
            tab.source.streaming()
                || matches!(&tab.source, Source::Simulation(sim) if sim.finishing())
        })
    }

    pub(crate) fn request(&mut self, target: Transition) {
        if self.busy() || self.sim_config.importing() {
            self.fail("Wait for active tasks to finish first");
            return;
        }
        let confirm = match target {
            Transition::ReloadRobot => self.robot_has_unsaved_changes(),
            Transition::ReloadProfiles => self.behaviors.dirty(),
            _ => self.has_changes() || self.recordings_active(),
        };
        if confirm {
            self.transition = Some(target);
        } else {
            self.complete(target);
        }
    }

    fn complete(&mut self, target: Transition) {
        self.transition = None;
        match target {
            Transition::Open(path) => self.load_project(path),
            Transition::Close => self.unload_project(),
            Transition::Quit => self.exit = true,
            Transition::ReloadProfiles => self.behaviors.load(),
            Transition::ReloadRobot => self.reload_robot_changes(),
        }
    }

    pub(crate) fn save_changes(&mut self) -> bool {
        if self.busy() || self.sim_config.importing() || self.description.editing_device() {
            self.fail("Finish the active task or device edit before saving");
            return false;
        }
        if self.robot_has_unsaved_changes() {
            self.save_robot_changes();
            if self.robot_has_unsaved_changes() {
                return false;
            }
        }
        if self.behaviors.dirty() {
            if let Err(error) = self.behaviors.save() {
                self.fail(error);
                return false;
            }
            self.succeed("Project saved");
        }
        !self.has_changes()
    }

    pub(crate) fn transition_dialog(&mut self, target: Transition, ui: &mut Form) {
        if matches!(target, Transition::ReloadProfiles | Transition::ReloadRobot) {
            ui.heading("Discard unsaved edits?");
            ui.label(if matches!(target, Transition::ReloadRobot) {
                "Reload robot settings and model changes from disk."
            } else {
                "Reload behavior profiles from disk."
            });
            ui.dialog_actions(|ui| {
                if ui.button("Cancel") {
                    self.transition = None;
                }
                if ui.destructive("Discard and reload") {
                    self.complete(target);
                }
            });
        } else if self.recordings_active() {
            ui.heading("Stop active sessions?");
            ui.label("Hub will finish saving each recording before continuing.");
            ui.dialog_actions(|ui| {
                if ui.button("Cancel") {
                    self.transition = None;
                }
                if ui.enabled_action(
                    !self.draining,
                    if self.draining {
                        "Saving recordings…"
                    } else {
                        "Stop and save"
                    },
                ) {
                    self.draining = true;
                    let ids = self
                        .field
                        .tabs
                        .iter()
                        .filter(|tab| tab.source.streaming())
                        .map(|tab| tab.id)
                        .collect::<Vec<_>>();
                    for id in ids {
                        self.field.close(id);
                    }
                }
            });
        } else if self.has_changes() {
            ui.heading("Save project changes?");
            ui.label("Unsaved robot settings and behavior edits will be lost if you discard them.");
            ui.dialog_actions(|ui| {
                if ui.button("Cancel") {
                    self.transition = None;
                }
                if ui.destructive("Discard") {
                    self.complete(target);
                } else if ui.primary("Save changes") {
                    self.transition = None;
                    if self.save_changes() {
                        self.complete(target);
                    }
                }
            });
        } else {
            self.complete(target);
        }
    }

    pub(crate) fn finish_transition(&mut self) -> bool {
        if self.draining && !self.recordings_active() {
            self.draining = false;
            if self.transition.is_some() && !self.has_changes() {
                if let Some(target) = self.transition.take() {
                    self.complete(target);
                }
            }
        }
        self.draining || self.transition.is_some() || self.exit
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::Project;

    #[test]
    fn failed_save_preserves_the_draft_until_retry_and_reload_discards_only_on_success() {
        let root = tempfile::tempdir().unwrap();
        let path = root.path().join("ozton.json");
        let mut app = App {
            manifest: Some(path.clone()),
            project: Some(Project::new("Test robot".into())),
            dirty: true,
            ..App::default()
        };
        app.request_close();
        assert!(app.transition.is_some() && !app.exit);
        app.transition = None;
        std::fs::create_dir(&path).unwrap();
        assert!(!app.save_changes());
        app.reload_robot_changes();
        assert!(app.has_changes() && !app.exit);
        std::fs::remove_dir(&path).unwrap();
        assert!(app.save_changes());
        app.project.as_mut().unwrap().name = "Draft".into();
        app.dirty = true;
        app.request(Transition::ReloadRobot);
        assert!(app.transition.is_some());
        app.complete(Transition::ReloadRobot);
        assert_eq!(app.project.as_ref().unwrap().name, "Test robot");
        app.request_close();
        assert!(app.exit);
    }
}
