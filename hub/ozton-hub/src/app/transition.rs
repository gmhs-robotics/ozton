//! One path for leaving a project via a menu, a shortcut or the window manager.
use std::path::PathBuf;

use crate::{shell::commands::Command, ui::Button, workspaces::field::Source, App, Form};

#[derive(Clone)]
pub(crate) enum Transition {
    Open(PathBuf),
    Close,
    Quit,
    ReloadRobot,
    ReloadProfiles,
}

#[derive(Clone, Copy)]
pub(crate) enum TransitionCommand {
    Cancel,
    Drain,
    Discard,
    Save,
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
        let reload = matches!(target, Transition::ReloadProfiles | Transition::ReloadRobot);
        let stop = !reload && self.recordings_active();
        if reload {
            ui.heading("Discard unsaved edits?");
            ui.label(if matches!(target, Transition::ReloadRobot) {
                "Reload robot settings and model changes from disk."
            } else {
                "Reload behavior profiles from disk."
            });
        } else if stop {
            ui.heading("Stop active sessions?");
            ui.label("Hub will finish saving each recording before continuing.");
        } else if self.has_changes() {
            ui.heading("Save project changes?");
            ui.label("Unsaved robot settings and behavior edits will be lost if you discard them.");
        } else {
            self.complete(target);
            return;
        }

        ui.dialog_actions(|ui| {
            ui.command_button(
                true,
                false,
                "Cancel",
                Command::Transition(TransitionCommand::Cancel),
            );
            if stop {
                ui.command_button(
                    !self.draining,
                    false,
                    if self.draining {
                        "Saving recordings…"
                    } else {
                        "Stop and save"
                    },
                    Command::Transition(TransitionCommand::Drain),
                );
            } else {
                ui.command_button_kind(
                    true,
                    Button::Destructive,
                    if reload {
                        "Discard and reload"
                    } else {
                        "Discard"
                    },
                    Command::Transition(TransitionCommand::Discard),
                );
                if !reload {
                    ui.command_button_kind(
                        true,
                        Button::Primary,
                        "Save changes",
                        Command::Transition(TransitionCommand::Save),
                    );
                }
            }
        });
    }

    pub(crate) fn dispatch_transition(&mut self, command: TransitionCommand) {
        let Some(target) = self.transition.clone() else {
            return;
        };
        let reload = matches!(target, Transition::ReloadProfiles | Transition::ReloadRobot);
        let active = self.recordings_active();
        match command {
            TransitionCommand::Cancel => self.transition = None,
            TransitionCommand::Drain if !reload && active && !self.draining => {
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
            TransitionCommand::Discard if reload || !active => self.complete(target),
            TransitionCommand::Save if !reload && !active => {
                self.transition = None;
                if self.save_changes() {
                    self.complete(target);
                }
            }
            _ => {}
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
