//! The dialog owns the draft until the entire project has been written.
use commands::Command;

use super::*;
use crate::ui::Button;

enum Creation {
    Ready,
    Writing,
    Cloning(ozton_analysis::deploy::CancellationToken),
    Failed(String),
}

pub(crate) struct NewProject {
    name: String,
    drivetrain: bool,
    github: bool,
    state: Creation,
}

impl Default for NewProject {
    fn default() -> Self {
        Self {
            name: "New robot".into(),
            drivetrain: true,
            github: false,
            state: Creation::Ready,
        }
    }
}

impl NewProject {
    pub(crate) fn github() -> Self {
        Self {
            name: String::new(),
            github: true,
            ..Self::default()
        }
    }

    pub(crate) fn cancel_clone(&self) -> bool {
        if let Creation::Cloning(cancel) = &self.state {
            cancel.cancel();
            return true;
        }
        false
    }

    pub(crate) fn writing(&self) -> bool {
        matches!(self.state, Creation::Writing | Creation::Cloning(_))
    }

    pub(crate) fn dialog(&mut self, ui: &mut Form) {
        if let Creation::Cloning(cancel) = &self.state {
            ui.heading("Cloning from GitHub…");
            ui.weak("Preparing your robot checkout…");
            ui.dialog_actions(|ui| {
                ui.command_button(
                    !cancel.is_cancelled(),
                    false,
                    "Cancel",
                    Command::CancelNewProject,
                )
            });
            return;
        }
        if self.writing() {
            ui.heading("Creating project…");
            ui.weak("Preparing robot files and dependencies.");
            return;
        }
        if self.github {
            ui.heading("Clone from GitHub");
            ui.text(&mut self.name, "owner/repository or GitHub URL");
            ui.weak("Creates a checkout under ~/Ozton. Private repositories use your Git credentials. Only build or simulate code you trust.");
        } else {
            ui.heading("Create robot project");
            ui.text(&mut self.name, "Robot name");
            ui.toggle(&mut self.drivetrain, "Include the 28002A drivetrain");
            ui.weak(if self.drivetrain {
            "Choose an empty folder. Drive the six-motor robot in Practice or run its autonomous routine."
        } else {
            "Choose an empty folder for a blank robot or select an existing Rust project."
        });
        }
        if let Creation::Failed(error) = &self.state {
            ui.colored_label(ui.p.red, error);
        }
        ui.dialog_actions(|ui| {
            ui.command_button(true, false, "Cancel", Command::CancelNewProject);
            ui.command_button_kind(
                !self.name.trim().is_empty(),
                Button::Primary,
                if self.github {
                    "Clone and open"
                } else {
                    "Choose folder…"
                },
                Command::ChooseNewProjectFolder,
            );
        });
    }

    pub(super) fn needs_folder(&self) -> bool {
        !self.github && !self.writing() && !self.name.trim().is_empty()
    }

    pub(crate) fn choose_folder(&mut self, cx: &mut Context<Hub>) {
        if self.writing() || self.name.trim().is_empty() {
            return;
        }
        if self.github {
            self.clone_repository(cx);
            return;
        }
        if let Some(root) = rfd::FileDialog::new().pick_folder() {
            self.create(root, cx);
        }
    }

    fn clone_repository(&mut self, cx: &mut Context<Hub>) {
        let cancel = ozton_analysis::deploy::CancellationToken::new();
        self.state = Creation::Cloning(cancel.clone());
        let name = self.name.clone();
        let task = cx.background_executor().spawn(async move {
            ozton_workspace::project::github::clone_repository(&name, &cancel)
        });
        cx.spawn(async move |hub, cx| {
            let result = task.await;
            let _ = hub.update(cx, |hub, cx| {
                let model = &mut hub.model;
                match result {
                    Ok(import) => {
                        model.creation = None;
                        model.open_project(import.root);
                        if !import.notes.is_empty() {
                            model.notify(import.notes.join(" "));
                        }
                    }
                    Err(error) => {
                        if let Some(form) = &mut model.creation {
                            form.state = Creation::Failed(error.to_string());
                        }
                    }
                }
                cx.notify();
            });
        })
        .detach();
    }

    pub(super) fn create(&mut self, root: PathBuf, cx: &mut Context<Hub>) {
        self.state = Creation::Writing;
        let name = self.name.trim().to_owned();
        let drivetrain = self.drivetrain;
        let task = cx.background_executor().spawn(async move {
            ozton_workspace::create_project(&root, name, drivetrain).map(|_| root)
        });
        cx.spawn(async move |hub, cx| {
            let result = task.await;
            let _ = hub.update(cx, |hub, cx| {
                let model = &mut hub.model;
                match result {
                    Ok(root) => {
                        model.creation = None;
                        model.open_project(root);
                    }
                    Err(error) => {
                        if let Some(form) = &mut model.creation {
                            form.state = Creation::Failed(error.to_string());
                        }
                    }
                }
                cx.notify();
            });
        })
        .detach();
    }
}
