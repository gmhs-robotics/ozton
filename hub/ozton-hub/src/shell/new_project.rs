//! The dialog owns the draft until the entire project has been written.
use commands::Command;

use super::*;
use crate::{project, ui::Button};

enum Creation {
    Ready,
    Writing,
    Failed(String),
}

pub(crate) struct NewProject {
    name: String,
    drivetrain: bool,
    state: Creation,
}

impl Default for NewProject {
    fn default() -> Self {
        Self {
            name: "New robot".into(),
            drivetrain: true,
            state: Creation::Ready,
        }
    }
}

impl NewProject {
    pub(crate) fn writing(&self) -> bool {
        matches!(self.state, Creation::Writing)
    }

    pub(crate) fn dialog(&mut self, ui: &mut Form) {
        if self.writing() {
            ui.heading("Creating project…");
            ui.weak("Preparing robot files and dependencies.");
            return;
        }
        ui.heading("Create robot project");
        ui.text(&mut self.name, "Robot name");
        ui.toggle(&mut self.drivetrain, "Include the 28002A drivetrain");
        ui.weak(if self.drivetrain {
            "Choose an empty folder. Drive the six-motor robot in Practice or run its autonomous routine."
        } else {
            "Choose an empty folder for a blank robot or select an existing Rust project."
        });
        if let Creation::Failed(error) = &self.state {
            ui.colored_label(ui.p.red, error);
        }
        ui.dialog_actions(|ui| {
            ui.command_button(true, false, "Cancel", Command::CancelNewProject);
            ui.command_button_kind(
                !self.name.trim().is_empty(),
                Button::Primary,
                "Choose folder…",
                Command::ChooseNewProjectFolder,
            );
        });
    }

    pub(crate) fn choose_folder(&mut self, cx: &mut Context<Hub>) {
        if self.writing() || self.name.trim().is_empty() {
            return;
        }
        if let Some(root) = rfd::FileDialog::new().pick_folder() {
            self.create(root, cx);
        }
    }

    fn create(&mut self, root: PathBuf, cx: &mut Context<Hub>) {
        self.state = Creation::Writing;
        let name = self.name.trim().to_owned();
        let init = if self.drivetrain {
            project::init_drivetrain
        } else {
            project::init
        };
        let task = cx
            .background_executor()
            .spawn(async move { init(&root, name).map(|_| root) });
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
