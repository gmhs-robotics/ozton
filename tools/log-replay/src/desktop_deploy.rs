use std::{
    path::{Path, PathBuf},
    sync::mpsc,
};

use ozton_hub::deploy::{self, Artifact, Firmware};

use crate::App;

mod ui;

enum Message {
    Line(String),
    Done(Result<Box<Artifact>, String>),
}

#[derive(Clone, Copy)]
enum Operation {
    Build,
    Upload,
}

impl Operation {
    fn label(self) -> &'static str {
        match self {
            Self::Build => "Building release firmware",
            Self::Upload => "Uploading staged firmware",
        }
    }

    fn completed(self) -> &'static str {
        match self {
            Self::Build => "Firmware staged",
            Self::Upload => "Firmware uploaded",
        }
    }
}

#[derive(Default)]
pub struct Deployment {
    root: Option<PathBuf>,
    firmware: Option<Firmware>,
    artifacts: Vec<Artifact>,
    selected: Option<String>,
    logging: bool,
    nix: bool,
    slot: u8,
    cold: bool,
    active: Option<(Operation, mpsc::Receiver<Message>)>,
    stage: u8,
    compiled: usize,
    cargo_units: Option<(u32, u32)>,
    status: String,
}

impl Deployment {
    pub fn busy(&self) -> bool {
        self.active.is_some()
    }

    pub(crate) fn selected_paths(&self) -> Option<PathBuf> {
        Some(self.root.as_ref()?.join(".ozton/builds").join(self.selected.as_ref()?).join("paths"))
    }

    pub fn progress(&self) -> Option<&'static str> {
        self.active.as_ref().map(|(job, _)| match job {
            Operation::Build if self.stage >= 2 => "Staging firmware",
            Operation::Build if self.stage == 1 => "Compiling firmware",
            _ => job.label(),
        })
    }

    pub fn fraction(&self) -> Option<f32> {
        match self.active.as_ref()?.0 {
            Operation::Build if self.stage == 1 => self.cargo_units.map(|(done,total)| done as f32 / total as f32),
            _ => None,
        }
    }
    pub fn stage_label(&self) -> String {
        if matches!(self.active.as_ref().map(|(op,_)| op), Some(Operation::Upload)) {
            return "Transferring staged firmware".into();
        }
        match self.stage {
            0 => "Preparing toolchain".into(),
            1 => self.cargo_units.map_or_else(|| format!("Compiling · {} artifacts reported", self.compiled), |(done,total)| format!("Compiling · {done}/{total} units")),
            2 => "Cargo finished · staging".into(),
            _ => "Artifact written".into(),
        }
    }
    pub fn build_blocked(&self) -> Option<&'static str> {
        if self.root.is_none() {
            Some("Open a robot project to build firmware")
        } else if self.firmware.is_none() {
            Some("Firmware settings could not be read. See Build & deploy.")
        } else if self.busy() {
            Some("Wait for the current firmware operation to finish")
        } else {
            None
        }
    }

    pub fn set_root(&mut self, root: Option<&Path>) {
        if self.busy() {
            return;
        }
        let root = root.map(Path::to_path_buf);
        if self.root == root {
            return;
        }
        *self = Self {
            root,
            slot: 1,
            ..Self::default()
        };
        if let Some(root) = &self.root {
            self.nix = root.join("flake.nix").exists();
            match deploy::discover(root) {
                Ok(firmware) => {
                    self.slot = firmware.slot;
                    self.logging = firmware.logging_available;
                    self.firmware = Some(firmware);
                }
                Err(error) => self.status = error,
            }
            self.refresh();
        }
    }

    fn refresh(&mut self) {
        if let Some(root) = &self.root {
            match deploy::artifacts(root) {
                Ok(items) => {
                    self.artifacts = items;
                    if !self
                        .artifacts
                        .iter()
                        .any(|a| Some(&a.id) == self.selected.as_ref())
                    {
                        self.selected = self.artifacts.first().map(|a| a.id.clone());
                    }
                }
                Err(error) => self.status = error,
            }
        }
    }

    fn launch(&mut self, operation: Operation) {
        if self.busy() {
            return;
        }
        let Some(root) = self.root.clone() else {
            return;
        };
        let id = self.selected.clone();
        let (logging, nix, slot, cold) = (self.logging, self.nix, self.slot, self.cold);
        let (tx, rx) = mpsc::channel();
        self.stage = 0;
        self.compiled = 0;
        self.cargo_units = None;
        self.active = Some((operation, rx));
        self.status = operation.label().into();
        std::thread::spawn(move || {
            let source = match operation { Operation::Build => "build", Operation::Upload => "upload" };
            crate::desktop_journal::event("INFO", source, format!("start project={} artifact={id:?} logging={logging} nix={nix} slot={slot} cold={cold}", root.display()));
            let log = |line: &str| {
                crate::desktop_journal::event("INFO", source, line);
                let _ = tx.send(Message::Line(line.to_owned()));
            };
            let result = match operation {
                Operation::Build => deploy::build(&root, logging, nix, log),
                Operation::Upload => match id {
                    Some(id) => deploy::upload(&root, &id, slot, cold, log),
                    None => Err("Select a staged build".into()),
                },
            };
            match &result {
                Ok(a) => crate::desktop_journal::event("INFO", source, format!("completed artifact={}", a.id)),
                Err(e) => crate::desktop_journal::event("ERROR", source, e),
            }
            let _ = tx.send(Message::Done(result.map(Box::new)));
        });
    }

    pub fn poll(&mut self) -> Option<Result<&'static str, String>> {
        let (operation, receiver) = self.active.as_ref()?;
        let operation = *operation;
        let mut outcome = None;
        for _ in 0..1000 {
            match receiver.try_recv() {
                Ok(Message::Line(line)) => {
                    if matches!(operation, Operation::Build) {
                        if let Some(counts) = deploy::cargo_progress(&line) {
                            self.cargo_units = Some(counts);
                            self.stage = self.stage.max(1);
                        }
                        if line.starts_with("Cargo artifact: ") { self.compiled += 1; self.stage = self.stage.max(1); }
                        if line.starts_with("Cargo build finished") { self.stage = self.stage.max(2); }
                        if line.starts_with("Staged ") && line.contains("SHA-256") { self.stage = self.stage.max(3); }
                    }
                }
                Ok(Message::Done(result)) => {
                    outcome = Some(result);
                    break;
                }
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    outcome = Some(Err("Firmware worker stopped".into()));
                    break;
                }
            }
        }
        let outcome = outcome?;
        self.active = None;
        Some(match outcome {
            Ok(artifact) => {
                self.status = operation.completed().into();
                self.refresh();
                self.selected = self
                    .artifacts
                    .iter()
                    .find(|a| a.id == artifact.id)
                    .map(|a| a.id.clone());
                Ok(operation.completed())
            }
            Err(error) => {
                self.status.clone_from(&error);
                Err(error)
            }
        })
    }
}

impl App {
    pub(crate) fn build_blocked(&self) -> Option<&'static str> {
        if self.terminal.busy() {
            Some("Wait for the terminal command to finish")
        } else if self.description.has_changes() {
            Some("Save the robot description in Robot setup before building")
        } else if self.dirty {
            Some("Save project settings in Robot Setup before building")
        } else {
            self.deployment.build_blocked()
        }
    }

    pub(crate) fn upload_tooltip(&self) -> String {
        format!(
            "Immediately upload the selected staged artifact to Brain slot {}. No rebuild or confirmation.",
            self.deployment.slot
        )
    }

    pub(crate) fn upload_blocked(&self) -> Option<&'static str> {
        if self.terminal.busy() {
            Some("Wait for the terminal command to finish")
        } else if self.deployment.busy() {
            Some("Wait for the current firmware operation to finish")
        } else if self.live.active() {
            Some("Disconnect the Live USB capture before uploading")
        } else if self.deployment.root.is_none() {
            Some("Open a robot project before uploading firmware")
        } else if self.deployment.selected.is_none() {
            Some("Build firmware to create a staged artifact first")
        } else {
            None
        }
    }

    pub(crate) fn start_upload(&mut self) {
        if let Some(reason) = self.upload_blocked() {
            self.fail(reason);
            return;
        }
        self.terminal.reveal();
        self.deployment.launch(Operation::Upload);
    }

    pub(crate) fn start_build(&mut self) {
        if let Some(reason) = self.build_blocked() {
            self.fail(reason);
            return;
        }
        self.terminal.reveal();
        self.deployment.launch(Operation::Build);
    }
}
