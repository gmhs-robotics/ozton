use std::{
    path::{Path, PathBuf},
    sync::{
        atomic::{AtomicBool, Ordering},
        mpsc, Arc,
    },
};

use ozton_analysis::deploy::{self, Artifact, Firmware};
use ozton_v5::{UploadEvent, UploadStage};

use crate::App;

pub(crate) mod format;
mod ui;

#[derive(Default, Clone, Copy, PartialEq, Eq)]
pub(crate) enum BuildFilter {
    #[default]
    All,
    Logging,
    Competition,
}

enum Message {
    Line(String),
    Upload(UploadEvent),
    Done(Result<Box<Artifact>, String>),
}

#[derive(Clone, Copy)]
enum Operation {
    Build,
    Upload,
    BuildAndUpload,
    BuildUploadAndRun,
}

impl Operation {
    fn builds(self) -> bool {
        matches!(
            self,
            Self::Build | Self::BuildAndUpload | Self::BuildUploadAndRun
        )
    }

    fn label(self) -> &'static str {
        match self {
            Self::Build => "Building release firmware",
            Self::Upload => "Uploading staged firmware",
            Self::BuildAndUpload => "Building & uploading firmware",
            Self::BuildUploadAndRun => "Building, uploading & running",
        }
    }

    fn completed(self) -> &'static str {
        match self {
            Self::Build => "Firmware staged",
            Self::Upload => "Firmware uploaded",
            Self::BuildAndUpload => "Firmware built & uploaded",
            Self::BuildUploadAndRun => "Firmware running on Brain",
        }
    }
}

#[derive(Default)]
pub struct Deployment {
    pub(crate) root: Option<PathBuf>,
    pub(crate) firmware: Option<Firmware>,
    artifacts: Vec<Artifact>,
    selected: Option<String>,
    pub(crate) logging: bool,
    pub(crate) slot: u8,
    pub(crate) cold: bool,
    active: Option<(Operation, Arc<AtomicBool>, mpsc::Receiver<Message>)>,
    stage: u8,
    compiled: usize,
    cargo_units: Option<(u32, u32)>,
    upload_event: Option<UploadEvent>,
    status: String,
    run_completed: bool,
    confirm_clean: bool,
    confirm_erase_slot: Option<u8>,
    show_hardware_details: bool,
    build_filter: BuildFilter,
    build_search: String,
}

impl Deployment {
    pub fn target_slot(&self) -> u8 {
        if (1..=8).contains(&self.slot) {
            self.slot
        } else {
            1
        }
    }

    pub fn set_slot(&mut self, slot: u8) {
        if (1..=8).contains(&slot) {
            self.slot = slot;
            self.confirm_erase_slot = None;
        }
    }

    pub fn launch_upload_selected(&mut self) {
        self.launch(Operation::Upload);
    }

    pub fn run_target_slot(&mut self) -> Result<String, String> {
        let slot = self.target_slot();
        match ozton_analysis::deploy::run_slot(slot) {
            Ok(port) => {
                let msg = format!("Started slot {slot} via {port}");
                self.status = msg.clone();
                Ok(msg)
            }
            Err(e) => {
                self.status = e.clone();
                Err(e)
            }
        }
    }

    pub fn stop_target_slot(&mut self) -> Result<String, String> {
        let slot = self.target_slot();
        match ozton_analysis::deploy::stop_slot(slot) {
            Ok(port) => {
                let msg = format!("Stopped slot {slot} via {port}");
                self.status = msg.clone();
                Ok(msg)
            }
            Err(e) => {
                self.status = e.clone();
                Err(e)
            }
        }
    }

    pub fn erase_target_slot(&mut self) -> Result<String, String> {
        let slot = self.target_slot();
        self.confirm_erase_slot = None;
        match ozton_analysis::deploy::erase_slot(slot) {
            Ok(port) => {
                let msg = format!("Erased slot {slot} via {port}");
                self.status = msg.clone();
                Ok(msg)
            }
            Err(e) => {
                self.status = e.clone();
                Err(e)
            }
        }
    }

    pub fn busy(&self) -> bool {
        self.active.is_some()
    }

    pub fn cancel(&self) {
        if let Some((_, flag, _)) = &self.active {
            flag.store(true, Ordering::Relaxed);
        }
    }

    pub fn take_run_completed(&mut self) -> bool {
        std::mem::take(&mut self.run_completed)
    }

    pub fn progress(&self) -> Option<&'static str> {
        self.active.as_ref().map(|(job, _, _)| match job {
            op if op.builds() && self.stage >= 4 => "Uploading firmware",
            op if op.builds() && self.stage >= 2 => "Staging firmware",
            op if op.builds() && self.stage == 1 => "Compiling firmware",
            _ => job.label(),
        })
    }

    pub fn fraction(&self) -> Option<f32> {
        let (job, _, _) = self.active.as_ref()?;
        if let Some(ev) = &self.upload_event {
            if ev.total_bytes > 0 {
                return Some((ev.bytes_sent as f32 / ev.total_bytes as f32).clamp(0.0, 1.0));
            }
        }
        match job {
            op if op.builds() && self.stage == 1 => self
                .cargo_units
                .map(|(done, total)| done as f32 / total as f32),
            _ => None,
        }
    }

    pub fn stage_label(&self) -> String {
        if let Some(ev) = &self.upload_event {
            let stage_name = match ev.stage {
                UploadStage::Connecting => "Connecting USB",
                UploadStage::SwitchingRadio => "Switching radio channel",
                UploadStage::CheckingMetadata => "Checking Brain metadata",
                UploadStage::UploadingIni => "Uploading INI",
                UploadStage::UploadingBase => "Uploading base binary",
                UploadStage::BuildingPatch => "Building patch",
                UploadStage::UploadingPatch => "Uploading patch",
                UploadStage::UploadingMonolith => "Uploading binary",
                UploadStage::Finalizing => "Finalizing slot",
            };
            return if ev.total_bytes > 0 {
                let pct = (ev.bytes_sent as f64 / ev.total_bytes as f64) * 100.0;
                format!(
                    "{stage_name} ({}) · {pct:.0}% · {:.1} KiB/s · ETA {:.1}s",
                    ev.file_name,
                    ev.speed_bps / 1024.0,
                    ev.eta_secs
                )
            } else {
                stage_name.to_owned()
            };
        }
        if matches!(
            self.active.as_ref().map(|(op, _, _)| op),
            Some(Operation::Upload)
        ) || self.stage >= 4
        {
            return "Transferring firmware to Brain".into();
        }
        match self.stage {
            0 => "Preparing toolchain".into(),
            1 => self.cargo_units.map_or_else(
                || format!("Compiling · {} artifacts reported", self.compiled),
                |(done, total)| format!("Compiling · {done}/{total} units"),
            ),
            2 => "Cargo finished · staging".into(),
            _ => "Artifact written".into(),
        }
    }

    pub fn build_blocked(&self) -> Option<&'static str> {
        if self.root.is_none() {
            Some("Open a robot project to build firmware")
        } else if self.firmware.is_none() {
            Some("Firmware settings could not be read. See Deploy.")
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

    pub(crate) fn apply_defaults(
        &mut self,
        slot: Option<u8>,
        logging: Option<bool>,
        cold: Option<bool>,
    ) {
        if let Some(slot) = slot {
            self.slot = slot.clamp(1, 8);
        }
        if let Some(logging) = logging {
            if !logging || self.firmware.as_ref().is_some_and(|f| f.logging_available) {
                self.logging = logging;
            }
        }
        if let Some(cold) = cold {
            self.cold = cold;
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
        let (logging, slot, cold) = (self.logging, self.slot, self.cold);
        let (tx, rx) = mpsc::channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let cancel_worker = Arc::clone(&cancel);
        self.stage = 0;
        self.compiled = 0;
        self.cargo_units = None;
        self.upload_event = None;
        self.active = Some((operation, cancel, rx));
        self.status = operation.label().into();
        std::thread::spawn(move || {
            let source = match operation {
                Operation::Build => "build",
                Operation::Upload => "upload",
                Operation::BuildAndUpload => "build+upload",
                Operation::BuildUploadAndRun => "run",
            };
            crate::desktop_journal::event(
                "INFO",
                source,
                format!(
                    "start project={} artifact={id:?} logging={logging} slot={slot} cold={cold}",
                    root.display()
                ),
            );
            let tx_ev = tx.clone();
            let mut log = |line: &str| {
                crate::desktop_journal::event("INFO", source, line);
                let _ = tx.send(Message::Line(line.to_owned()));
            };
            let on_upload = |ev: UploadEvent| {
                let _ = tx_ev.send(Message::Upload(ev));
            };
            let result = match operation {
                Operation::Build => {
                    deploy::build_cancellable(&root, logging, Some(cancel_worker), &mut log)
                }
                Operation::Upload => match id {
                    Some(id) => deploy::upload_with_events(
                        &root,
                        &id,
                        slot,
                        cold,
                        "none",
                        Some(cancel_worker),
                        on_upload,
                        log,
                    ),
                    None => Err("Select a staged build".into()),
                },
                Operation::BuildAndUpload => {
                    deploy::build_cancellable(&root, logging, Some(cancel_worker.clone()), &mut log)
                        .and_then(|artifact| {
                            deploy::upload_with_events(
                                &root,
                                &artifact.id,
                                slot,
                                cold,
                                "none",
                                Some(cancel_worker),
                                on_upload,
                                log,
                            )
                        })
                }
                Operation::BuildUploadAndRun => {
                    deploy::build_cancellable(&root, logging, Some(cancel_worker.clone()), &mut log)
                        .and_then(|artifact| {
                            deploy::upload_with_events(
                                &root,
                                &artifact.id,
                                slot,
                                cold,
                                "run",
                                Some(cancel_worker),
                                on_upload,
                                log,
                            )
                        })
                }
            };
            match &result {
                Ok(a) => crate::desktop_journal::event(
                    "INFO",
                    source,
                    format!("completed artifact={}", a.id),
                ),
                Err(e) => crate::desktop_journal::event("ERROR", source, e),
            }
            let _ = tx_ev.send(Message::Done(result.map(Box::new)));
        });
    }

    pub fn poll(&mut self) -> Option<Result<&'static str, String>> {
        let (operation, _, receiver) = self.active.as_ref()?;
        let operation = *operation;
        let mut outcome = None;
        for _ in 0..1000 {
            match receiver.try_recv() {
                Ok(Message::Line(line)) => {
                    if operation.builds() {
                        if let Some(counts) = deploy::cargo_progress(&line) {
                            self.cargo_units = Some(counts);
                            self.stage = self.stage.max(1);
                        }
                        if line.starts_with("Cargo artifact: ") {
                            self.compiled += 1;
                            self.stage = self.stage.max(1);
                        }
                        if line.starts_with("Cargo build finished") {
                            self.stage = self.stage.max(2);
                        }
                        if line.starts_with("Staged ") && line.contains("SHA-256") {
                            self.stage = self.stage.max(3);
                        }
                        if line.starts_with("Uploading staged ") {
                            self.stage = self.stage.max(4);
                        }
                    }
                }
                Ok(Message::Upload(ev)) => {
                    self.stage = self.stage.max(4);
                    self.upload_event = Some(ev);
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
        self.upload_event = None;
        Some(match outcome {
            Ok(artifact) => {
                self.status = operation.completed().into();
                self.refresh();
                self.selected = self
                    .artifacts
                    .iter()
                    .find(|a| a.id == artifact.id)
                    .map(|a| a.id.clone());
                if matches!(operation, Operation::BuildUploadAndRun) {
                    self.run_completed = true;
                }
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
        if self.updating_sdk {
            Some("Wait for the project SDK update to finish")
        } else if self.terminal.busy() {
            Some("Wait for the terminal command to finish")
        } else if self.sim_building() {
            Some("Wait for the simulation build to finish")
        } else if self.description.has_changes() {
            Some("Save the robot model in Robot setup before building")
        } else if self.dirty {
            Some("Save project settings in Robot setup before building")
        } else {
            self.deployment.build_blocked()
        }
    }

    pub(crate) fn build_tooltip(&self) -> String {
        format!(
            "Build and stage release firmware (slot {})  (Ctrl+Shift+B)",
            self.deployment.slot
        )
    }

    pub(crate) fn upload_tooltip(&self) -> String {
        format!(
            "Build and upload firmware to Brain slot {} without starting it  (Ctrl+Shift+U)",
            self.deployment.slot
        )
    }

    pub(crate) fn run_tooltip(&self) -> String {
        format!(
            "Build, upload to Brain slot {}, and immediately start the program  (Ctrl+Shift+R)",
            self.deployment.slot
        )
    }

    pub(crate) fn pipeline_blocked(&self) -> Option<&'static str> {
        if let Some(reason) = self.build_blocked() {
            Some(reason)
        } else if self.field.usb_active() {
            Some("Disconnect the Live USB capture before uploading")
        } else {
            None
        }
    }

    pub(crate) fn start_upload(&mut self) {
        if let Some(reason) = self.pipeline_blocked() {
            self.fail(reason);
            return;
        }
        self.terminal.reveal_build();
        self.deployment.launch(Operation::BuildAndUpload);
    }

    pub(crate) fn start_run(&mut self) {
        if let Some(reason) = self.pipeline_blocked() {
            self.fail(reason);
            return;
        }
        self.terminal.reveal_build();
        self.deployment.launch(Operation::BuildUploadAndRun);
    }

    pub(crate) fn start_upload_selected(&mut self) {
        if let Some(reason) = self.build_blocked().or_else(|| {
            self.field
                .usb_active()
                .then_some("Disconnect the Live USB capture before uploading")
        }) {
            self.fail(reason);
            return;
        }
        self.terminal.reveal_build();
        self.deployment.launch_upload_selected();
    }

    pub(crate) fn start_build(&mut self) {
        if let Some(reason) = self.build_blocked() {
            self.fail(reason);
            return;
        }
        self.terminal.reveal_build();
        self.deployment.launch(Operation::Build);
    }
}
