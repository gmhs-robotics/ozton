use std::{
    path::{Path, PathBuf},
    sync::mpsc,
};

use ozton_v5::{UploadEvent, UploadStage};
use ozton_workspace::deploy::{self, Artifact, Firmware};
use tokio_util::sync::{CancellationToken, DropGuard};

use crate::{
    build_progress::{BuildProgress, Phase},
    App,
};

pub(crate) mod format;
mod settings_ui;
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
    Done(Result<Box<Artifact>, ozton_analysis::AnalysisError>),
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

    fn source(self) -> &'static str {
        match self {
            Self::Build => "build",
            Self::Upload => "upload",
            Self::BuildAndUpload => "build+upload",
            Self::BuildUploadAndRun => "run",
        }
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
    pub(crate) sdk: Option<crate::project::sdk::Package>,
    artifacts: Vec<Artifact>,
    selected: Option<String>,
    pub(crate) logging: bool,
    features: Vec<String>,
    pub(crate) slot: u8,
    pub(crate) cold: bool,
    active: Option<(Operation, DropGuard, mpsc::Receiver<Message>)>,
    build: BuildProgress,
    upload_event: Option<UploadEvent>,
    status: String,
    run_completed: bool,
    confirm_clean: bool,
    confirm_erase_slot: Option<u8>,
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

    pub fn busy(&self) -> bool {
        self.active.is_some()
    }

    /// A transfer reserves its selected port through compilation and upload.
    /// Staging a local build leaves the device monitor free to scan.
    pub(crate) fn reserves_serial(&self) -> bool {
        self.active
            .as_ref()
            .is_some_and(|(operation, _, _)| !matches!(operation, Operation::Build))
    }

    pub fn cancel(&self) {
        if let Some((_, flag, _)) = &self.active {
            flag.token().cancel();
        }
    }

    pub fn take_run_completed(&mut self) -> bool {
        std::mem::take(&mut self.run_completed)
    }

    pub fn progress(&self) -> Option<&'static str> {
        self.active.as_ref().map(|(job, _, _)| match job {
            op if op.builds() && self.build.phase == Phase::Uploading => "Uploading firmware",
            op if op.builds() && self.build.phase >= Phase::Finished => "Staging firmware",
            op if op.builds() && self.build.phase == Phase::Compiling => "Compiling firmware",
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
        if job.builds() {
            self.build.fraction()
        } else {
            None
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
        ) {
            return "Transferring firmware to Brain".into();
        }
        match self.build.phase {
            Phase::Preparing => "Preparing toolchain".into(),
            Phase::Compiling => format!("Compiling · {}", self.build.counts()),
            Phase::Finished => "Cargo finished · staging".into(),
            Phase::Staged => "Artifact written".into(),
            Phase::Uploading => "Transferring firmware to Brain".into(),
        }
    }

    pub fn build_blocked(&self) -> Option<&'static str> {
        if self.root.is_none() {
            Some("Open a robot project to build firmware")
        } else if self.firmware.is_none() {
            Some("Firmware settings could not be read. See Firmware.")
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
            self.sdk = crate::project::sdk::package(root);
            match deploy::discover(root) {
                Ok(firmware) => {
                    self.slot = firmware.slot;
                    self.logging = firmware.logging_available;
                    self.firmware = Some(firmware);
                }
                Err(error) => self.status = error.to_string(),
            }
            self.refresh();
        }
    }

    pub(crate) fn apply_project_settings(
        &mut self,
        settings: &crate::project::FirmwareSettings,
        defaults: &super::preferences::Preferences,
    ) {
        let manifest_slot = self.firmware.as_ref().map_or(1, |firmware| firmware.slot);
        self.set_slot(
            settings
                .slot
                .or(defaults.default_slot)
                .unwrap_or(manifest_slot)
                .clamp(1, 8),
        );
        let logging_available = self
            .firmware
            .as_ref()
            .is_some_and(|firmware| firmware.logging_available);
        self.logging = logging_available
            && settings
                .logging
                .or(defaults.default_logging_build)
                .unwrap_or(logging_available);
        self.cold = settings
            .cold_upload
            .or(defaults.default_cold_upload)
            .unwrap_or(false);
        self.features.clone_from(&settings.features);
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
                Err(error) => self.status = error.to_string(),
            }
        }
    }

    fn launch(&mut self, operation: Operation, port: Option<String>) {
        if self.busy() {
            return;
        }
        let Some(root) = self.root.clone() else {
            return;
        };
        let id = self.selected.clone();
        let features = self.features.clone();
        let (logging, slot, cold) = (self.logging, self.slot, self.cold);
        let (tx, rx) = mpsc::channel();
        let cancel = CancellationToken::new();
        let cancel_worker = cancel.clone();
        self.build = BuildProgress::default();
        self.upload_event = None;
        self.active = Some((operation, cancel.drop_guard(), rx));
        self.status = operation.label().into();
        std::thread::spawn(move || {
            let source = operation.source();
            crate::app::journal::event(
                "INFO",
                source,
                format!(
                    "start project={} artifact={id:?} logging={logging} slot={slot} cold={cold}",
                    root.display()
                ),
            );
            let tx_ev = tx.clone();
            let mut log = |line: &str| {
                crate::app::journal::event("INFO", source, line);
                let _ = tx.send(Message::Line(line.to_owned()));
            };
            let on_upload = |ev: UploadEvent| {
                let _ = tx_ev.send(Message::Upload(ev));
            };
            let result = match (operation, port.as_deref()) {
                (Operation::Build, _) => deploy::build_with_features(
                    &root,
                    logging,
                    &features,
                    Some(cancel_worker),
                    &mut log,
                ),
                (_, None) => Err("No verified Brain connection".into()),
                (_, Some(port)) => {
                    let artifact = if operation.builds() {
                        deploy::build_with_features(
                            &root,
                            logging,
                            &features,
                            Some(cancel_worker.clone()),
                            &mut log,
                        )
                        .map(|artifact| artifact.id)
                    } else {
                        id.ok_or_else(|| {
                            ozton_analysis::AnalysisError::from("Select a staged build")
                        })
                    };
                    let after = if matches!(operation, Operation::BuildUploadAndRun) {
                        "run"
                    } else {
                        "none"
                    };
                    artifact.and_then(|id| {
                        deploy::upload_to_with_events(
                            &root,
                            &id,
                            slot,
                            cold,
                            after,
                            Some(port),
                            Some(cancel_worker),
                            on_upload,
                            log,
                        )
                    })
                }
            };
            if let Ok(a) = &result {
                crate::app::journal::event("INFO", source, format!("completed artifact={}", a.id));
            }
            let _ = tx_ev.send(Message::Done(result.map(Box::new)));
        });
    }

    pub fn poll(&mut self) -> Option<Result<&'static str, (&'static str, String)>> {
        let (operation, _, receiver) = self.active.as_ref()?;
        let operation = *operation;
        let mut outcome = None;
        for _ in 0..1000 {
            match receiver.try_recv() {
                Ok(Message::Line(line)) => {
                    if operation.builds() {
                        self.build.observe(&line);
                    }
                }
                Ok(Message::Upload(ev)) => {
                    self.build.phase = Phase::Uploading;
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
                self.status = error.to_string();
                Err((operation.source(), error.to_string()))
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
            "Build and stage release firmware (slot {})",
            self.deployment.slot
        )
    }

    pub(crate) fn upload_tooltip(&self) -> String {
        format!(
            "Build and upload firmware to Brain slot {} without starting it",
            self.deployment.slot
        )
    }

    pub(crate) fn run_tooltip(&self) -> String {
        format!(
            "Build, upload to Brain slot {}, and immediately start the program",
            self.deployment.slot
        )
    }

    pub(crate) fn pipeline_blocked(&self) -> Option<&'static str> {
        self.build_blocked()
            .or_else(|| self.slot_port().err().map(|e| e.0))
    }

    pub(crate) fn slot_port(&self) -> Result<&str, super::v5::Blocked> {
        if self.field.usb_active() {
            return Err("Disconnect the Live USB capture before uploading".into());
        }
        if self.deployment.busy() || self.terminal.busy() || self.sim_building() {
            return Err("Wait for the current task to finish".into());
        }
        self.v5.deployment_port()
    }

    fn start_transfer(&mut self, operation: Operation) {
        if let Some(reason) = self.build_blocked() {
            self.fail(reason);
            return;
        }
        let port = match self.slot_port() {
            Ok(port) => port.to_owned(),
            Err(reason) => {
                self.fail(reason);
                return;
            }
        };
        self.terminal.reveal_build();
        self.deployment.launch(operation, Some(port));
    }

    pub(crate) fn start_upload(&mut self) {
        self.start_transfer(Operation::BuildAndUpload);
    }

    pub(crate) fn start_run(&mut self) {
        self.start_transfer(Operation::BuildUploadAndRun);
    }

    pub(crate) fn staged_upload_enabled(&self, artifact: Option<&str>) -> bool {
        self.pipeline_blocked().is_none()
            && artifact
                .or(self.deployment.selected.as_deref())
                .is_some_and(|id| {
                    self.deployment
                        .artifacts
                        .iter()
                        .any(|artifact| artifact.id == id)
                })
    }

    pub(crate) fn staged_firmware(&self) -> impl Iterator<Item = (String, String)> + '_ {
        self.deployment
            .artifacts
            .iter()
            .map(|artifact| (format::artifact_title(artifact), artifact.id.clone()))
    }

    pub(crate) fn start_upload_selected(&mut self, artifact: Option<String>) {
        if let Some(artifact) = artifact {
            self.deployment.selected = Some(artifact);
        }
        self.start_transfer(Operation::Upload);
    }

    fn control_slot(
        &mut self,
        action: fn(Option<&str>, u8) -> Result<String, ozton_analysis::AnalysisError>,
        label: &str,
    ) -> Result<String, crate::HubError> {
        let slot = self.deployment.target_slot();
        let port = self.slot_port()?;
        let result = action(Some(port), slot).map(|port| format!("{label} slot {slot} via {port}"));
        self.deployment.status = match &result {
            Ok(msg) => msg.clone(),
            Err(error) => error.to_string(),
        };
        result.map_err(Into::into)
    }

    pub(crate) fn run_target_slot(&mut self) -> Result<String, crate::HubError> {
        self.control_slot(deploy::run_slot_on, "Started")
    }

    pub(crate) fn stop_target_slot(&mut self) -> Result<String, crate::HubError> {
        self.control_slot(deploy::stop_slot_on, "Stopped")
    }

    pub(crate) fn set_erase_confirmation(&mut self, slot: Option<u8>) {
        self.deployment.confirm_erase_slot = slot;
    }

    pub(crate) fn erase_target_slot(&mut self) -> Result<String, crate::HubError> {
        if self.deployment.confirm_erase_slot.take() != Some(self.deployment.target_slot()) {
            return Err("Confirm the current slot before erasing".into());
        }
        self.control_slot(deploy::erase_slot_on, "Erased")
    }

    pub(crate) fn start_build(&mut self) {
        if let Some(reason) = self.build_blocked() {
            self.fail(reason);
            return;
        }
        self.terminal.reveal_build();
        self.deployment.launch(Operation::Build, None);
    }
}
