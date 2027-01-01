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

pub(crate) mod format {
    //! Human-readable formatting for firmware artifacts, timestamps, sizes, and V5 slot metadata.
    use std::time::{SystemTime, UNIX_EPOCH};

    use ozton_analysis::deploy::Artifact;
    use time::OffsetDateTime;

    const J2000_EPOCH_SECS: i64 = 946_684_800;

    /// Returns a human-readable size string (`KiB` / `MiB` / `B`).
    pub(crate) fn format_bytes(bytes: u64) -> String {
        if bytes >= 1024 * 1024 {
            format!("{:.2} MiB", bytes as f64 / (1024.0 * 1024.0))
        } else if bytes >= 1024 {
            format!("{:.1} KiB", bytes as f64 / 1024.0)
        } else {
            format!("{bytes} B")
        }
    }

    /// Formats a Unix millisecond timestamp using the local timezone offset when available.
    pub(crate) fn format_timestamp_ms(unix_ms: u64) -> String {
        let secs = (unix_ms / 1000) as i64;
        format_unix_secs(secs)
    }

    /// Formats a VEXos J2000 timestamp (seconds since 2000-01-01T00:00:00Z).
    pub(crate) fn format_j2000(ts: i32) -> Option<String> {
        if ts <= 0 {
            return None;
        }
        Some(format_unix_secs(J2000_EPOCH_SECS + i64::from(ts)))
    }

    fn format_unix_secs(secs: i64) -> String {
        let Ok(dt) = OffsetDateTime::from_unix_timestamp(secs) else {
            return "—".to_owned();
        };
        let month = match dt.month() {
            time::Month::January => "Jan",
            time::Month::February => "Feb",
            time::Month::March => "Mar",
            time::Month::April => "Apr",
            time::Month::May => "May",
            time::Month::June => "Jun",
            time::Month::July => "Jul",
            time::Month::August => "Aug",
            time::Month::September => "Sep",
            time::Month::October => "Oct",
            time::Month::November => "Nov",
            time::Month::December => "Dec",
        };
        format!(
            "{month} {}, {:02}:{:02} UTC",
            dt.day(),
            dt.hour(),
            dt.minute()
        )
    }

    /// Returns a compact relative age string like `just now`, `4m ago`, `2h ago`, `3d ago`.
    pub(crate) fn format_relative_ms(unix_ms: u64) -> String {
        let now_ms = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map_or(unix_ms, |d| d.as_millis() as u64);
        let secs = now_ms.saturating_sub(unix_ms) / 1000;
        if secs < 45 {
            "just now".to_owned()
        } else if secs < 3600 {
            format!("{}m ago", secs / 60)
        } else if secs < 86_400 {
            format!("{}h ago", secs / 3600)
        } else {
            format!("{}d ago", secs / 86_400)
        }
    }

    /// Readable display title for a staged firmware build artifact.
    pub(crate) fn artifact_title(a: &Artifact) -> String {
        let profile = if a.logging { "Logging" } else { "Standard" };
        let when = format_timestamp_ms(a.created_unix_ms);
        format!("{profile} · {when}")
    }

    /// Short git revision tag with `*` suffix when built from a dirty tree.
    pub(crate) fn short_rev(rev: Option<&str>, dirty: Option<bool>) -> Option<String> {
        let rev = rev?;
        let short = rev.get(..7).unwrap_or(rev);
        if dirty == Some(true) {
            Some(format!("{short}*"))
        } else {
            Some(short.to_owned())
        }
    }

    /// Human-readable label for a VEXos program icon ID.
    pub(crate) fn icon_label(icon_number: Option<u16>) -> &'static str {
        match icon_number {
            Some(0) => "VEX",
            Some(1) => "Cool X",
            Some(2) => "Question",
            Some(3) => "Pizza",
            Some(10) => "Clawbot",
            Some(11) => "Robot",
            Some(12) => "Power",
            Some(13) => "Planets",
            Some(27) => "Alien",
            Some(29) => "UFO",
            Some(50) => "Cup",
            Some(51) => "Ball",
            Some(920) => "Code",
            _ => "Program",
        }
    }
}
mod options {
    //! Launch choices share the same project firmware settings.
    use super::Deployment;

    #[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
    pub(crate) enum RunMode {
        #[default]
        Run,
        Connect,
    }

    impl RunMode {
        pub(crate) fn label(self) -> &'static str {
            match self {
                Self::Run => "Run",
                Self::Connect => "Run and Connect",
            }
        }
    }

    impl Deployment {
        pub(crate) fn preset_available(&self) -> bool {
            self.firmware.as_ref().is_some_and(|f| f.logging_available)
        }

        pub(super) fn capture_blocked(&self) -> Option<&'static str> {
            (!self.logging && self.channel_count() == 0)
                .then_some("Enable logging in Upload settings to connect")
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn old_preferences_default_to_run_and_remember_connect() {
            use crate::app::preferences::Preferences;
            let mut prefs: Preferences = serde_json::from_str("{}").unwrap();
            assert_eq!(prefs.run_mode, RunMode::Run);
            prefs.run_mode = RunMode::Connect;
            let encoded = serde_json::to_vec(&prefs).unwrap();
            let restored: Preferences = serde_json::from_slice(&encoded).unwrap();
            assert_eq!(restored.run_mode, RunMode::Connect);
        }

        #[test]
        fn connect_uses_the_same_logging_selection_as_build_and_upload() {
            let mut d = Deployment::default();
            assert!(d.capture_blocked().is_some());
            d.features.push("default".into());
            assert!(d.capture_blocked().is_some());
            d.features.push("ozton/log-events".into());
            assert!(d.capture_blocked().is_none());
            d.features.clear();
            d.logging = true;
            assert!(d.capture_blocked().is_none());
        }
    }
}
pub(crate) use options::RunMode;
mod advanced_ui;
mod selection;
mod settings_ui;
pub(crate) use selection::LoggingChoice;
mod ui;

#[derive(Default, Clone, Copy, PartialEq, Eq)]
pub(crate) enum BuildFilter {
    #[default]
    All,
    Logging,
    Competition,
}

type TransferResult = Result<(&'static str, Option<String>), (&'static str, String)>;
type FirmwareResult = Result<Firmware, ozton_analysis::AnalysisError>;

enum Message {
    Line(String),
    Upload(UploadEvent),
    Done(
        Result<Box<Artifact>, ozton_analysis::AnalysisError>,
        Option<String>,
    ),
}

#[derive(Clone, Copy)]
enum Operation {
    Build,
    Upload,
    BuildAndUpload,
    BuildUploadAndRun(RunMode),
}

impl Operation {
    fn builds(self) -> bool {
        matches!(
            self,
            Self::Build | Self::BuildAndUpload | Self::BuildUploadAndRun(_)
        )
    }

    fn source(self) -> &'static str {
        match self {
            Self::Build => "build",
            Self::Upload => "upload",
            Self::BuildAndUpload => "build+upload",
            Self::BuildUploadAndRun(_) => "run",
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Build => "Building release firmware",
            Self::Upload => "Uploading staged firmware",
            Self::BuildAndUpload => "Building & uploading firmware",
            Self::BuildUploadAndRun(_) => "Building, uploading & running",
        }
    }

    fn completed(self) -> &'static str {
        match self {
            Self::Build => "Firmware staged",
            Self::Upload => "Firmware uploaded",
            Self::BuildAndUpload => "Firmware built & uploaded",
            Self::BuildUploadAndRun(_) => "Uploaded · start requested",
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
    features: Vec<String>,
    pub(crate) slot: u8,
    pub(crate) cold: bool,
    active: Option<(Operation, DropGuard, mpsc::Receiver<Message>)>,
    firmware_discovery: Option<(DropGuard, mpsc::Receiver<FirmwareResult>)>,
    firmware_discovery_error: Option<String>,
    build: BuildProgress,
    upload_event: Option<UploadEvent>,
    status: String,
    pub(crate) advanced_settings: bool,
    confirm_clean: bool,
    confirm_erase_slot: Option<u8>,
    view: selection::FirmwareView,
    custom_logging: bool,
    build_filter: BuildFilter,
    build_search: String,
    history: Vec<(String, String)>,
    show_history: bool,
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
                format!(
                    "{stage_name} ({}) · {:.1} KiB/s · ETA {:.1}s",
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
            Phase::Compiling => format!("Compiling firmware · {}", self.build.counts()),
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
        } else if self.firmware_discovery.is_some() {
            Some("Wait for Cargo to load firmware features")
        } else if self
            .firmware
            .as_ref()
            .is_some_and(|firmware| self.features.iter().any(|f| !firmware.features.contains(f)))
        {
            Some("Reload Cargo settings or clear unavailable features in Firmware")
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
            match deploy::read_firmware(root) {
                Ok(firmware) => {
                    self.slot = firmware.slot;
                    self.firmware = Some(firmware);
                }
                Err(error) => self.status = error.to_string(),
            }
            self.refresh();
            self.reload_firmware();
        }
    }

    fn reload_firmware(&mut self) {
        let Some(root) = self.root.clone() else {
            return;
        };
        let cancel = CancellationToken::new();
        let worker = cancel.clone();
        let (sender, receiver) = mpsc::channel();
        self.firmware_discovery = Some((cancel.drop_guard(), receiver));
        self.firmware_discovery_error = None;
        std::thread::spawn(move || {
            let result = deploy::discover_cancellable(&root, Some(&worker));
            if sender.send(result).is_err() && !worker.is_cancelled() {
                crate::app::journal::event("WARN", "firmware", "Cargo feature result was dropped");
            }
        });
    }

    fn poll_firmware(&mut self) {
        let Some((_, receiver)) = &self.firmware_discovery else {
            return;
        };
        let result = match receiver.try_recv() {
            Ok(result) => result,
            Err(mpsc::TryRecvError::Empty) => return,
            Err(mpsc::TryRecvError::Disconnected) => Err("Cargo feature discovery stopped".into()),
        };
        self.firmware_discovery = None;
        match result {
            Ok(firmware) => {
                self.logging &= firmware.logging_available;
                self.firmware = Some(firmware);
            }
            Err(error) => self.firmware_discovery_error = Some(error.to_string()),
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
                .unwrap_or_else(|| defaults.default_logging_build());
        self.cold = settings
            .cold_upload
            .or(defaults.default_cold_upload)
            .unwrap_or(false);
        self.features.clone_from(&settings.features);
        self.custom_logging = self.channel_count() != 0;
    }

    fn refresh(&mut self) {
        if let Some(root) = &self.root {
            self.history = deploy::history(root);
            match deploy::artifacts(root) {
                Ok(items) => {
                    self.artifacts = items;
                    if !self
                        .artifacts
                        .iter()
                        .any(|a| Some(&a.id) == self.selected.as_ref())
                    {
                        self.selected = None;
                    }
                }
                Err(error) => self.status = error.to_string(),
            }
        }
    }

    fn launch(&mut self, operation: Operation, port: Option<String>) {
        self.launch_revision(operation, port, None);
    }
    fn launch_revision(
        &mut self,
        operation: Operation,
        port: Option<String>,
        commit: Option<String>,
    ) {
        if self.busy() {
            return;
        }
        let Some(root) = self.root.clone() else {
            return;
        };
        let id = self.selected.clone();
        let features = self.features.clone();
        let (logging, slot, cold) = (self.logging, self.target_slot(), self.cold);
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
                (Operation::Build, _) if commit.is_some() => deploy::build_commit(
                    &root,
                    commit.as_deref().unwrap_or_default(),
                    Some(cancel_worker),
                    &mut log,
                ),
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
                    let after = if matches!(operation, Operation::BuildUploadAndRun(_)) {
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
            let capture = if matches!(operation, Operation::BuildUploadAndRun(RunMode::Connect)) {
                port
            } else {
                None
            };
            let _ = tx_ev.send(Message::Done(result.map(Box::new), capture));
        });
    }

    pub fn poll(&mut self) -> Option<TransferResult> {
        self.poll_firmware();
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
                Ok(Message::Done(result, capture)) => {
                    outcome = Some(result.map(|a| (a, capture)));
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
            Ok((artifact, capture)) => {
                self.status = operation.completed().into();
                self.refresh();
                self.selected = self
                    .artifacts
                    .iter()
                    .find(|a| a.id == artifact.id)
                    .map(|a| a.id.clone());
                Ok((operation.completed(), capture))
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
        if self.terminal.busy() {
            Some("Wait for the terminal command to finish")
        } else if self.sim_building() {
            Some("Wait for the simulation build to finish")
        } else if self.description.has_changes() || self.sim_config.has_changes() {
            Some("Save robot changes before building")
        } else if self.dirty {
            Some("Save project settings before building")
        } else {
            self.deployment.build_blocked()
        }
    }

    pub(crate) fn build_tooltip(&self) -> String {
        "Build and stage V5 release firmware locally".into()
    }

    pub(crate) fn upload_tooltip(&self) -> String {
        format!(
            "Build and upload firmware to Brain slot {} without starting it",
            self.deployment.target_slot()
        )
    }

    pub(crate) fn run_tooltip(&self) -> String {
        format!(
            "Build, upload to Brain slot {} and run{}",
            self.deployment.target_slot(),
            if self.prefs.run_mode == RunMode::Connect {
                " with live USB capture"
            } else {
                ""
            }
        )
    }

    pub(crate) fn pipeline_blocked(&self) -> Option<&'static str> {
        self.build_blocked()
            .or_else(|| self.slot_port().err().map(|e| e.0))
    }

    pub(crate) fn run_blocked(&self, mode: RunMode) -> Option<&'static str> {
        match mode {
            RunMode::Run => None,
            RunMode::Connect => self.deployment.capture_blocked(),
        }
        .or_else(|| self.pipeline_blocked())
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
        if let Some(reason) = if operation.builds() {
            self.build_blocked()
        } else {
            self.staged_upload_blocked(None)
        } {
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

    pub(crate) fn start_run(&mut self, mode: RunMode) {
        if let Some(reason) = self.run_blocked(mode) {
            self.fail(reason);
            return;
        }
        if self.prefs.run_mode != mode {
            self.prefs.run_mode = mode;
            self.persist_preferences();
        }
        self.start_transfer(Operation::BuildUploadAndRun(mode));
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
        self.control_slot(deploy::run_slot_on, "Start requested for")
    }

    pub(crate) fn stop_target_slot(&mut self) -> Result<String, crate::HubError> {
        self.control_slot(deploy::stop_slot_on, "Stopped")
    }

    pub(crate) fn set_erase_confirmation(&mut self, slot: Option<u8>) {
        if slot.is_some() {
            self.deployment.view = selection::FirmwareView::Programs;
        }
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
