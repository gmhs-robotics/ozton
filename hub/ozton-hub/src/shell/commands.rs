//! User commands shared by shortcuts, menus, and workspace controls.

use std::path::PathBuf;

use gpui::{Context, Window};

use super::{command_palette::files::Purpose, Hub, Page};

mod devices;
mod sessions;
mod shortcuts {
    //! Keyboard equivalents for commands shared by menus and Quick Actions.

    use super::{Action, BehaviorCommand, CameraCommand, Command, Hub, Page, ReplayCommand};
    use crate::{app::keybindings::ShortcutAction, workspaces::settings::SettingsSection};

    impl Command {
        pub(crate) fn shortcut(&self, hub: &Hub) -> Option<ShortcutAction> {
            use ShortcutAction as Key;

            let active_field = (hub.model.page == Page::Field)
                .then_some(hub.model.field.active)
                .flatten();
            Some(match self {
                Self::Action(Action::OpenRecording) => Key::OpenRecording,
                Self::Action(Action::Save) => Key::SaveChanges,
                Self::Action(Action::CloseProject) if active_field.is_none() => {
                    Key::CloseTabOrProject
                }
                Self::CloseTabOrProject => Key::CloseTabOrProject,
                Self::CloseTab(id) if active_field == Some(*id) => Key::CloseTabOrProject,
                Self::Action(Action::Build) => Key::BuildFirmware,
                Self::Action(Action::Run) => Key::RunRecording,
                Self::UploadFirmware => Key::UploadFirmware,
                Self::RunFirmware => Key::RunFirmware,
                Self::OpenSettings(SettingsSection::General) | Self::ToggleSettings => {
                    Key::OpenSettings
                }
                Self::QuickActions => Key::QuickActions,
                Self::Quit => Key::Quit,
                Self::ToggleTerminal => Key::ToggleTerminal,
                Self::ToggleInspector => Key::ToggleInspector,
                Self::InspectRobot(_) => Key::InspectRobot,
                Self::ZoomIn => Key::UiZoomIn,
                Self::ZoomOut => Key::UiZoomOut,
                Self::ResetScale => Key::UiZoomReset,
                Self::ToggleDriverView => Key::FullscreenSimulation,
                Self::Camera(_, CameraCommand::Fit) | Self::Behavior(BehaviorCommand::Fit) => {
                    Key::FitView
                }
                Self::Camera(_, CameraCommand::Reset) => Key::ResetCamera,
                Self::Behavior(BehaviorCommand::Add) => Key::AddNode,
                Self::Behavior(BehaviorCommand::Duplicate) => Key::DuplicateNode,
                Self::Behavior(BehaviorCommand::Delete) => Key::DeleteNode,
                Self::Behavior(BehaviorCommand::Undo) => Key::Undo,
                Self::Behavior(BehaviorCommand::Redo) => Key::Redo,
                Self::Replay(_, ReplayCommand::TogglePlay) => Key::PlayPause,
                _ => return None,
            })
        }
    }
}
pub(crate) use sessions::SessionCommand;
mod field;
pub(crate) use devices::{DeviceCommand, PairingValue};
pub(crate) use field::{CameraCommand, SimFieldCommand};

pub(crate) use crate::workspaces::behaviors::BehaviorCommand;
use crate::{
    app::commands::Action,
    scene::Pose,
    theme::ColorScheme,
    workspaces::{
        field::{
            brain_overlay::{BrainCorner, BrainDock},
            Data, Source, SplitMode,
        },
        robot::RobotSection,
        settings::{PreferenceCommand, SettingsSection},
    },
};

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum ReplayCommand {
    GoLive,
    TogglePlay,
    SeekBy(f64),
    StepSample { forward: bool },
    StepSpeed { faster: bool },
    JumpStart,
    JumpEnd,
    ResetPosition,
    CycleSpeed,
    SetSpeed(f64),
}

#[derive(Clone)]
pub(crate) enum Command {
    Action(Action),
    Navigate(Page),
    OpenSettings(SettingsSection),
    ToggleSettings,
    Preference(PreferenceCommand),
    QuickActions,
    BrowseActions(bool),
    ToggleDriverView,
    CloseTabOrProject,
    OpenProjectFolder,
    CopyProjectFolderPath,
    FocusTab(u64),
    DuplicateTab(u64),
    SplitField(Option<u64>, SplitMode),
    ToggleFieldTiling,
    ToggleFieldPin(u64),
    DetachFieldTab(u64, bool),
    ToggleTimeline,
    ComparePoses,
    ResetFieldLayout,
    PopOutBrain,
    DockBrain(BrainCorner),
    SetBrainScale(u32),
    HideBrain(u64),
    CloseTab(u64),
    KeepRunning(u64),
    StopAndClose(u64),
    Overview(u64),
    CloseSession(u64),
    SetDraftLayout(crate::scene::FieldLayout),
    SetSessionLayout(u64, crate::scene::FieldLayout),
    SetRecording(u64, bool),
    CancelBuild(Option<u64>),
    OpenV5,
    Device(DeviceCommand),
    StartLive,
    SetupSimulation,
    AddUsb,
    AddPhone,
    CopyTerminal,
    ClearTerminal,
    RevealTerminal,
    Terminal(crate::terminal::panel::TerminalCommand),
    Quit,
    ToggleInspector,
    InspectRobot(Option<u64>),
    ToggleTerminal,
    UploadFirmware,
    UploadStaged(Option<String>),
    ToggleColdUpload,
    SetFirmwareLogging(crate::app::deploy::LoggingChoice),
    SetFirmwareSlot(u8),
    OpenRobotSection(RobotSection),
    AddRobot(crate::workspaces::robot::Addition),
    SelectRubberBand(String),
    OpenFieldInspector(usize),
    ReloadRobot,
    ImportModel(crate::workspaces::robot::ImportCommand),
    RunFirmware,
    RunWithMode(crate::app::deploy::RunMode),
    RunBrainSlot,
    ConfirmEraseSlot(u8),
    CancelEraseSlot,
    EraseBrainSlot,
    StopBrainSlot,
    RefreshV5,
    CompareRecordings,
    ImportSdRuns(String),
    ChooseRunSdCard,
    ExportBlender(Option<u64>),
    Transition(crate::app::transition::TransitionCommand),
    Session(u64, SessionCommand),
    Recordings(crate::workspaces::runs::LibraryCommand),
    SelectRecordingSession(u64, usize),
    CopyRecordingLink(PathBuf),
    CopyRecordingPath(PathBuf),
    RevealRecording(PathBuf),
    SaveRecordingCopy(PathBuf),
    LoadRecording(PathBuf),
    SetColorScheme(ColorScheme),
    ResetScale,
    ZoomIn,
    ZoomOut,
    CloseRulebook,
    OpenRecentProject(PathBuf),
    CloneGitHub,
    ChooseNewProjectFolder,
    CancelNewProject,
    SeekField(Option<u64>, f64),
    ExportRecordingReport(u64),
    ToggleRecordingComparison,
    ExportRecordingComparison,
    Replay(u64, ReplayCommand),
    Behavior(BehaviorCommand),
    Camera(u64, CameraCommand),
    ToggleRobotField,
    CopyRobotPose(Pose),
    ToggleBrainPopOut(u64),
    ToggleBrainOverlay(u64),
    PlaceAprilTag(glam::Vec3),
    SelectCadPart(std::rc::Rc<crate::workspaces::robot::PickedCadPart>),
    SimField(u64, SimFieldCommand),
}

impl Command {
    pub(crate) fn enabled(&self, hub: &Hub) -> bool {
        let app = &hub.model;
        match self {
            Self::Action(action) => action.enabled(app),
            Self::CloneGitHub => Action::New.enabled(app),
            Self::Navigate(Page::Robot | Page::Field | Page::Devices) => true,
            Self::CloseTabOrProject => {
                app.project.is_some() || (app.page == Page::Field && app.field.active.is_some())
            }
            Self::OpenProjectFolder | Self::CopyProjectFolderPath => app.root().is_some(),
            Self::OpenRecentProject(_) => Action::Open.enabled(app),
            Self::ToggleInspector => app.page != Page::Robot,
            Self::ToggleDriverView => hub.driver_target().is_some(),
            Self::Navigate(_) => app.project.is_some(),
            Self::Preference(command) => command.enabled(hub),
            Self::Recordings(command) => command.enabled(hub),
            Self::LoadRecording(path) => !app.recordings.busy() && !app.field.capture_busy(path),
            Self::SaveRecordingCopy(path) => !app.field.capture_busy(path),
            Self::SetRecording(view, enable) => {
                app.field
                    .recording_status(*view)
                    .is_some_and(|(_, active, ready)| {
                        if *enable {
                            ready && app.project.is_some()
                        } else {
                            active
                        }
                    })
            }
            Self::ReloadRobot | Self::OpenRobotSection(_) => app.project.is_some(),
            Self::OpenFieldInspector(_) => app.field.active.is_some(),
            Self::ImportModel(command) => {
                app.project.is_some() && app.sim_config.import_enabled(*command)
            }
            Self::Terminal(command) => command.enabled(hub),
            Self::SetupSimulation => {
                app.project.is_some()
                    && app
                        .field
                        .admission(crate::workspaces::field::capabilities::SIMULATION)
                        .is_ok()
            }
            Self::AddUsb => app
                .field
                .admission(crate::workspaces::field::capabilities::USB)
                .is_ok(),
            Self::AddPhone => app
                .field
                .admission(crate::workspaces::field::capabilities::PHONE)
                .is_ok(),
            Self::SetFirmwareLogging(logging) => {
                !app.deployment.busy()
                    && app.deployment.firmware.as_ref().is_some_and(|firmware| {
                        !matches!(
                            logging,
                            crate::app::deploy::LoggingChoice::Preset
                                | crate::app::deploy::LoggingChoice::IncludePreset(true)
                        ) || firmware.logging_available
                    })
            }
            Self::ToggleColdUpload => app.project.is_some() && !app.deployment.busy(),
            Self::SetFirmwareSlot(slot) => {
                app.project.is_some() && !app.deployment.busy() && (1..=8).contains(slot)
            }
            Self::ConfirmEraseSlot(slot) => {
                *slot == app.deployment.target_slot() && app.slot_port().is_ok()
            }
            Self::UploadStaged(artifact) => {
                app.staged_upload_blocked(artifact.as_deref()).is_none()
            }
            Self::UploadFirmware => app.pipeline_blocked().is_none(),
            Self::RunFirmware => app.run_blocked(app.prefs.run_mode).is_none(),
            Self::RunWithMode(mode) => app.run_blocked(*mode).is_none(),
            Self::RunBrainSlot | Self::StopBrainSlot => app.slot_port().is_ok(),
            Self::RefreshV5 => !app.v5.paused_for_io,
            Self::CompareRecordings => !app.recordings.busy(),
            Self::ImportSdRuns(_) | Self::ChooseRunSdCard => app.can_import_sd(),
            Self::ExportRecordingReport(id) => app.field.tabs.iter().any(|tab| {
                tab.id == *id && matches!(tab.source, Source::Replay { loader: None, .. })
            }),
            Self::ExportBlender(id) => {
                !app.recordings.busy()
                    && app.field.tabs.iter().any(|tab| {
                        Some(tab.id) == id.or(app.field.active) && tab.has_route_history()
                    })
            }
            Self::AddRobot(_) | Self::PlaceAprilTag(_) => {
                app.project.is_some()
                    && !app.deployment.busy()
                    && !app.sim_config.importing()
                    && !app.description.editing_device()
                    && app.sim_config.bundle().is_some()
            }
            Self::SelectRubberBand(..) | Self::SelectCadPart(_) => {
                app.project.is_some() && !app.deployment.busy()
            }
            _ => true,
        }
    }
}

impl Hub {
    pub(crate) fn dispatch(
        &mut self,
        command: Command,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> bool {
        if !command.enabled(self) {
            return false;
        }
        if let Some(purpose) = Purpose::for_command(self, &command) {
            if self.native_picker_open {
                return false;
            }
            if self.using_gamepad() {
                self.choose_path(purpose, cx);
            } else {
                self.choose_native_path(purpose, command, window, cx);
            }
            return true;
        }
        match command {
            Command::Action(action) => {
                action.run(&mut self.model);
                if matches!(action, Action::Save) {
                    if let Some(view) = self.views.get_mut(&0) {
                        view.dirty = true;
                    }
                }
            }
            Command::Navigate(page) => {
                if page == Page::Recordings {
                    if self.settings.open {
                        self.close_settings(window, cx);
                    }
                    if self.model.page != page {
                        self.model.refresh_runs();
                    }
                    self.focus.focus(window, cx);
                }
                self.model.page = page;
            }
            Command::OpenProjectFolder => {
                if let Some(root) = self.model.root() {
                    cx.open_with_system(root);
                }
            }
            Command::CopyProjectFolderPath => {
                if let Some(root) = self.model.root() {
                    crate::clipboard::set_text(cx, &root.display().to_string());
                    self.model.succeed("Project folder path copied");
                }
            }
            Command::OpenSettings(section) => self.open_settings(section, window, cx),
            Command::Preference(command) => self.dispatch_preference(command),
            Command::ToggleSettings => self.toggle_settings(window, cx),
            Command::QuickActions => self.model.open_quick_actions(),
            Command::BrowseActions(forward) => self.browse_actions(forward, window, cx),
            Command::ToggleDriverView => self.toggle_driver_view(window, cx),
            Command::CloseTabOrProject => match (self.model.page, self.model.field.active) {
                (Page::Field, Some(id)) => return self.dispatch(Command::CloseTab(id), window, cx),
                _ if self.model.project.is_some() => self.model.close_project(),
                _ => return false,
            },
            Command::FocusTab(id) => {
                self.model.page = Page::Field;
                self.model.field.inspect_source(id);
            }
            Command::DuplicateTab(id) => {
                self.model.field.new_view_of(id);
            }
            Command::SplitField(id, mode) => self.model.field.set_split(id, mode),
            Command::ToggleFieldTiling => self.model.field.toggle_tiling(),
            Command::ToggleFieldPin(id) => self.model.field.toggle_pin(id),
            Command::DetachFieldTab(id, detached) => {
                self.model.field.set_detached(id, detached);
                if !detached {
                    self.model.page = Page::Field;
                }
            }
            Command::ToggleTimeline => self.model.field.hide_timeline ^= true,
            Command::ComparePoses => self.model.field.open_comparison(),
            Command::ResetFieldLayout => self.model.field.reset_layout(),
            Command::PopOutBrain => self.brain.dock = BrainDock::PopOut,
            Command::DockBrain(corner) => self.brain.dock_corner(corner),
            Command::SetBrainScale(scale) => self.brain.set_scale(scale),
            Command::HideBrain(id) => self.brain.set_hidden(id, true),
            Command::CloseTab(id) if self.model.field.last_live_view(id) => {
                use super::context_menus::command;
                let items = vec![
                    command(
                        "Keep running in background",
                        Some("play"),
                        None,
                        Command::KeepRunning(id),
                    ),
                    command(
                        "Stop and close",
                        Some("stop"),
                        None,
                        Command::StopAndClose(id),
                    ),
                    command("Cancel", None, None, Command::FocusTab(id)),
                ];
                self.open_context_menu(window.mouse_position(), items, window, cx);
            }
            Command::KeepRunning(id) => self.model.field.keep_running(id),
            Command::CloseTab(id) | Command::StopAndClose(id) => self.model.field.close(id),
            Command::Overview(id) => {
                self.model.page = Page::Field;
                self.model.field.show_overview(id);
            }
            Command::SetDraftLayout(layout) => self.model.field.set_draft_layout(layout),
            Command::SetSessionLayout(id, layout) => {
                self.model.field.set_session_layout(id, layout)
            }
            Command::CloseSession(id) => self.model.field.close_session(id),
            Command::SetRecording(view, _) => {
                let root = self.model.root().map(PathBuf::from);
                if let Err(error) = self.model.field.toggle_recording(view, root.as_deref()) {
                    self.model.fail(error);
                }
            }

            Command::CancelBuild(tab) => self.model.cancel_active_build(tab),
            Command::OpenV5 => self.model.v5.popover_open = true,
            Command::Device(command) => {
                if !self.dispatch_device(command, cx) {
                    return false;
                }
            }
            Command::StartLive => {
                self.model.page = Page::Field;
                self.model.field.begin_live();
            }
            Command::SetupSimulation => self.model.setup_simulation(),
            Command::AddUsb => {
                self.model
                    .field
                    .configure(Source::Usb(crate::app::live::Live::discover(false)));
                self.model.page = Page::Field;
                self.model.field.inspector_open = Some(true);
            }
            Command::AddPhone => {
                use super::context_menus::{command, header};
                let mut items = vec![header("Choose an iPhone")];
                for (name, camera) in self.model.field.publishers() {
                    if camera.active() {
                        items.push(command(
                            name,
                            Some("camera"),
                            None,
                            Command::Device(DeviceCommand::AttachPhone(name.clone())),
                        ));
                    }
                }
                if items.len() == 1 {
                    items.push(header("No phones streaming · Share live pose on iPhone"));
                }
                items.push(command(
                    "Pair or manage iPhones…",
                    Some("gear"),
                    None,
                    Command::Device(DeviceCommand::ShowPhones),
                ));
                self.open_context_menu(window.mouse_position(), items, window, cx);
            }
            Command::CopyTerminal => {
                let text = self.model.terminal.snapshot().text();
                crate::clipboard::set_text(cx, &text);
                self.model.succeed("Terminal output copied");
            }
            Command::ClearTerminal => self.model.terminal.clear(),
            Command::RevealTerminal => self.model.terminal.reveal(),
            Command::Terminal(command) => self.dispatch_terminal(command, window, cx),
            Command::Quit => self.model.request_close(),
            Command::ToggleInspector => self.toggle_inspector(),
            Command::InspectRobot(id) => {
                if let Some(id) = id {
                    self.model.field.inspect_source(id);
                }
                self.detached_inspector_target = id.filter(|id| self.detached.contains(id));
                self.open_tech_inspector(cx);
            }
            Command::ToggleTerminal => self.model.terminal.toggle(),
            Command::UploadFirmware => self.model.start_upload(),
            Command::UploadStaged(artifact) => self.model.start_upload_selected(artifact),
            Command::ToggleColdUpload => {
                if let Some(project) = &mut self.model.project {
                    self.model.deployment.cold ^= true;
                    project.firmware.cold_upload = Some(self.model.deployment.cold);
                    self.model.dirty = true;
                }
            }
            Command::SetFirmwareLogging(choice) => self.model.set_logging_choice(choice),
            Command::SetFirmwareSlot(slot) => {
                if let Some(project) = &mut self.model.project {
                    self.model.deployment.set_slot(slot);
                    if project.firmware.slot != Some(slot) {
                        project.firmware.slot = Some(slot);
                        self.model.dirty = true;
                    }
                }
            }
            Command::OpenRobotSection(section) => {
                self.model.page = Page::Robot;
                self.model.robot_ui.tree.detail = None;
                self.model.robot_ui.set_section(section);
                self.model.field.inspector_open = Some(true);
                self.rules.close();
                if let Some(view) = self.views.get_mut(&0) {
                    view.dirty = true;
                }
                self.focus.focus(window, cx);
            }
            Command::OpenFieldInspector(index) => {
                self.model.page = Page::Field;
                self.rules.close();
                self.model.field.select_inspector(index);
                self.focus.focus(window, cx);
            }
            Command::ReloadRobot => {
                self.model
                    .request(crate::app::transition::Transition::ReloadRobot);
                if let Some(view) = self.views.get_mut(&0) {
                    view.dirty = true;
                }
            }
            Command::RunFirmware => self.model.start_run(self.model.prefs.run_mode),
            Command::RunWithMode(mode) => self.model.start_run(mode),
            Command::ConfirmEraseSlot(slot) => {
                self.model.page = Page::Deploy;
                self.model.set_erase_confirmation(Some(slot));
            }
            Command::CancelEraseSlot => self.model.set_erase_confirmation(None),
            Command::RunBrainSlot | Command::StopBrainSlot | Command::EraseBrainSlot => {
                let result = match command {
                    Command::RunBrainSlot => self.model.run_target_slot(),
                    Command::StopBrainSlot => self.model.stop_target_slot(),
                    _ => self.model.erase_target_slot(),
                };
                match result {
                    Ok(msg) => self.model.succeed(msg),
                    Err(error) => self.model.fail(error),
                }
                self.model.v5.trigger_refresh();
            }
            Command::ImportModel(action) => {
                let Some(root) = self.model.root().map(ToOwned::to_owned) else {
                    return false;
                };
                if matches!(action, crate::workspaces::robot::ImportCommand::Reload) {
                    self.model.robot_ui.tree = Default::default();
                    self.model.robot_ui.clear_modes();
                    self.model.robot_ui.clear_selection();
                }
                self.model
                    .sim_config
                    .dispatch_import(action, &root, &mut self.model.feedback);
            }
            Command::RefreshV5 => self.model.v5.trigger_refresh(),
            Command::CompareRecordings | Command::ChooseRunSdCard => return false,
            Command::ImportSdRuns(commit) => self.model.import_sd_runs(commit),
            Command::ExportBlender(id) => {
                let Some(id) = id.or(self.model.field.active) else {
                    return false;
                };
                self.model.open_export(id);
            }
            Command::Transition(action) => self.model.dispatch_transition(action),
            Command::Session(id, action) => {
                if !self.dispatch_session(id, action) {
                    return false;
                }
            }
            Command::Recordings(action) => {
                use crate::workspaces::runs::LibraryCommand;
                if matches!(
                    &action,
                    LibraryCommand::ConfirmCleanUp(true) | LibraryCommand::ConfirmDelete(Some(_))
                ) {
                    self.dispatch(Command::Navigate(Page::Recordings), window, cx);
                }
                self.dispatch_recording_library(action);
            }
            Command::SelectRecordingSession(id, index) => {
                self.model.field.select_recording_session(id, index);
            }
            Command::CopyRecordingLink(path) => {
                match crate::workspaces::runs::recording_link(&path) {
                    Ok(link) => {
                        crate::clipboard::set_text(cx, link.as_str());
                        self.model.succeed("Recording link copied");
                    }
                    Err(error) => self.model.fail(error),
                }
            }
            Command::CopyRecordingPath(path) => {
                crate::clipboard::set_text(cx, &path.display().to_string());
                self.model.succeed("Recording path copied");
            }
            Command::RevealRecording(path) => cx.reveal_path(&path),
            Command::SaveRecordingCopy(path) => self.model.save_recording_copy(path),
            Command::LoadRecording(path) => self.model.load_run(path),
            Command::SetColorScheme(scheme) => {
                self.model.prefs.set_scheme(scheme);
                self.model.persist_preferences();
            }
            Command::ResetScale | Command::ZoomIn | Command::ZoomOut => {
                let scale = match command {
                    Command::ResetScale => self.model.prefs.zoom_reset(),
                    Command::ZoomIn => self.model.prefs.zoom_in(),
                    Command::ZoomOut => self.model.prefs.zoom_out(),
                    _ => unreachable!(),
                };
                window.set_rem_size(crate::theme::ui_rem_size(scale));
                self.model.persist_preferences();
            }
            Command::CloseRulebook => self.rules.close(),
            Command::OpenRecentProject(path) => self.model.open_project(path),
            Command::CloneGitHub => self.model.creation = Some(super::NewProject::github()),
            Command::ChooseNewProjectFolder => {
                let Some(project) = &mut self.model.creation else {
                    return false;
                };
                project.clone_repository(cx);
            }
            Command::CancelNewProject => {
                if self
                    .model
                    .creation
                    .as_ref()
                    .is_some_and(|dialog| dialog.cancel_clone())
                {
                    return true;
                }
                if self.model.creating_project() {
                    return false;
                }
                self.model.creation = None;
            }
            Command::SeekField(target, time) => {
                let Some(id) = target.or(self.model.field.active) else {
                    return false;
                };
                let Some(tab) = self.model.field.tab_mut(id) else {
                    return false;
                };
                if matches!(tab.source, Source::Camera(_)) {
                    return false;
                }
                tab.replay.seek(time.max(0.0));
                if let Some(view) = self.views.get_mut(&id) {
                    view.dirty = true;
                }
            }
            Command::ExportRecordingReport(id) => self.model.export_recording_report_for_tab(id),
            Command::ToggleRecordingComparison => {
                if self.model.recordings.comparison.is_none() {
                    return false;
                }
                self.model.recordings.show_comparison ^= true;
            }
            Command::ExportRecordingComparison => self.model.export_recording_comparison(),
            Command::Replay(id, action) => {
                let Some(tab) = self.model.field.tab_mut(id) else {
                    return false;
                };
                let Some(Data::Telemetry(data)) = &tab.data else {
                    return false;
                };
                let Some(session) = data.session.as_deref() else {
                    return false;
                };
                let duration = session.duration;
                match action {
                    ReplayCommand::GoLive if data.streaming => {
                        tab.replay.seek(duration);
                        tab.replay.follow_live = true;
                    }
                    ReplayCommand::GoLive => return false,
                    ReplayCommand::TogglePlay if data.streaming && tab.replay.follow_live => {
                        tab.replay.seek(duration)
                    }
                    ReplayCommand::TogglePlay => tab.replay.transport(duration),
                    ReplayCommand::SeekBy(delta) => tab.replay.seek_by(delta, duration),
                    ReplayCommand::StepSample { forward } => {
                        tab.replay.step_sample(forward, session)
                    }
                    ReplayCommand::StepSpeed { faster } => tab.replay.step_speed(faster),
                    ReplayCommand::JumpStart => tab.replay.jump_to(0., duration),
                    ReplayCommand::JumpEnd => tab.replay.jump_to(duration, duration),
                    ReplayCommand::ResetPosition => tab.replay.seek(0.),
                    ReplayCommand::CycleSpeed => tab.replay.cycle_speed(),
                    ReplayCommand::SetSpeed(rate) => *tab.replay.rate() = rate,
                }
                if let Some(view) = self.views.get_mut(&id) {
                    view.dirty = true;
                }
            }
            Command::Behavior(action) => {
                let opens_menu = matches!(
                    action,
                    BehaviorCommand::Add | BehaviorCommand::ToggleAddMenu
                );
                if !self.dispatch_behavior(action, window) {
                    return false;
                }
                if opens_menu {
                    self.open_behavior_menu(window, cx);
                }
            }
            Command::Camera(id, action) => self.dispatch_camera(id, action),
            Command::ToggleRobotField => {
                self.model.preview_field ^= true;
                if let Some(view) = self.views.get_mut(&0) {
                    view.dirty = true;
                }
            }
            Command::CopyRobotPose(pose) => {
                let text = format!(
                    "x={:.1} in, y={:.1} in, heading={:.1} deg",
                    pose.x * 39.3701,
                    pose.y * 39.3701,
                    pose.h.to_degrees()
                );
                crate::clipboard::set_text(cx, &text);
                self.model.feedback.success("Copied robot pose".into());
            }
            Command::ToggleBrainPopOut(id) => {
                self.brain.set_hidden(id, false);
                if self.brain.dock == BrainDock::PopOut {
                    self.brain.dock_overlay();
                } else {
                    self.brain.dock = BrainDock::PopOut;
                }
            }
            Command::ToggleBrainOverlay(id) => {
                if self.brain.is_hidden(id) {
                    self.brain.set_hidden(id, false);
                    self.brain.dock_overlay();
                } else {
                    self.brain.set_hidden(id, true);
                }
            }
            Command::PlaceAprilTag(point) => self.place_apriltag(point),
            Command::AddRobot(kind) => {
                self.model.page = Page::Robot;
                self.rules.close();
                self.begin_addition(kind);
            }
            Command::SelectRubberBand(id) => self.inspect_robot_modification(
                crate::workspaces::robot::RobotSelection::RubberBand(id),
            ),
            Command::SelectCadPart(part) => self.inspect_robot_modification(
                crate::workspaces::robot::RobotSelection::CadPart((*part).clone()),
            ),
            Command::SimField(id, action) => {
                if self
                    .model
                    .field
                    .tab_mut(id)
                    .is_some_and(|t| t.inspecting_history())
                    || !self.dispatch_sim_field(id, action, cx)
                {
                    return false;
                }
            }
        }
        cx.notify();
        true
    }
}
