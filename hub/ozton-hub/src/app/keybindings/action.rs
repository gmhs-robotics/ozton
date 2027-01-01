use serde::{Deserialize, Serialize};
use strum::EnumMessage;

use super::KeyCombo;

/// Logical category used to group shortcuts in Settings → Controls → Keyboard.
#[derive(strum::EnumIter, Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum ShortcutGroup {
    Workspace,
    Deploy,
    ViewportReplay,
    FieldSimulation,
    Behaviors,
}

impl ShortcutGroup {
    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::Workspace => "Workspace",
            Self::Deploy => "Firmware & Deploy",
            Self::ViewportReplay => "Viewport & Replay",
            Self::FieldSimulation => "Simulation field",
            Self::Behaviors => "Behaviors",
        }
    }
}

/// Every configurable keyboard shortcut action in Ozton Hub.
#[derive(
    strum::EnumIter,
    strum::EnumMessage,
    Clone,
    Copy,
    Debug,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    Serialize,
    Deserialize,
)]
#[serde(rename_all = "snake_case")]
pub(crate) enum ShortcutAction {
    // Workspace
    #[strum(
        message = "Open Settings",
        detailed_message = "Open or close the Settings window."
    )]
    OpenSettings,
    #[strum(
        message = "Quick Actions",
        detailed_message = "Search workspace pages and commands."
    )]
    QuickActions,
    #[strum(
        message = "Command Palette",
        detailed_message = "Alternate shortcut for Quick Actions."
    )]
    CommandPalette,
    #[strum(
        message = "Open recordings",
        detailed_message = "Browse and open one or more binary telemetry logs."
    )]
    OpenRecording,
    #[strum(
        message = "Save Project",
        detailed_message = "Save robot settings and behavior profiles."
    )]
    SaveChanges,
    #[strum(
        message = "Close tab or project",
        detailed_message = "Close the active field tab or the current project."
    )]
    CloseTabOrProject,
    #[strum(
        message = "Quit",
        detailed_message = "Finish recordings and close Ozton Hub."
    )]
    Quit,
    #[strum(
        message = "Toggle terminal",
        detailed_message = "Show or hide the bottom output console."
    )]
    ToggleTerminal,
    #[strum(
        message = "Toggle inspector",
        detailed_message = "Show or hide the right-hand inspector sidebar."
    )]
    ToggleInspector,
    #[strum(
        message = "Inspect robot state",
        detailed_message = "Open the full Robot Inspector window."
    )]
    InspectRobot,
    #[strum(
        message = "Zoom in interface",
        detailed_message = "Increase interface scale by 10% (up to 200%)."
    )]
    UiZoomIn,
    #[strum(
        message = "Zoom out interface",
        detailed_message = "Decrease interface scale by 10% (down to 80%)."
    )]
    UiZoomOut,
    #[strum(
        message = "Reset interface zoom",
        detailed_message = "Reset interface scale back to 100%."
    )]
    UiZoomReset,
    // Deploy
    #[strum(
        message = "Build firmware",
        detailed_message = "Compile and stage a release artifact."
    )]
    BuildFirmware,
    #[strum(
        message = "Build & upload",
        detailed_message = "Transfer firmware to the active Brain slot."
    )]
    UploadFirmware,
    #[strum(
        message = "Build, upload & run",
        detailed_message = "Deploy and immediately start on the Brain."
    )]
    RunFirmware,
    #[strum(
        message = "Run recording",
        detailed_message = "Play or open a recording session."
    )]
    RunRecording,
    // Viewport & Replay
    #[strum(
        message = "Play / Pause replay",
        detailed_message = "Toggle playback for recordings, stopped sims, and logs."
    )]
    PlayPause,
    #[strum(
        message = "Seek backward",
        detailed_message = "Jump backward 5 seconds (hold Shift for 1 second)."
    )]
    SeekBack,
    #[strum(
        message = "Seek forward",
        detailed_message = "Jump forward 5 seconds (hold Shift for 1 second)."
    )]
    SeekForward,
    #[strum(
        message = "Step previous sample",
        detailed_message = "Pause and move to the previous logged timestamp."
    )]
    StepPrev,
    #[strum(
        message = "Step next sample",
        detailed_message = "Pause and move to the next logged timestamp."
    )]
    StepNext,
    #[strum(
        message = "Decrease playback speed",
        detailed_message = "Step playback speed down (0.25× to 4×)."
    )]
    SpeedSlower,
    #[strum(
        message = "Increase playback speed",
        detailed_message = "Step playback speed up (0.25× to 4×)."
    )]
    SpeedFaster,
    #[strum(
        message = "Jump to start",
        detailed_message = "Move the replay cursor to 00:00.00."
    )]
    JumpStart,
    #[strum(
        message = "Jump to end / live",
        detailed_message = "Skip to the end, or resume live tail when streaming."
    )]
    JumpEnd,
    #[strum(
        message = "Fit field in view",
        detailed_message = "Reframe the camera around the entire field or graph."
    )]
    FitView,
    #[strum(
        message = "Fullscreen simulation",
        detailed_message = "Toggle the active simulation and driver controls in fullscreen."
    )]
    FullscreenSimulation,
    #[strum(
        message = "Reset camera",
        detailed_message = "Restore default orthographic azimuth and pitch."
    )]
    ResetCamera,
    #[strum(
        message = "Select North loader",
        detailed_message = "Select the North loader for the active alliance."
    )]
    SelectNorthLoader,
    #[strum(
        message = "Select South loader",
        detailed_message = "Select the South loader for the active alliance."
    )]
    SelectSouthLoader,
    #[strum(
        message = "Toggle loader lift",
        detailed_message = "Raise or lower the selected loader."
    )]
    ToggleLoaderLift,
    #[strum(
        message = "Auto loader lift",
        detailed_message = "Restore automatic lift on the selected loader."
    )]
    AutoLoaderLift,
    #[strum(
        message = "Load selected item",
        detailed_message = "Drop the current plan at the selected loader."
    )]
    DropLoaderPlan,
    #[strum(
        message = "Cancel pending loads",
        detailed_message = "Cancel pending drops at the selected loader."
    )]
    CancelLoaderDrop,
    // Behaviors
    #[strum(
        message = "Undo",
        detailed_message = "Undo the last behavior graph edit."
    )]
    Undo,
    #[strum(
        message = "Redo",
        detailed_message = "Restore an undone behavior graph edit."
    )]
    Redo,
    #[strum(
        message = "Add to selection or graph",
        detailed_message = "Open the Add menu in Robot or Behaviors."
    )]
    AddNode,
    #[strum(
        message = "Duplicate behavior node",
        detailed_message = "Duplicate the selected behavior node."
    )]
    DuplicateNode,
    #[strum(
        message = "Delete behavior node",
        detailed_message = "Remove the selected behavior node."
    )]
    DeleteNode,
}

impl ShortcutAction {
    pub(crate) const fn group(self) -> ShortcutGroup {
        match self {
            Self::OpenSettings
            | Self::QuickActions
            | Self::CommandPalette
            | Self::OpenRecording
            | Self::SaveChanges
            | Self::CloseTabOrProject
            | Self::Quit
            | Self::ToggleTerminal
            | Self::ToggleInspector
            | Self::InspectRobot
            | Self::UiZoomIn
            | Self::UiZoomOut
            | Self::UiZoomReset
            | Self::AddNode => ShortcutGroup::Workspace,
            Self::BuildFirmware | Self::UploadFirmware | Self::RunFirmware | Self::RunRecording => {
                ShortcutGroup::Deploy
            }
            Self::PlayPause
            | Self::SeekBack
            | Self::SeekForward
            | Self::StepPrev
            | Self::StepNext
            | Self::SpeedSlower
            | Self::SpeedFaster
            | Self::JumpStart
            | Self::JumpEnd
            | Self::FullscreenSimulation
            | Self::FitView
            | Self::ResetCamera => ShortcutGroup::ViewportReplay,
            Self::SelectNorthLoader
            | Self::SelectSouthLoader
            | Self::ToggleLoaderLift
            | Self::AutoLoaderLift
            | Self::DropLoaderPlan
            | Self::CancelLoaderDrop => ShortcutGroup::FieldSimulation,
            Self::Undo | Self::Redo | Self::DuplicateNode | Self::DeleteNode => {
                ShortcutGroup::Behaviors
            }
        }
    }

    pub(crate) fn label(self) -> &'static str {
        self.get_message().expect("shortcut has a label")
    }

    pub(crate) fn description(self) -> &'static str {
        self.get_detailed_message().unwrap_or_else(|| self.label())
    }

    pub(crate) fn default_combo(self) -> KeyCombo {
        match self {
            // Workspace
            Self::OpenSettings => KeyCombo::new(true, false, false, ","),
            Self::QuickActions => KeyCombo::new(false, false, false, "f1"),
            Self::CommandPalette => KeyCombo::new(true, false, false, "k"),
            Self::OpenRecording => KeyCombo::new(true, false, false, "o"),
            Self::SaveChanges => KeyCombo::new(true, false, false, "s"),
            Self::CloseTabOrProject => KeyCombo::new(true, false, false, "w"),
            Self::Quit => KeyCombo::new(true, false, false, "q"),
            Self::ToggleTerminal => KeyCombo::new(true, false, false, "`"),
            Self::ToggleInspector => KeyCombo::new(true, false, false, "b"),
            Self::InspectRobot => KeyCombo::new(false, false, false, "f12"),
            Self::UiZoomIn => KeyCombo::new(true, false, false, "="),
            Self::UiZoomOut => KeyCombo::new(true, false, false, "-"),
            Self::UiZoomReset => KeyCombo::new(true, false, false, "0"),
            // Deploy
            Self::BuildFirmware => KeyCombo::new(true, true, false, "b"),
            Self::UploadFirmware => KeyCombo::new(true, true, false, "u"),
            Self::RunFirmware => KeyCombo::new(true, true, false, "r"),
            Self::RunRecording => KeyCombo::new(false, false, false, "f5"),
            // Viewport & Replay
            Self::PlayPause => KeyCombo::new(false, false, false, "space"),
            Self::SeekBack => KeyCombo::new(false, false, false, "j"),
            Self::SeekForward => KeyCombo::new(false, false, false, "l"),
            Self::StepPrev => KeyCombo::new(false, false, false, ","),
            Self::StepNext => KeyCombo::new(false, false, false, "."),
            Self::SpeedSlower => KeyCombo::new(false, false, false, "["),
            Self::SpeedFaster => KeyCombo::new(false, false, false, "]"),
            Self::JumpStart => KeyCombo::new(false, false, false, "0"),
            Self::JumpEnd => KeyCombo::new(false, false, false, "end"),
            Self::FullscreenSimulation => KeyCombo::new(false, false, false, "f11"),
            Self::FitView => KeyCombo::new(false, false, false, "f"),
            Self::ResetCamera => KeyCombo::new(false, false, false, "home"),
            Self::CancelLoaderDrop => KeyCombo::new(false, true, false, "g"),
            Self::DropLoaderPlan => KeyCombo::new(false, false, false, "g"),
            Self::AutoLoaderLift => KeyCombo::new(false, false, false, "t"),
            Self::ToggleLoaderLift => KeyCombo::new(false, false, false, "r"),
            Self::SelectSouthLoader => KeyCombo::new(false, false, false, "2"),
            Self::SelectNorthLoader => KeyCombo::new(false, false, false, "1"),
            // Behaviors
            Self::Undo => KeyCombo::new(true, false, false, "z"),
            Self::Redo => KeyCombo::new(true, true, false, "z"),
            Self::AddNode => KeyCombo::new(false, true, false, "a"),
            Self::DuplicateNode => KeyCombo::new(false, true, false, "d"),
            Self::DeleteNode => KeyCombo::new(false, false, false, "delete"),
        }
    }
}
