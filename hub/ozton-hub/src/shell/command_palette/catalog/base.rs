use super::{Command, Group, Hub, PaletteItem};
use crate::{
    app::commands::Action, shell::Page, theme::ColorScheme, workspaces::settings::SettingsSection,
};

pub(super) fn build_items(hub: &Hub) -> Vec<PaletteItem> {
    let m = &hub.model;
    let slot = m.deployment.target_slot();
    let build_blocked = m.build_blocked();
    let pipe_blocked = m.pipeline_blocked();
    let slot_blocked = m.slot_port().err();
    let scheme = m.prefs.scheme();

    vec![
        // Navigation
        PaletteItem {
            group: Group::Navigate,
            glyph: "robot",
            title: if m.project.is_some() {
                "Go to Robot"
            } else {
                "Project launcher"
            }
            .into(),
            subtitle: m
                .project
                .as_ref()
                .map(|_| "Geometry, hardware devices, sensor mounts".into()),
            command: Command::Navigate(Page::Robot),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "field",
            title: "Go to Field".into(),
            subtitle: Some("Live USB, camera, simulation, and replay".into()),
            command: Command::Navigate(Page::Field),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "nodes",
            title: "Go to Behaviors".into(),
            subtitle: Some("Edit simulated teammate profiles and route assignments".into()),
            command: Command::Navigate(Page::Behaviors),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "pulse",
            title: "Go to Calibration".into(),
            subtitle: Some("Fit simulation and firmware settings from paired OZLOG runs".into()),
            command: Command::Navigate(Page::Calibration),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "record",
            title: "Manage Recordings".into(),
            subtitle: Some("Browse, import, and clean up telemetry logs in Settings".into()),
            command: Command::OpenSettings(SettingsSection::Recordings),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "chip",
            title: "Go to Firmware".into(),
            subtitle: Some("Brain slots, build profiles, and staged artifacts".into()),
            command: Command::Navigate(Page::Deploy),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "gear",
            title: "Open Settings".into(),
            subtitle: Some("General, appearance, workspace, 3D, firmware, MCP".into()),
            command: Command::OpenSettings(SettingsSection::General),
        },
        // Firmware & Brain
        PaletteItem {
            group: Group::Firmware,
            glyph: "build",
            title: "Build and stage firmware".into(),
            subtitle: build_blocked
                .map(str::to_owned)
                .or_else(|| Some(format!("Target Slot {slot}"))),
            command: Command::Action(Action::Build),
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "upload",
            title: format!("Build and upload to Brain slot {slot}"),
            subtitle: pipe_blocked.map(str::to_owned),
            command: Command::UploadFirmware,
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "play",
            title: format!(
                "Build, upload and {} on slot {slot}",
                m.prefs.run_mode.label()
            ),
            subtitle: m.run_blocked(m.prefs.run_mode).map(str::to_owned),
            command: Command::RunFirmware,
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "play",
            title: format!("Run Brain Slot {slot}"),
            subtitle: slot_blocked.map(|err| err.to_string()),
            command: Command::RunBrainSlot,
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "stop",
            title: format!("Stop Brain Slot {slot}"),
            subtitle: slot_blocked.map(|err| err.to_string()),
            command: Command::StopBrainSlot,
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "refresh",
            title: "Refresh connected V5 devices".into(),
            subtitle: Some("Re-scan USB ports, Brain slots, and batteries".into()),
            command: Command::RefreshV5,
        },
        // Project & Workspace
        PaletteItem {
            group: Group::Project,
            glyph: "plus",
            title: "New robot project…".into(),
            subtitle: None,
            command: Command::Action(Action::New),
        },
        PaletteItem {
            group: Group::Project,
            glyph: "folder",
            title: "Open project folder…".into(),
            subtitle: None,
            command: Command::Action(Action::Open),
        },
        PaletteItem {
            group: Group::Project,
            glyph: "link",
            title: "Clone from GitHub…".into(),
            subtitle: None,
            command: Command::CloneGitHub,
        },
        PaletteItem {
            group: Group::Robot,
            glyph: "sim",
            title: "Set up simulation".into(),
            subtitle: Some("Open a simulation for the current robot".into()),
            command: Command::SetupSimulation,
        },
        PaletteItem {
            group: Group::Project,
            glyph: "terminal",
            title: "Toggle Terminal panel".into(),
            subtitle: None,
            command: Command::ToggleTerminal,
        },
        // Recordings
        PaletteItem {
            group: Group::Recordings,
            glyph: "record",
            title: "Open recordings…".into(),
            subtitle: Some("Select one or more .log files as separate sessions".into()),
            command: Command::Action(Action::OpenRecording),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "plus",
            title: "Import recordings…".into(),
            subtitle: None,
            command: Command::Action(Action::Import),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "compare",
            title: "Compare recordings…".into(),
            subtitle: None,
            command: Command::CompareRecordings,
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "play",
            title: "Play / Run recording".into(),
            subtitle: None,
            command: Command::Action(Action::Run),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "export",
            title: "Render MP4 in Blender…".into(),
            subtitle: Some("Export full run as .blend".into()),
            command: Command::ExportBlender(None),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "export",
            title: "Export run report…".into(),
            subtitle: None,
            command: Command::Action(Action::Export),
        },
        // Appearance
        PaletteItem {
            group: Group::Appearance,
            glyph: "moon",
            title: "Switch to Dark theme".into(),
            subtitle: (scheme == ColorScheme::Dark).then(|| "Active".into()),
            command: Command::SetColorScheme(ColorScheme::Dark),
        },
        PaletteItem {
            group: Group::Appearance,
            glyph: "sun",
            title: "Switch to Light theme".into(),
            subtitle: (scheme == ColorScheme::Light).then(|| "Active".into()),
            command: Command::SetColorScheme(ColorScheme::Light),
        },
        PaletteItem {
            group: Group::Appearance,
            glyph: "display",
            title: "Follow System appearance".into(),
            subtitle: (scheme == ColorScheme::System).then(|| "Active".into()),
            command: Command::SetColorScheme(ColorScheme::System),
        },
        PaletteItem {
            group: Group::Appearance,
            glyph: "refresh",
            title: "Reset UI scale to 100%".into(),
            subtitle: None,
            command: Command::ResetScale,
        },
    ]
}
