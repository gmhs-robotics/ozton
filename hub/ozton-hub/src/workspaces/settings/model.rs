//! Settings sections, navigation groups, and fuzzy/ranked search index
//! ported from T3 Code's `settingsSearch.ts`.

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub(crate) enum SettingsSection {
    #[default]
    General,
    Appearance,
    Workspace,
    Viewport,
    Keybindings,
    Firmware,
    Companion,
    Agent,
    Recordings,
    About,
    Diagnostics,
}

impl SettingsSection {
    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::General => "General",
            Self::Appearance => "Appearance",
            Self::Workspace => "Workspace",
            Self::Viewport => "Viewport & 3D",
            Self::Keybindings => "Keybindings",
            Self::Firmware => "Firmware & Deploy",
            Self::Companion => "Companion & Phone",
            Self::Agent => "Agent & MCP",
            Self::Recordings => "Recordings",
            Self::About => "About",
            Self::Diagnostics => "Diagnostics",
        }
    }

    pub(crate) const fn icon(self) -> &'static str {
        match self {
            Self::General => "sliders",
            Self::Appearance => "palette",
            Self::Workspace => "layout",
            Self::Viewport => "cad",
            Self::Keybindings => "keyboard",
            Self::Firmware => "chip",
            Self::Companion => "phone",
            Self::Agent => "plug",
            Self::Recordings => "record",
            Self::About => "info",
            Self::Diagnostics => "pulse",
        }
    }

    pub(crate) const fn shows_restore_defaults(self) -> bool {
        matches!(
            self,
            Self::General
                | Self::Appearance
                | Self::Workspace
                | Self::Viewport
                | Self::Keybindings
                | Self::Firmware
        )
    }
}

pub(crate) struct NavGroup {
    pub(crate) heading: Option<&'static str>,
    pub(crate) sections: &'static [SettingsSection],
}

pub(crate) const NAV_GROUPS: &[NavGroup] = &[
    NavGroup {
        heading: None,
        sections: &[
            SettingsSection::General,
            SettingsSection::Appearance,
            SettingsSection::Workspace,
            SettingsSection::Viewport,
            SettingsSection::Keybindings,
        ],
    },
    NavGroup {
        heading: Some("Robot & Tools"),
        sections: &[
            SettingsSection::Firmware,
            SettingsSection::Companion,
            SettingsSection::Agent,
            SettingsSection::Recordings,
        ],
    },
    NavGroup {
        heading: Some("System"),
        sections: &[SettingsSection::About, SettingsSection::Diagnostics],
    },
];

#[derive(Clone, Copy)]
pub(crate) struct SearchItem {
    pub(crate) id: &'static str,
    pub(crate) section: SettingsSection,
    pub(crate) title: &'static str,
    pub(crate) keywords: &'static str,
}

pub(crate) const SEARCH_ITEMS: &[SearchItem] = &[
    // General
    SearchItem {
        id: "reopen-last-project",
        section: SettingsSection::General,
        title: "Reopen last project on launch",
        keywords: "startup launch project remember open automatic",
    },
    SearchItem {
        id: "project-sdk",
        section: SettingsSection::Firmware,
        title: "Project SDK",
        keywords: "ozton package version update dependencies firmware",
    },
    SearchItem {
        id: "recent-projects",
        section: SettingsSection::General,
        title: "Recent projects",
        keywords: "history clear recent folder list",
    },
    SearchItem {
        id: "ui-scale",
        section: SettingsSection::General,
        title: "Interface scale",
        keywords: "zoom font size dpi scaling percentage",
    },
    SearchItem {
        id: "quick-color-scheme",
        section: SettingsSection::General,
        title: "Color scheme",
        keywords: "dark light system mode theme",
    },
    SearchItem {
        id: "toggle-inspector",
        section: SettingsSection::General,
        title: "Inspector sidebar",
        keywords: "panel drawer side right inspector visibility",
    },
    SearchItem {
        id: "toggle-terminal",
        section: SettingsSection::General,
        title: "Terminal panel",
        keywords: "output console shell logs bottom drawer",
    },
    SearchItem {
        id: "storage-prefs",
        section: SettingsSection::General,
        title: "Preferences file",
        keywords: "settings.json config path folder storage",
    },
    // Appearance
    SearchItem {
        id: "appearance-scheme",
        section: SettingsSection::Appearance,
        title: "Color scheme",
        keywords: "system light dark mode appearance",
    },
    SearchItem {
        id: "appearance-themes",
        section: SettingsSection::Appearance,
        title: "Themes & variants",
        keywords: "toml catppuccin ozton latte frappe macchiato mocha custom import create export",
    },
    SearchItem {
        id: "appearance-accent",
        section: SettingsSection::Appearance,
        title: "Accent color",
        keywords: "override gold cyan push back orange high stakes lime highlight",
    },
    SearchItem {
        id: "storage-themes",
        section: SettingsSection::Appearance,
        title: "User themes folder",
        keywords: "toml themes directory custom path storage",
    },
    // Workspace
    SearchItem {
        id: "nav-width",
        section: SettingsSection::Workspace,
        title: "Navigator sidebar width",
        keywords: "left sidebar width pixels layout resize",
    },
    SearchItem {
        id: "inspector-width",
        section: SettingsSection::Workspace,
        title: "Field inspector width",
        keywords: "right sidebar inspector width field layout",
    },
    SearchItem {
        id: "robot-inspector-width",
        section: SettingsSection::Workspace,
        title: "Robot inspector width",
        keywords: "robot setup inspector width layout",
    },
    SearchItem {
        id: "terminal-height",
        section: SettingsSection::Workspace,
        title: "Terminal panel height",
        keywords: "console output drawer height pixels",
    },
    SearchItem {
        id: "split-ratio",
        section: SettingsSection::Workspace,
        title: "Split viewport ratio",
        keywords: "split screen dual field pane proportion",
    },
    SearchItem {
        id: "reset-layout",
        section: SettingsSection::Workspace,
        title: "Reset panel sizes",
        keywords: "restore default layout widths heights",
    },
    SearchItem {
        id: "storage-project",
        section: SettingsSection::Workspace,
        title: "Active project folder",
        keywords: "project root directory path storage",
    },
    // Viewport & 3D
    SearchItem {
        id: "viewport-projection",
        section: SettingsSection::Viewport,
        title: "Default camera projection",
        keywords: "orthographic perspective 3d camera lens",
    },
    SearchItem {
        id: "viewport-preview-field",
        section: SettingsSection::Viewport,
        title: "Show field in Robot preview",
        keywords: "robot preview floor perimeter walls",
    },
    SearchItem {
        id: "viewport-quality",
        section: SettingsSection::Viewport,
        title: "High quality lighting",
        keywords: "render quality soft shadows highlights studio materials gpu",
    },
    SearchItem {
        id: "viewport-detail",
        section: SettingsSection::Viewport,
        title: "Surface detail",
        keywords: "textures metal grain foam shader render quality",
    },
    SearchItem {
        id: "viewport-reflections",
        section: SettingsSection::Viewport,
        title: "Reflections",
        keywords: "specular reflections lighting render quality",
    },
    SearchItem {
        id: "viewport-shadows",
        section: SettingsSection::Viewport,
        title: "Shadows",
        keywords: "directional shadow map lighting grounding render quality",
    },
    SearchItem {
        id: "viewport-full-cad",
        section: SettingsSection::Viewport,
        title: "Full CAD geometry",
        keywords: "lod mesh high detail geometry performance",
    },
    SearchItem {
        id: "viewport-stats",
        section: SettingsSection::Viewport,
        title: "Render statistics",
        keywords: "fps frame time diagnostics hud overlay",
    },
    // Keybindings
    SearchItem {
        id: "keybindings-list",
        section: SettingsSection::Keybindings,
        title: "Keyboard shortcuts",
        keywords: "hotkeys keymap controls f1 ctrl shift b u r zoom edit rebind camera orbit pan",
    },
    // Firmware & Deploy
    SearchItem {
        id: "firmware-slot",
        section: SettingsSection::Firmware,
        title: "Default Brain slot",
        keywords: "v5 brain slot 1 2 3 4 5 6 7 8 upload deploy",
    },
    SearchItem {
        id: "firmware-logging",
        section: SettingsSection::Firmware,
        title: "Diagnostic logging profile",
        keywords: "logging feature sd card usb telemetry build",
    },
    SearchItem {
        id: "firmware-cold",
        section: SettingsSection::Firmware,
        title: "Refresh differential upload base",
        keywords: "cold upload full binary transfer",
    },
    // Companion & Phone
    SearchItem {
        id: "companion-listener",
        section: SettingsSection::Companion,
        title: "iPhone companion listener",
        keywords: "phone camera ios qr pairing https wifi tether tailscale",
    },
    // Agent & MCP
    SearchItem {
        id: "agent-mcp",
        section: SettingsSection::Agent,
        title: "Local MCP server",
        keywords: "ozton-cli mcp json-rpc stdio ai agent claude codex",
    },
    SearchItem {
        id: "agent-ipc",
        section: SettingsSection::Agent,
        title: "Workspace IPC bridge",
        keywords: "ipc workspace_state hub server socket",
    },
    // Recordings
    SearchItem {
        id: "recordings-library",
        section: SettingsSection::Recordings,
        title: "Recordings library & storage",
        keywords: "runs log files import open delete cleanup folder storage path",
    },
    // About
    SearchItem {
        id: "about-version",
        section: SettingsSection::About,
        title: "Version & environment",
        keywords: "version os architecture gpui license ozton",
    },
    // Diagnostics
    SearchItem {
        id: "storage-journal",
        section: SettingsSection::Diagnostics,
        title: "Diagnostics journal",
        keywords: "log file crash report path folder storage",
    },
    SearchItem {
        id: "diagnostics-journal",
        section: SettingsSection::Diagnostics,
        title: "Live hub journal",
        keywords: "logs errors warnings trace debug console export filter search",
    },
];

/// Filters and ranks settings items by match quality (exact > prefix > substring > token/keyword).
pub(crate) fn search_settings(query: &str) -> Vec<&'static SearchItem> {
    let trimmed = query.trim().to_lowercase();
    if trimmed.is_empty() {
        return Vec::new();
    }
    let tokens: Vec<&str> = trimmed.split_whitespace().collect();
    let mut scored: Vec<(u8, usize, &'static SearchItem)> = SEARCH_ITEMS
        .iter()
        .enumerate()
        .filter_map(|(idx, item)| {
            let title = item.title.to_lowercase();
            let section = item.section.label().to_lowercase();
            let haystack = format!("{title} {section} {}", item.keywords);
            if !tokens.iter().all(|t| haystack.contains(t)) {
                return None;
            }
            let rank = if title == trimmed {
                0
            } else if title.starts_with(&trimmed) {
                1
            } else if title.contains(&trimmed) {
                2
            } else if section.starts_with(&trimmed) {
                3
            } else {
                4
            };
            Some((rank, idx, item))
        })
        .collect();
    scored.sort_by_key(|(rank, idx, _)| (*rank, *idx));
    scored.into_iter().map(|(_, _, item)| item).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn search_ranks_title_matches_and_supports_multi_token_queries() {
        assert!(search_settings("").is_empty());
        assert!(search_settings("   ").is_empty());

        let scale = search_settings("scale");
        assert_eq!(scale.first().map(|i| i.id), Some("ui-scale"));

        let catppuccin = search_settings("catppuccin");
        assert_eq!(
            catppuccin.first().map(|i| i.section),
            Some(SettingsSection::Appearance)
        );

        let multi = search_settings("brain slot");
        assert_eq!(multi.first().map(|i| i.id), Some("firmware-slot"));

        let recordings = search_settings("recordings");
        assert_eq!(
            recordings.first().map(|i| i.section),
            Some(SettingsSection::Recordings)
        );

        let prefs = search_settings("settings.json");
        assert_eq!(
            prefs.first().map(|i| i.section),
            Some(SettingsSection::General)
        );

        assert!(search_settings("zzzz-nonexistent-setting").is_empty());
    }

    #[test]
    fn diagnostics_is_last_section_in_sidebar() {
        let last_section = NAV_GROUPS
            .last()
            .and_then(|group| group.sections.last())
            .copied();
        assert_eq!(last_section, Some(SettingsSection::Diagnostics));
    }
}
