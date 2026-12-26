//! Typed, user-editable keyboard shortcut bindings persisted inside [`crate::app::preferences::Preferences`].

use std::{collections::BTreeMap, fmt, str::FromStr};

use gpui::Keystroke;
use serde::{Deserialize, Deserializer, Serialize, Serializer};

#[cfg(test)]
mod tests;

/// Logical category used to group shortcuts in Settings → Keybindings.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub(crate) enum ShortcutGroup {
    Workspace,
    Deploy,
    ViewportReplay,
    FieldSimulation,
    Behaviors,
}

impl ShortcutGroup {
    pub(crate) const ALL: [Self; 5] = [
        Self::Workspace,
        Self::Deploy,
        Self::ViewportReplay,
        Self::FieldSimulation,
        Self::Behaviors,
    ];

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
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub(crate) enum ShortcutAction {
    // Workspace
    OpenSettings,
    QuickActions,
    CommandPalette,
    OpenRecording,
    SaveChanges,
    CloseTabOrProject,
    Quit,
    ToggleTerminal,
    ToggleInspector,
    InspectRobot,
    UiZoomIn,
    UiZoomOut,
    UiZoomReset,
    // Deploy
    BuildFirmware,
    UploadFirmware,
    RunFirmware,
    RunRecording,
    // Viewport & Replay
    PlayPause,
    SeekBack,
    SeekForward,
    StepPrev,
    StepNext,
    SpeedSlower,
    SpeedFaster,
    JumpStart,
    JumpEnd,
    FitView,
    ResetCamera,
    SelectNorthLoader,
    SelectSouthLoader,
    ToggleLoaderLift,
    AutoLoaderLift,
    DropLoaderPlan,
    CancelLoaderDrop,
    // Behaviors
    Undo,
    Redo,
    AddNode,
    DuplicateNode,
    DeleteNode,
}

impl ShortcutAction {
    pub(crate) const ALL: [Self; 39] = [
        // Workspace
        Self::OpenSettings,
        Self::QuickActions,
        Self::CommandPalette,
        Self::OpenRecording,
        Self::SaveChanges,
        Self::CloseTabOrProject,
        Self::Quit,
        Self::ToggleTerminal,
        Self::ToggleInspector,
        Self::InspectRobot,
        Self::UiZoomIn,
        Self::UiZoomOut,
        Self::UiZoomReset,
        // Deploy
        Self::BuildFirmware,
        Self::UploadFirmware,
        Self::RunFirmware,
        Self::RunRecording,
        // Viewport & Replay
        Self::PlayPause,
        Self::SeekBack,
        Self::SeekForward,
        Self::StepPrev,
        Self::StepNext,
        Self::SpeedSlower,
        Self::SpeedFaster,
        Self::JumpStart,
        Self::JumpEnd,
        Self::FitView,
        Self::ResetCamera,
        Self::SelectNorthLoader,
        Self::SelectSouthLoader,
        Self::ToggleLoaderLift,
        Self::AutoLoaderLift,
        Self::DropLoaderPlan,
        Self::CancelLoaderDrop,
        // Behaviors
        Self::Undo,
        Self::Redo,
        Self::AddNode,
        Self::DuplicateNode,
        Self::DeleteNode,
    ];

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
            | Self::UiZoomReset => ShortcutGroup::Workspace,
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
            | Self::FitView
            | Self::ResetCamera => ShortcutGroup::ViewportReplay,
            Self::SelectNorthLoader
            | Self::SelectSouthLoader
            | Self::ToggleLoaderLift
            | Self::AutoLoaderLift
            | Self::DropLoaderPlan
            | Self::CancelLoaderDrop => ShortcutGroup::FieldSimulation,
            Self::Undo | Self::Redo | Self::AddNode | Self::DuplicateNode | Self::DeleteNode => {
                ShortcutGroup::Behaviors
            }
        }
    }

    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::OpenSettings => "Open Settings",
            Self::QuickActions => "Quick Actions",
            Self::CommandPalette => "Command Palette",
            Self::OpenRecording => "Open recording",
            Self::SaveChanges => "Save changes",
            Self::CloseTabOrProject => "Close tab or project",
            Self::Quit => "Quit",
            Self::ToggleTerminal => "Toggle terminal",
            Self::ToggleInspector => "Toggle inspector",
            Self::InspectRobot => "Inspect robot state",
            Self::UiZoomIn => "Zoom in interface",
            Self::UiZoomOut => "Zoom out interface",
            Self::UiZoomReset => "Reset interface zoom",
            Self::BuildFirmware => "Build firmware",
            Self::UploadFirmware => "Build & upload",
            Self::RunFirmware => "Build, upload & run",
            Self::RunRecording => "Run recording",
            Self::PlayPause => "Play / Pause replay",
            Self::SeekBack => "Seek backward",
            Self::SeekForward => "Seek forward",
            Self::StepPrev => "Step previous sample",
            Self::StepNext => "Step next sample",
            Self::SpeedSlower => "Decrease playback speed",
            Self::SpeedFaster => "Increase playback speed",
            Self::JumpStart => "Jump to start",
            Self::JumpEnd => "Jump to end / live",
            Self::FitView => "Fit field in view",
            Self::ResetCamera => "Reset camera",
            Self::CancelLoaderDrop => "Cancel pending loads",
            Self::DropLoaderPlan => "Load selected item",
            Self::AutoLoaderLift => "Auto loader lift",
            Self::ToggleLoaderLift => "Toggle loader lift",
            Self::SelectSouthLoader => "Select South loader",
            Self::SelectNorthLoader => "Select North loader",
            Self::Undo => "Undo",
            Self::Redo => "Redo",
            Self::AddNode => "Add behavior node",
            Self::DuplicateNode => "Duplicate behavior node",
            Self::DeleteNode => "Delete behavior node",
        }
    }

    pub(crate) const fn description(self) -> &'static str {
        match self {
            Self::OpenSettings => "Open or close the Settings window.",
            Self::QuickActions => "Search workspace pages and commands.",
            Self::CommandPalette => "Alternate shortcut for Quick Actions.",
            Self::OpenRecording => "Browse and open a binary telemetry log.",
            Self::SaveChanges => "Save robot settings and behavior profiles.",
            Self::CloseTabOrProject => "Close the active field tab or the current project.",
            Self::Quit => "Finish recordings and close Ozton Hub.",
            Self::ToggleTerminal => "Show or hide the bottom output console.",
            Self::ToggleInspector => "Show or hide the right-hand inspector sidebar.",
            Self::InspectRobot => "Open the full Robot Inspector window.",
            Self::UiZoomIn => "Increase interface scale by 10% (up to 200%).",
            Self::UiZoomOut => "Decrease interface scale by 10% (down to 80%).",
            Self::UiZoomReset => "Reset interface scale back to 100%.",
            Self::BuildFirmware => "Compile and stage a release artifact.",
            Self::UploadFirmware => "Transfer firmware to the active Brain slot.",
            Self::RunFirmware => "Deploy and immediately start on the Brain.",
            Self::RunRecording => "Play or open a recording session.",
            Self::PlayPause => "Toggle playback for recordings, stopped sims, and logs.",
            Self::SeekBack => "Jump backward 5 seconds (hold Shift for 1 second).",
            Self::SeekForward => "Jump forward 5 seconds (hold Shift for 1 second).",
            Self::StepPrev => "Pause and move to the previous logged timestamp.",
            Self::StepNext => "Pause and move to the next logged timestamp.",
            Self::SpeedSlower => "Step playback speed down (0.25× to 4×).",
            Self::SpeedFaster => "Step playback speed up (0.25× to 4×).",
            Self::JumpStart => "Move the replay cursor to 00:00.00.",
            Self::JumpEnd => "Skip to the end, or resume live tail when streaming.",
            Self::FitView => "Reframe the camera around the entire field or graph.",
            Self::ResetCamera => "Restore default orthographic azimuth and pitch.",
            Self::CancelLoaderDrop => "Cancel pending drops at the selected loader.",
            Self::DropLoaderPlan => "Drop the current plan at the selected loader.",
            Self::AutoLoaderLift => "Restore automatic lift on the selected loader.",
            Self::ToggleLoaderLift => "Raise or lower the selected loader.",
            Self::SelectSouthLoader => "Select the South loader for the active alliance.",
            Self::SelectNorthLoader => "Select the North loader for the active alliance.",
            Self::Undo => "Undo the last behavior graph edit.",
            Self::Redo => "Restore an undone behavior graph edit.",
            Self::AddNode => "Open the add-node menu in Behaviors.",
            Self::DuplicateNode => "Duplicate the selected behavior node.",
            Self::DeleteNode => "Remove the selected behavior node.",
        }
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

/// Normalized key chord (`Ctrl`/`Cmd`, `Shift`, `Alt` + key).
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub(crate) struct KeyCombo {
    pub(crate) primary: bool,
    pub(crate) shift: bool,
    pub(crate) alt: bool,
    pub(crate) key: String,
}

impl KeyCombo {
    pub(crate) fn new(primary: bool, shift: bool, alt: bool, key: impl Into<String>) -> Self {
        Self {
            primary,
            shift,
            alt,
            key: normalize_key(&key.into()),
        }
    }

    pub(crate) fn has_modifier(&self) -> bool {
        self.primary || self.alt
    }

    pub(crate) fn with_shift(&self) -> Self {
        Self {
            primary: self.primary,
            shift: true,
            alt: self.alt,
            key: self.key.clone(),
        }
    }

    /// Parses a human-readable chord like `"Ctrl+Shift+B"`, `"Ctrl+="`, `"Ctrl++"`, or `"Space"`.
    pub(crate) fn parse(input: &str) -> Result<Self, String> {
        let tokens = crate::ui::parse_shortcut(input);
        if tokens.is_empty() {
            return Err("Shortcut cannot be empty".to_owned());
        }

        let mut primary = false;
        let mut shift = false;
        let mut alt = false;
        let mut key: Option<String> = None;

        for (idx, token) in tokens.iter().enumerate() {
            let is_last = idx + 1 == tokens.len();
            let lower = token.to_ascii_lowercase();
            match lower.as_str() {
                "ctrl" | "control" | "cmd" | "command" | "meta" | "super" | "primary"
                    if !is_last =>
                {
                    primary = true;
                }
                "shift" if !is_last => {
                    shift = true;
                }
                "alt" | "option" | "opt" if !is_last => {
                    alt = true;
                }
                _ if is_last => {
                    let normalized = normalize_key(token);
                    if normalized.is_empty() || is_modifier_key(&normalized) {
                        return Err(format!("Invalid key in shortcut: {input}"));
                    }
                    key = Some(normalized);
                }
                _ => {
                    return Err(format!("Unknown modifier '{token}' in shortcut: {input}"));
                }
            }
        }

        let Some(key) = key else {
            return Err(format!("Missing key in shortcut: {input}"));
        };

        Ok(Self {
            primary,
            shift,
            alt,
            key,
        })
    }

    /// Converts a live GPUI [`Keystroke`] into a bindable [`KeyCombo`], ignoring pure modifier
    /// keys and `Escape` (reserved for canceling capture mode).
    pub(crate) fn from_keystroke(stroke: &Keystroke) -> Option<Self> {
        let mut key = normalize_key(&stroke.key);
        if key.is_empty() || is_modifier_key(&key) || key == "escape" {
            return None;
        }
        let primary = stroke.modifiers.control || stroke.modifiers.platform;
        let mut shift = stroke.modifiers.shift;
        let alt = stroke.modifiers.alt;

        // On standard keyboards, Shift+= produces '+' and Shift+- produces '_'.
        if shift && (key == "+" || (primary && stroke.key_char.as_deref() == Some("+"))) {
            key = "+".to_owned();
            shift = false;
        } else if shift && (key == "_" || (primary && stroke.key_char.as_deref() == Some("_"))) {
            key = "-".to_owned();
            shift = false;
        }

        Some(Self {
            primary,
            shift,
            alt,
            key,
        })
    }

    /// Checks whether `stroke` activates this binding, handling `=`/`+` equivalence for
    /// `Ctrl+=` / `Ctrl++` and `-`/`_` equivalence for `Ctrl+-`.
    pub(crate) fn matches(&self, stroke: &Keystroke) -> bool {
        let stroke_primary = stroke.modifiers.control || stroke.modifiers.platform;
        if self.primary != stroke_primary || self.alt != stroke.modifiers.alt {
            return false;
        }

        let stroke_key = normalize_key(&stroke.key);
        let key_char = stroke.key_char.as_deref();

        if is_plus_or_equals(&self.key) {
            let key_ok = is_plus_or_equals(&stroke_key) || key_char.is_some_and(is_plus_or_equals);
            let shift_ok = !self.shift || stroke.modifiers.shift;
            return key_ok && shift_ok;
        }

        if is_minus_or_underscore(&self.key) {
            let key_ok =
                is_minus_or_underscore(&stroke_key) || key_char.is_some_and(is_minus_or_underscore);
            let shift_ok = !self.shift || stroke.modifiers.shift;
            return key_ok && shift_ok;
        }

        self.shift == stroke.modifiers.shift && self.key == stroke_key
    }

    /// Returns `true` when two bindings would match the same keystrokes.
    pub(crate) fn conflicts_with(&self, other: &Self) -> bool {
        if self.primary != other.primary || self.alt != other.alt {
            return false;
        }
        if is_plus_or_equals(&self.key) && is_plus_or_equals(&other.key) {
            return true;
        }
        if is_minus_or_underscore(&self.key) && is_minus_or_underscore(&other.key) {
            return true;
        }
        self.shift == other.shift && self.key == other.key
    }

    /// Human-readable shortcut string compatible with [`crate::ui::KbdGroup::from_shortcut`].
    pub(crate) fn display_string(&self) -> String {
        let mut parts: Vec<String> = Vec::with_capacity(4);
        if self.primary {
            parts.push("Ctrl".to_owned());
        }
        if self.shift {
            parts.push("Shift".to_owned());
        }
        if self.alt {
            parts.push("Alt".to_owned());
        }
        parts.push(display_key(&self.key));
        parts.join("+")
    }
}

impl fmt::Display for KeyCombo {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.display_string())
    }
}

impl FromStr for KeyCombo {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::parse(s)
    }
}

impl Serialize for KeyCombo {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&self.display_string())
    }
}

impl<'de> Deserialize<'de> for KeyCombo {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let raw = String::deserialize(deserializer)?;
        Self::parse(&raw).map_err(serde::de::Error::custom)
    }
}

/// Complete map of [`ShortcutAction`] to [`KeyCombo`], persisted in `settings.json`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct Keybindings {
    bindings: BTreeMap<ShortcutAction, KeyCombo>,
}

impl Default for Keybindings {
    fn default() -> Self {
        let bindings = ShortcutAction::ALL
            .into_iter()
            .map(|action| (action, action.default_combo()))
            .collect();
        Self { bindings }
    }
}

impl Keybindings {
    #[allow(dead_code)]
    pub(crate) fn bindings(&self) -> &BTreeMap<ShortcutAction, KeyCombo> {
        &self.bindings
    }

    pub(crate) fn get(&self, action: ShortcutAction) -> KeyCombo {
        self.bindings
            .get(&action)
            .cloned()
            .unwrap_or_else(|| action.default_combo())
    }

    #[allow(dead_code)]
    pub(crate) fn display_for(&self, action: ShortcutAction) -> String {
        self.get(action).display_string()
    }

    pub(crate) fn matches(&self, action: ShortcutAction, stroke: &Keystroke) -> bool {
        self.get(action).matches(stroke)
    }

    pub(crate) fn set(&mut self, action: ShortcutAction, combo: KeyCombo) {
        self.bindings.insert(action, combo);
    }

    /// Assigns `combo` to `action`, swapping any single conflicting action to `action`'s previous
    /// binding (or resetting additional conflicts to default) so no duplicate bindings remain.
    pub(crate) fn reassign(
        &mut self,
        action: ShortcutAction,
        combo: KeyCombo,
    ) -> Vec<ShortcutAction> {
        let conflicts = self.conflicts_for(action, &combo);
        let previous = self.get(action);
        self.bindings.insert(action, combo.clone());

        let mut swapped = false;
        for &other in &conflicts {
            if !swapped && !previous.conflicts_with(&combo) {
                self.bindings.insert(other, previous.clone());
                swapped = true;
            } else {
                let default_combo = other.default_combo();
                if !default_combo.conflicts_with(&combo) {
                    self.bindings.insert(other, default_combo);
                }
            }
        }
        conflicts
    }

    pub(crate) fn reset(&mut self, action: ShortcutAction) {
        self.bindings.insert(action, action.default_combo());
    }

    pub(crate) fn reset_all(&mut self) {
        *self = Self::default();
    }

    pub(crate) fn is_default(&self, action: ShortcutAction) -> bool {
        self.get(action) == action.default_combo()
    }

    pub(crate) fn customized_count(&self) -> usize {
        ShortcutAction::ALL
            .into_iter()
            .filter(|&action| !self.is_default(action))
            .count()
    }

    pub(crate) fn has_custom_bindings(&self) -> bool {
        self.customized_count() > 0
    }

    /// Returns all other actions whose current binding conflicts with `combo`.
    pub(crate) fn conflicts_for(
        &self,
        action: ShortcutAction,
        combo: &KeyCombo,
    ) -> Vec<ShortcutAction> {
        ShortcutAction::ALL
            .into_iter()
            .filter(|&other| other != action && self.get(other).conflicts_with(combo))
            .collect()
    }
}

impl Serialize for Keybindings {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        self.bindings.serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for Keybindings {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let persisted = BTreeMap::<ShortcutAction, KeyCombo>::deserialize(deserializer)?;
        let mut keybindings = Self::default();
        for (action, combo) in persisted {
            keybindings.bindings.insert(action, combo);
        }
        Ok(keybindings)
    }
}

fn is_plus_or_equals(key: &str) -> bool {
    matches!(key, "=" | "+")
}

fn is_minus_or_underscore(key: &str) -> bool {
    matches!(key, "-" | "_")
}

fn is_modifier_key(key: &str) -> bool {
    matches!(
        key,
        "ctrl"
            | "control"
            | "shift"
            | "alt"
            | "option"
            | "platform"
            | "meta"
            | "super"
            | "command"
            | "cmd"
            | "fn"
            | "function"
            | "capslock"
    )
}

fn normalize_key(raw: &str) -> String {
    let trimmed = raw.trim();
    if trimmed == " " {
        return "space".to_owned();
    }
    match trimmed.to_ascii_lowercase().as_str() {
        "spacebar" => "space".to_owned(),
        "esc" => "escape".to_owned(),
        "del" => "delete".to_owned(),
        "return" => "enter".to_owned(),
        "plus" => "+".to_owned(),
        "minus" => "-".to_owned(),
        "equal" | "equals" => "=".to_owned(),
        "backtick" | "grave" => "`".to_owned(),
        "comma" => ",".to_owned(),
        "period" => ".".to_owned(),
        other => other.to_owned(),
    }
}

fn display_key(key: &str) -> String {
    match key {
        "space" => "Space".to_owned(),
        "home" => "Home".to_owned(),
        "end" => "End".to_owned(),
        "delete" => "Delete".to_owned(),
        "backspace" => "Backspace".to_owned(),
        "enter" => "Enter".to_owned(),
        "tab" => "Tab".to_owned(),
        "escape" => "Esc".to_owned(),
        "up" => "Up".to_owned(),
        "down" => "Down".to_owned(),
        "left" => "Left".to_owned(),
        "right" => "Right".to_owned(),
        "pageup" => "PageUp".to_owned(),
        "pagedown" => "PageDown".to_owned(),
        _ if key.len() == 1 && key.as_bytes()[0].is_ascii_alphabetic() => key.to_ascii_uppercase(),
        _ if key.starts_with('f')
            && key.len() >= 2
            && key[1..].bytes().all(|b| b.is_ascii_digit()) =>
        {
            key.to_ascii_uppercase()
        }
        _ => key.to_owned(),
    }
}
