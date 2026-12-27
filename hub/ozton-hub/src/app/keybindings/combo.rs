use std::{fmt, str::FromStr};

use gpui::Keystroke;

/// Normalized key chord (`Ctrl`/`Cmd`, `Shift`, `Alt` + key).
#[derive(
    Clone,
    Debug,
    PartialEq,
    Eq,
    PartialOrd,
    Ord,
    Hash,
    serde_with::SerializeDisplay,
    serde_with::DeserializeFromStr,
)]
pub(crate) struct KeyCombo {
    pub(crate) primary: bool,
    pub(crate) shift: bool,
    pub(crate) alt: bool,
    pub(crate) key: String,
}

#[derive(Debug, thiserror::Error)]
pub(crate) enum ShortcutError {
    #[error("Shortcut cannot be empty")]
    Empty,
    #[error("Invalid key in shortcut: {0}")]
    Invalid(String),
    #[error("Missing key in shortcut: {0}")]
    Missing(String),
    #[error("Unknown shortcut modifier '{0}'")]
    UnknownModifier(String),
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
    pub(crate) fn parse(input: &str) -> Result<Self, ShortcutError> {
        let tokens = crate::ui::parse_shortcut(input);
        if tokens.is_empty() {
            return Err(ShortcutError::Empty);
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
                        return Err(ShortcutError::Invalid(input.into()));
                    }
                    key = Some(normalized);
                }
                _ => {
                    return Err(ShortcutError::UnknownModifier(token.to_string()));
                }
            }
        }

        let Some(key) = key else {
            return Err(ShortcutError::Missing(input.into()));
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
    type Err = ShortcutError;

    fn from_str(s: &str) -> Result<Self, Self::Err> {
        Self::parse(s)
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
