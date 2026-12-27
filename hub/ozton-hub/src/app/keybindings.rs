//! Typed, user-editable keyboard shortcut bindings persisted inside [`crate::app::preferences::Preferences`].

use std::collections::BTreeMap;

use gpui::Keystroke;
use serde::{Deserialize, Serialize};
use strum::IntoEnumIterator;

mod action;
mod combo;
pub(crate) use action::{ShortcutAction, ShortcutGroup};
pub(crate) use combo::KeyCombo;

/// Complete map of [`ShortcutAction`] to [`KeyCombo`], persisted in `settings.json`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(from = "BTreeMap<ShortcutAction, KeyCombo>")]
pub(crate) struct Keybindings {
    #[serde(flatten)]
    bindings: BTreeMap<ShortcutAction, KeyCombo>,
}

impl Default for Keybindings {
    fn default() -> Self {
        let bindings = ShortcutAction::iter()
            .map(|action| (action, action.default_combo()))
            .collect();
        Self { bindings }
    }
}

impl Keybindings {
    pub(crate) fn display_for(&self, action: ShortcutAction) -> String {
        self.get(action).display_string()
    }

    pub(crate) fn get(&self, action: ShortcutAction) -> KeyCombo {
        self.bindings
            .get(&action)
            .cloned()
            .unwrap_or_else(|| action.default_combo())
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
        ShortcutAction::iter()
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
        ShortcutAction::iter()
            .filter(|&other| other != action && self.get(other).conflicts_with(combo))
            .collect()
    }
}

impl From<BTreeMap<ShortcutAction, KeyCombo>> for Keybindings {
    fn from(persisted: BTreeMap<ShortcutAction, KeyCombo>) -> Self {
        let mut keybindings = Self::default();
        keybindings.bindings.extend(persisted);
        keybindings
    }
}
