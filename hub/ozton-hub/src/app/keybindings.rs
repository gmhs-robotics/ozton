//! Typed, user-editable keyboard shortcut bindings persisted inside [`crate::app::preferences::Preferences`].

use std::collections::BTreeMap;

use gpui::Keystroke;
use serde::{Deserialize, Serialize};
use serde_with::{serde_as, DefaultOnError, MapSkipError};
use strum::IntoEnumIterator;

mod action;
mod combo;
pub(crate) use action::{ShortcutAction, ShortcutGroup};
pub(crate) use combo::KeyCombo;

// An obsolete action or a malformed chord must not invalidate the entire preferences file.
#[serde_as]
#[derive(Deserialize)]
#[serde(transparent)]
struct SavedBindings(
    #[serde_as(deserialize_as = "DefaultOnError<MapSkipError<_, _>>")]
    BTreeMap<ShortcutAction, KeyCombo>,
);

/// Complete map of [`ShortcutAction`] to [`KeyCombo`], persisted in `settings.json`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(from = "SavedBindings")]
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

    pub(crate) fn get(&self, action: ShortcutAction) -> &KeyCombo {
        &self.bindings[&action]
    }

    pub(crate) fn matches(&self, action: ShortcutAction, stroke: &Keystroke) -> bool {
        self.get(action).matches(stroke)
    }

    pub(crate) fn conflict_for(
        &self,
        action: ShortcutAction,
        combo: &KeyCombo,
    ) -> Option<ShortcutAction> {
        self.bindings.iter().find_map(|(&other, bound)| {
            (other != action && bound.conflicts_with(combo)).then_some(other)
        })
    }

    /// Defaults are unique. Every update, including a reset, preserves that invariant by swapping.
    pub(crate) fn reassign(&mut self, action: ShortcutAction, combo: KeyCombo) {
        if let Some(other) = self.conflict_for(action, &combo) {
            self.bindings.insert(other, self.get(action).clone());
        }
        self.bindings.insert(action, combo);
    }

    pub(crate) fn reset(&mut self, action: ShortcutAction) {
        self.reassign(action, action.default_combo());
    }

    pub(crate) fn reset_all(&mut self) {
        *self = Self::default();
    }

    pub(crate) fn is_default(&self, action: ShortcutAction) -> bool {
        self.get(action) == &action.default_combo()
    }

    pub(crate) fn customized_count(&self) -> usize {
        ShortcutAction::iter()
            .filter(|&action| !self.is_default(action))
            .count()
    }

    pub(crate) fn has_custom_bindings(&self) -> bool {
        self.customized_count() > 0
    }
}

impl From<SavedBindings> for Keybindings {
    fn from(SavedBindings(saved): SavedBindings) -> Self {
        let mut keys = Self::default();
        // Old files include defaults. Apply only customizations so a stale default
        // cannot reclaim a shortcut assigned to a different action.
        for (action, combo) in saved {
            if combo != action.default_combo() {
                keys.reassign(action, combo);
            }
        }
        keys
    }
}
