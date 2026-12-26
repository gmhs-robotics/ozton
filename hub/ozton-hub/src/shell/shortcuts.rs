use super::{
    commands::{BehaviorCommand, CameraCommand, Command, SimFieldCommand},
    *,
};
use crate::app::{
    commands::Action,
    keybindings::{Keybindings, ShortcutAction},
};
mod replay;

#[derive(Default)]
pub(crate) struct Keys {
    pub active: bool,
    pub typing: bool,
    pub modifiers: Modifiers,
    pub(crate) pressed: HashSet<String>,
}
impl Keys {
    pub fn key_down(&self, key: &str) -> bool {
        self.pressed.contains(key)
    }
}

fn sim_field_key(
    bindings: &Keybindings,
    key: &Keystroke,
    is_held: bool,
) -> Option<crate::sim::field_actions::SimFieldKey> {
    use ozton_sim_core::games::override_game::loaders::Loader;

    use crate::sim::field_actions::SimFieldKey;

    if is_held {
        return None;
    }
    [
        (
            ShortcutAction::SelectNorthLoader,
            SimFieldKey::SelectLoader(Loader::North),
        ),
        (
            ShortcutAction::SelectSouthLoader,
            SimFieldKey::SelectLoader(Loader::South),
        ),
        (ShortcutAction::ToggleLoaderLift, SimFieldKey::ToggleLift),
        (ShortcutAction::AutoLoaderLift, SimFieldKey::AutoLift),
        (ShortcutAction::DropLoaderPlan, SimFieldKey::DropPlan),
        (ShortcutAction::CancelLoaderDrop, SimFieldKey::CancelPending),
    ]
    .into_iter()
    .find_map(|(binding, action)| bindings.matches(binding, key).then_some(action))
}

fn rotation_step(modifiers: Modifiers) -> f32 {
    if modifiers.shift {
        90_f32.to_radians()
    } else if modifiers.control {
        5_f32.to_radians()
    } else {
        15_f32.to_radians()
    }
}

impl Hub {
    pub(crate) fn viewport_focused(&self, window: &Window) -> bool {
        self.views.values().any(|view| {
            view.focus
                .as_ref()
                .is_some_and(|focus| focus.is_focused(window))
        })
    }

    pub(crate) fn try_handle_zoom_shortcut(
        &mut self,
        event: &KeyDownEvent,
        window: &mut Window,
        cx: &mut Context<Self>,
        allow_unmodified: bool,
    ) -> bool {
        if event.is_held {
            return false;
        }
        let k = &event.keystroke;
        let kb = &self.model.prefs.keybindings;
        for (action, command) in [
            (ShortcutAction::UiZoomIn, Command::ZoomIn),
            (ShortcutAction::UiZoomOut, Command::ZoomOut),
            (ShortcutAction::UiZoomReset, Command::ResetScale),
        ] {
            let combo = kb.get(action);
            if (allow_unmodified || combo.has_modifier()) && combo.matches(k) {
                self.dispatch(command, window, cx);
                return true;
            }
        }
        false
    }

    pub(crate) fn viewport_key(
        &mut self,
        id: u64,
        event: &KeyDownEvent,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        let key = &event.keystroke;
        if self.model.modal_open() {
            return;
        }
        if self
            .model
            .prefs
            .keybindings
            .matches(ShortcutAction::FitView, key)
        {
            if !event.is_held {
                self.dispatch(Command::Camera(id, CameraCommand::Fit), window, cx);
            }
            cx.stop_propagation();
            return;
        }
        if self
            .model
            .prefs
            .keybindings
            .matches(ShortcutAction::ResetCamera, key)
        {
            self.dispatch(Command::Camera(id, CameraCommand::Reset), window, cx);
            cx.stop_propagation();
            return;
        }
        if key.modifiers.alt || key.modifiers.platform {
            return;
        }
        let direction = match key.key.as_str() {
            "left" => emath::vec2(-1., 0.),
            "right" => emath::vec2(1., 0.),
            "up" => emath::vec2(0., -1.),
            "down" => emath::vec2(0., 1.),
            _ => return,
        };
        self.camera(id, |r, bounds, field| {
            r.begin_navigation(bounds, field);
            if key.modifiers.control && key.modifiers.shift {
                r.pan_by(-direction * 24., bounds);
            } else {
                let mut pivot = glam::Vec3::ZERO;
                r.orbit(direction * rotation_step(key.modifiers), &mut pivot);
            }
        });
        cx.stop_propagation();
        cx.notify();
    }

    pub(crate) fn release_pad(&mut self, _: &MouseUpEvent, _: &mut Window, cx: &mut Context<Self>) {
        if self.fields.held.take().is_some() {
            cx.notify();
        }
    }

    pub(super) fn capture_palette_key(
        &mut self,
        event: &KeyDownEvent,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) {
        if self.model.modal_open()
            || self.appearance.dialog.is_some()
            || self.settings.capturing_shortcut.is_some()
        {
            return;
        }
        let bindings = &self.model.prefs.keybindings;
        if bindings.matches(ShortcutAction::QuickActions, &event.keystroke)
            || bindings.matches(ShortcutAction::CommandPalette, &event.keystroke)
        {
            if !event.is_held {
                self.menu = None;
                self.context_menu = None;
                self.model.v5.popover_open = false;
                self.dispatch(Command::QuickActions, window, cx);
            }
            cx.stop_propagation();
        }
    }

    pub(crate) fn key(&mut self, e: &KeyDownEvent, window: &mut Window, cx: &mut Context<Self>) {
        if self.model.palette_open {
            return;
        }
        let k = &e.keystroke;
        if self.handle_settings_key(e, window, cx) {
            return;
        }
        if self.model.v5.popover_open {
            if k.key == "escape" {
                self.model.v5.popover_open = false;
                self.focus.focus(window, cx);
                cx.stop_propagation();
                cx.notify();
            }
            return;
        }
        let viewport_focused = self.viewport_focused(window);
        let workspace_focused = self.focus.is_focused(window) || viewport_focused;

        if !self.model.modal_open() && !self.model.creating_project() {
            let term_combo = self
                .model
                .prefs
                .keybindings
                .get(ShortcutAction::ToggleTerminal);
            if (workspace_focused || term_combo.has_modifier()) && term_combo.matches(k) {
                if !e.is_held {
                    self.dispatch(Command::ToggleTerminal, window, cx);
                    self.focus.focus(window, cx);
                    cx.notify();
                }
                cx.stop_propagation();
                return;
            }
            if self.try_handle_zoom_shortcut(e, window, cx, workspace_focused) {
                cx.stop_propagation();
                return;
            }
            let settings_combo = self
                .model
                .prefs
                .keybindings
                .get(ShortcutAction::OpenSettings);
            if !e.is_held
                && (workspace_focused || settings_combo.has_modifier())
                && settings_combo.matches(k)
            {
                self.dispatch(Command::ToggleSettings, window, cx);
                cx.stop_propagation();
                cx.notify();
                return;
            }
            let inspect = self
                .model
                .prefs
                .keybindings
                .get(ShortcutAction::InspectRobot);
            if !e.is_held && (workspace_focused || inspect.has_modifier()) && inspect.matches(k) {
                self.dispatch(Command::InspectRobot(None), window, cx);
                cx.stop_propagation();
                cx.notify();
                return;
            }
        }
        if self.model.creating_project() {
            cx.stop_propagation();
            return;
        }
        let m = &mut self.model;
        if k.key == "escape" {
            if m.page == Page::Field {
                if let Some(id) = m.field.active {
                    if let Some(pane) = self.views.get_mut(&id) {
                        if pane.sim_popover_open || pane.sim_selected.is_some() {
                            pane.sim_selected = None;
                            pane.sim_popover_open = false;
                            pane.dirty = true;
                            self.focus.focus(window, cx);
                            cx.stop_propagation();
                            cx.notify();
                            return;
                        }
                    }
                }
            }
            if self.menu.take().is_some() || m.modal_open() && !m.palette_open {
                m.creation = None;
                m.transition = None;
                m.export = None;
                m.feedback.dismiss_details();
                self.focus.focus(window, cx);
                cx.stop_propagation();
                cx.notify();
                return;
            }
            m.behaviors.view.cancel();
            self.menu = None;
            self.context_menu = None;
            self.appearance.dialog = None;
            m.palette_open = false;
            self.palette = None;
            m.creation = None;
            m.robot_ui.clear_modes();
            self.focus.focus(window, cx);
        }
        if !workspace_focused || m.modal_open() {
            return;
        }
        self.keys.pressed.insert(k.key.clone());
        self.keys.modifiers = k.modifiers;
        if m.page == Page::Field {
            if let Some(id) = m.field.active {
                if self.handle_replay_key(id, e, window, cx)
                    || self.handle_sim_field_key(id, e, window, cx)
                {
                    cx.stop_propagation();
                    return;
                }
            }
        }
        if !e.is_held {
            let kb = self.model.prefs.keybindings.clone();
            if kb.matches(ShortcutAction::OpenRecording, k) {
                self.dispatch(Command::Action(Action::OpenRecording), window, cx);
            } else if kb.matches(ShortcutAction::SaveChanges, k) {
                self.dispatch(Command::Action(Action::Save), window, cx);
            } else if kb.matches(ShortcutAction::CloseTabOrProject, k) {
                self.dispatch(Command::CloseTabOrProject, window, cx);
            } else if kb.matches(ShortcutAction::Quit, k) {
                self.dispatch(Command::Quit, window, cx);
            } else if kb.matches(ShortcutAction::ToggleInspector, k) {
                self.dispatch(Command::ToggleInspector, window, cx);
            } else if kb.matches(ShortcutAction::BuildFirmware, k) {
                self.dispatch(Command::Action(Action::Build), window, cx);
            } else if kb.matches(ShortcutAction::UploadFirmware, k) {
                self.dispatch(Command::UploadFirmware, window, cx);
            } else if kb.matches(ShortcutAction::RunFirmware, k) {
                self.dispatch(Command::RunFirmware, window, cx);
            } else if kb.matches(ShortcutAction::RunRecording, k) {
                self.dispatch(Command::Action(Action::Run), window, cx);
            } else if self.model.page == Page::Behaviors {
                if kb.matches(ShortcutAction::Undo, k) {
                    self.dispatch(Command::Behavior(BehaviorCommand::Undo), window, cx);
                } else if kb.matches(ShortcutAction::Redo, k) {
                    self.dispatch(Command::Behavior(BehaviorCommand::Redo), window, cx);
                } else if kb.matches(ShortcutAction::AddNode, k)
                    && !self.model.behaviors.name.is_empty()
                {
                    self.dispatch(Command::Behavior(BehaviorCommand::Add), window, cx);
                } else if kb.matches(ShortcutAction::DuplicateNode, k) {
                    self.dispatch(Command::Behavior(BehaviorCommand::Duplicate), window, cx);
                } else if kb.matches(ShortcutAction::DeleteNode, k)
                    || (kb.is_default(ShortcutAction::DeleteNode)
                        && !k.modifiers.modified()
                        && k.key == "backspace")
                {
                    self.dispatch(Command::Behavior(BehaviorCommand::Delete), window, cx);
                } else if kb.matches(ShortcutAction::FitView, k)
                    || kb.matches(ShortcutAction::ResetCamera, k)
                {
                    self.dispatch(Command::Behavior(BehaviorCommand::Fit), window, cx);
                }
            } else if kb.matches(ShortcutAction::FitView, k) {
                let id = if self.model.page == Page::Robot {
                    0
                } else {
                    self.model.field.active.unwrap_or(0)
                };
                self.dispatch(Command::Camera(id, CameraCommand::Fit), window, cx);
            } else if kb.matches(ShortcutAction::ResetCamera, k) {
                let id = if self.model.page == Page::Robot {
                    0
                } else {
                    self.model.field.active.unwrap_or(0)
                };
                self.dispatch(Command::Camera(id, CameraCommand::Reset), window, cx);
            }
        }
        cx.notify();
    }

    fn handle_sim_field_key(
        &mut self,
        id: u64,
        event: &KeyDownEvent,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> bool {
        if self.model.modal_open() {
            return false;
        }
        let Some(action) = sim_field_key(
            &self.model.prefs.keybindings,
            &event.keystroke,
            event.is_held,
        ) else {
            return false;
        };
        self.dispatch(
            Command::SimField(id, SimFieldCommand::Shortcut(action)),
            window,
            cx,
        )
    }
}

#[cfg(test)]
mod tests {
    use gpui::{Keystroke, Modifiers};
    use ozton_sim_core::games::override_game::loaders::Loader;

    use super::{sim_field_key, Keybindings};
    use crate::sim::field_actions::SimFieldKey;

    fn stroke(key: &str, shift: bool, control: bool, alt: bool) -> Keystroke {
        Keystroke {
            modifiers: Modifiers {
                control,
                alt,
                shift,
                platform: false,
                function: false,
            },
            key: key.to_owned(),
            key_char: None,
        }
    }

    #[test]
    fn maps_live_sim_loader_keys_without_conflicting_with_driver_controls() {
        let bindings = Keybindings::default();
        assert_eq!(
            sim_field_key(&bindings, &stroke("1", false, false, false), false),
            Some(SimFieldKey::SelectLoader(Loader::North))
        );
        assert_eq!(
            sim_field_key(&bindings, &stroke("2", false, false, false), false),
            Some(SimFieldKey::SelectLoader(Loader::South))
        );
        assert_eq!(
            sim_field_key(&bindings, &stroke("r", false, false, false), false),
            Some(SimFieldKey::ToggleLift)
        );
        assert_eq!(
            sim_field_key(&bindings, &stroke("t", false, false, false), false),
            Some(SimFieldKey::AutoLift)
        );
        assert_eq!(
            sim_field_key(&bindings, &stroke("g", false, false, false), false),
            Some(SimFieldKey::DropPlan)
        );
        assert_eq!(
            sim_field_key(&bindings, &stroke("g", true, false, false), false),
            Some(SimFieldKey::CancelPending)
        );
        // Held repeat and modified/driver keys must not trigger.
        assert_eq!(
            sim_field_key(&bindings, &stroke("r", false, false, false), true),
            None
        );
        assert_eq!(
            sim_field_key(&bindings, &stroke("r", true, true, false), false),
            None
        );
        for driver in [
            "w", "a", "s", "d", "q", "e", "u", "o", "space", "up", "down",
        ] {
            assert_eq!(
                sim_field_key(&bindings, &stroke(driver, false, false, false), false),
                None
            );
        }
    }
}
