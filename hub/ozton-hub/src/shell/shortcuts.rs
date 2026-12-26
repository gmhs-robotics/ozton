use super::*;
use crate::app::{
    keybindings::{Keybindings, ShortcutAction},
    preferences::Preferences,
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

    pub(crate) fn apply_ui_zoom(
        &mut self,
        window: &mut Window,
        adjust: impl FnOnce(&mut Preferences) -> f32,
        cx: &mut Context<Self>,
    ) {
        let scale = adjust(&mut self.model.prefs);
        window.set_rem_size(crate::theme::ui_rem_size(scale));
        self.model.persist_preferences();
        cx.notify();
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
        for (action, adjust) in [
            (
                ShortcutAction::UiZoomIn,
                Preferences::zoom_in as fn(&mut Preferences) -> f32,
            ),
            (
                ShortcutAction::UiZoomOut,
                Preferences::zoom_out as fn(&mut Preferences) -> f32,
            ),
            (
                ShortcutAction::UiZoomReset,
                Preferences::zoom_reset as fn(&mut Preferences) -> f32,
            ),
        ] {
            let combo = kb.get(action);
            if (allow_unmodified || combo.has_modifier()) && combo.matches(k) {
                self.apply_ui_zoom(window, adjust, cx);
                return true;
            }
        }
        false
    }

    pub(crate) fn viewport_key(&mut self, id: u64, event: &KeyDownEvent, cx: &mut Context<Self>) {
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
                self.camera(id, |r, _, _| r.fit_view());
                cx.notify();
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
            self.camera(id, |r, _, _| r.reset_camera());
            cx.stop_propagation();
            cx.notify();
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

    pub(crate) fn key(&mut self, e: &KeyDownEvent, window: &mut Window, cx: &mut Context<Self>) {
        if self.handle_settings_key(e, window, cx) {
            return;
        }
        let k = &e.keystroke;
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
                    self.model.terminal.toggle();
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
                self.toggle_settings(window, cx);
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
                self.open_tech_inspector(cx);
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
            if self.menu.take().is_some() || m.modal_open() && m.command.is_none() {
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
            m.command = None;
            self.palette.was_open = false;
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
                if self.handle_replay_key(id, e, cx) || self.handle_sim_field_key(id, e, cx) {
                    cx.stop_propagation();
                    return;
                }
            }
        }
        if !e.is_held {
            let kb = self.model.prefs.keybindings.clone();
            if kb.matches(ShortcutAction::QuickActions, k)
                || kb.matches(ShortcutAction::CommandPalette, k)
            {
                self.model.open_quick_actions();
            } else if kb.matches(ShortcutAction::OpenRecording, k) {
                if !self.model.recordings.busy() {
                    self.model.open_recording();
                }
            } else if kb.matches(ShortcutAction::SaveChanges, k) {
                if self.model.has_changes() {
                    self.model.save_changes();
                }
            } else if kb.matches(ShortcutAction::CloseTabOrProject, k) {
                match (self.model.page, self.model.field.active) {
                    (Page::Field, Some(id)) => self.model.field.close(id),
                    _ if self.model.project.is_some() => self.model.close_project(),
                    _ => {}
                }
            } else if kb.matches(ShortcutAction::Quit, k) {
                self.model.request_close();
            } else if kb.matches(ShortcutAction::ToggleInspector, k) {
                self.toggle_inspector();
            } else if kb.matches(ShortcutAction::BuildFirmware, k) {
                if self.model.build_blocked().is_none() {
                    self.model.start_build();
                }
            } else if kb.matches(ShortcutAction::UploadFirmware, k) {
                if self.model.pipeline_blocked().is_none() {
                    self.model.start_upload();
                }
            } else if kb.matches(ShortcutAction::RunFirmware, k) {
                if self.model.pipeline_blocked().is_none() {
                    self.model.start_run();
                }
            } else if kb.matches(ShortcutAction::RunRecording, k) {
                if self.model.project.is_some() {
                    self.model.run_recording();
                }
            } else if self.model.page == Page::Behaviors {
                if kb.matches(ShortcutAction::Undo, k) {
                    self.model.behaviors.undo();
                } else if kb.matches(ShortcutAction::Redo, k) {
                    self.model.behaviors.redo();
                } else if kb.matches(ShortcutAction::AddNode, k)
                    && !self.model.behaviors.name.is_empty()
                {
                    let view = &mut self.model.behaviors.view;
                    view.open_menu(view.local(window.mouse_position()));
                } else if kb.matches(ShortcutAction::DuplicateNode, k) {
                    self.model.behaviors.duplicate();
                } else if kb.matches(ShortcutAction::DeleteNode, k)
                    || (kb.is_default(ShortcutAction::DeleteNode)
                        && !k.modifiers.modified()
                        && k.key == "backspace")
                {
                    self.model.behaviors.remove();
                } else if kb.matches(ShortcutAction::FitView, k)
                    || kb.matches(ShortcutAction::ResetCamera, k)
                {
                    self.model.behaviors.fit();
                }
            } else if kb.matches(ShortcutAction::FitView, k) {
                let id = if self.model.page == Page::Robot {
                    0
                } else {
                    self.model.field.active.unwrap_or(0)
                };
                self.camera(id, |r, _, _| r.fit_view());
            } else if kb.matches(ShortcutAction::ResetCamera, k) {
                let id = if self.model.page == Page::Robot {
                    0
                } else {
                    self.model.field.active.unwrap_or(0)
                };
                if let Some(r) = self.model.replay(id) {
                    r.reset_camera();
                }
                if let Some(v) = self.views.get_mut(&id) {
                    v.dirty = true;
                }
            }
        }
        cx.notify();
    }

    fn handle_sim_field_key(
        &mut self,
        id: u64,
        event: &KeyDownEvent,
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
        let result = self.model.field.tab_mut(id).and_then(|tab| {
            let Source::Simulation(sim) = &mut tab.source else {
                return None;
            };
            if !sim.running() || !tab.replay.follow_live {
                return None;
            }
            sim.handle_override_key(action)
        });
        let Some((outcome, loader_id)) = result else {
            return false;
        };
        if let Some(pane) = self.views.get_mut(&id) {
            pane.sim_selected = Some(crate::scene::FieldPickTarget::Loader(loader_id));
            pane.dirty = true;
        }
        self.apply_field_action_outcome(outcome);
        cx.notify();
        true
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
