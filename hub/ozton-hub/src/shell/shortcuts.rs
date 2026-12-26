use super::*;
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
    key: &Keystroke,
    is_held: bool,
) -> Option<crate::sim::field_actions::SimFieldKey> {
    use ozton_sim_core::games::override_game::loaders::Loader;

    use crate::sim::field_actions::SimFieldKey;
    if is_held {
        return None;
    }
    let m = key.modifiers;
    if m.control || m.platform || m.alt {
        return None;
    }
    match (key.key.as_str(), m.shift) {
        ("1", false) => Some(SimFieldKey::SelectLoader(Loader::North)),
        ("2", false) => Some(SimFieldKey::SelectLoader(Loader::South)),
        ("r", false) => Some(SimFieldKey::ToggleLift),
        ("t", false) => Some(SimFieldKey::AutoLift),
        ("g", false) => Some(SimFieldKey::DropPlan),
        ("g", true) => Some(SimFieldKey::CancelPending),
        _ => None,
    }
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

    pub(crate) fn viewport_key(&mut self, id: u64, event: &KeyDownEvent, cx: &mut Context<Self>) {
        let key = &event.keystroke;
        if self.model.modal_open() || key.modifiers.alt || key.modifiers.platform {
            return;
        }
        let direction = match key.key.as_str() {
            "left" => emath::vec2(-1., 0.),
            "right" => emath::vec2(1., 0.),
            "up" => emath::vec2(0., -1.),
            "down" => emath::vec2(0., 1.),
            "f" if !key.modifiers.modified() => {
                if !event.is_held {
                    self.camera(id, |r, _, _| r.fit_view());
                    cx.notify();
                }
                cx.stop_propagation();
                return;
            }
            "home" if !key.modifiers.modified() => {
                self.camera(id, |r, _, _| r.reset_camera());
                cx.stop_propagation();
                cx.notify();
                return;
            }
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
        if (k.modifiers.control || k.modifiers.platform) && k.key == "`" && !self.model.modal_open()
        {
            if !e.is_held {
                self.model.terminal.toggle();
                self.focus.focus(window, cx);
                cx.notify();
            }
            cx.stop_propagation();
            return;
        }
        if self.model.creating_project() {
            cx.stop_propagation();
            return;
        }
        let viewport_focused = self.viewport_focused(window);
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
        if !(self.focus.is_focused(window) || viewport_focused) || m.modal_open() {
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
        let m = &mut self.model;
        if !e.is_held {
            match (k.modifiers.control || k.modifiers.platform, k.key.as_str()) {
                (true, ",") => {
                    self.toggle_settings(window, cx);
                    cx.notify();
                    return;
                }
                (false, "f1") | (true, "p" | "k") => m.open_quick_actions(),
                (true, "o") if !m.recordings.busy() => m.open_recording(),
                (true, "q") => m.request_close(),
                (true, "w") => match (m.page, m.field.active) {
                    (Page::Field, Some(id)) => m.field.close(id),
                    _ if m.project.is_some() => m.close_project(),
                    _ => {}
                },
                (false, "f5") if m.project.is_some() => m.run_recording(),
                (true, "b") if k.modifiers.shift && m.build_blocked().is_none() => m.start_build(),
                (true, "u") if k.modifiers.shift && m.pipeline_blocked().is_none() => {
                    m.start_upload()
                }
                (true, "r") if k.modifiers.shift && m.pipeline_blocked().is_none() => m.start_run(),
                (true, "s") if m.has_changes() => {
                    m.save_changes();
                }
                (true, "z") if m.page == Page::Behaviors && !k.modifiers.shift => {
                    m.behaviors.undo()
                }
                (true, "y" | "z") if m.page == Page::Behaviors => m.behaviors.redo(),
                (false, "delete" | "backspace") if m.page == Page::Behaviors => {
                    m.behaviors.remove()
                }
                (false, "d") if k.modifiers.shift && m.page == Page::Behaviors => {
                    m.behaviors.duplicate()
                }
                (false, "home" | "f") if m.page == Page::Behaviors => m.behaviors.fit(),
                (false, "a")
                    if k.modifiers.shift
                        && m.page == Page::Behaviors
                        && !m.behaviors.name.is_empty() =>
                {
                    let view = &mut m.behaviors.view;
                    view.open_menu(view.local(window.mouse_position()))
                }
                (false, "home") => {
                    let id = if m.page == Page::Robot {
                        0
                    } else {
                        m.field.active.unwrap_or(0)
                    };
                    if let Some(r) = m.replay(id) {
                        r.reset_camera();
                    }
                    if let Some(v) = self.views.get_mut(&id) {
                        v.dirty = true;
                    }
                }
                _ => {}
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
        let Some(action) = sim_field_key(&event.keystroke, event.is_held) else {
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

    use super::sim_field_key;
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
        assert_eq!(
            sim_field_key(&stroke("1", false, false, false), false),
            Some(SimFieldKey::SelectLoader(Loader::North))
        );
        assert_eq!(
            sim_field_key(&stroke("2", false, false, false), false),
            Some(SimFieldKey::SelectLoader(Loader::South))
        );
        assert_eq!(
            sim_field_key(&stroke("r", false, false, false), false),
            Some(SimFieldKey::ToggleLift)
        );
        assert_eq!(
            sim_field_key(&stroke("t", false, false, false), false),
            Some(SimFieldKey::AutoLift)
        );
        assert_eq!(
            sim_field_key(&stroke("g", false, false, false), false),
            Some(SimFieldKey::DropPlan)
        );
        assert_eq!(
            sim_field_key(&stroke("g", true, false, false), false),
            Some(SimFieldKey::CancelPending)
        );
        // Held repeat and modified/driver keys must not trigger.
        assert_eq!(sim_field_key(&stroke("r", false, false, false), true), None);
        assert_eq!(sim_field_key(&stroke("r", true, true, false), false), None);
        for driver in ["w", "a", "s", "d", "q", "e", "u", "o", "space", "up", "down"] {
            assert_eq!(sim_field_key(&stroke(driver, false, false, false), false), None);
        }
    }
}
