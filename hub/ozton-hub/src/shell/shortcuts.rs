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
                if self.handle_replay_key(id, e, cx) {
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
}
