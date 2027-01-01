use super::{
    commands::{BehaviorCommand, CameraCommand, Command, SimFieldCommand},
    *,
};
use crate::app::{
    commands::Action,
    keybindings::{Keybindings, ShortcutAction},
};
mod replay {
    //! Shared playback keybindings for docked, split, and detached replay panes.
    use super::*;
    use crate::{
        app::keybindings::{Keybindings, ShortcutAction},
        shell::commands::ReplayCommand,
    };

    const SEEK_STEP_S: f64 = 5.0;
    const SEEK_FINE_STEP_S: f64 = 1.0;

    pub(super) fn replay_command(
        key: &Keystroke,
        is_held: bool,
        kb: &Keybindings,
    ) -> Option<ReplayCommand> {
        if !is_held && kb.matches(ShortcutAction::PlayPause, key) {
            return Some(ReplayCommand::TogglePlay);
        }

        let seek_back = kb.get(ShortcutAction::SeekBack);
        if seek_back.matches(key) {
            return Some(ReplayCommand::SeekBy(-SEEK_STEP_S));
        }
        if !seek_back.shift && seek_back.with_shift().matches(key) {
            return Some(ReplayCommand::SeekBy(-SEEK_FINE_STEP_S));
        }

        let seek_forward = kb.get(ShortcutAction::SeekForward);
        if seek_forward.matches(key) {
            return Some(ReplayCommand::SeekBy(SEEK_STEP_S));
        }
        if !seek_forward.shift && seek_forward.with_shift().matches(key) {
            return Some(ReplayCommand::SeekBy(SEEK_FINE_STEP_S));
        }

        if kb.matches(ShortcutAction::StepPrev, key) {
            return Some(ReplayCommand::StepSample { forward: false });
        }
        if kb.matches(ShortcutAction::StepNext, key) {
            return Some(ReplayCommand::StepSample { forward: true });
        }
        if !is_held && kb.matches(ShortcutAction::SpeedSlower, key) {
            return Some(ReplayCommand::StepSpeed { faster: false });
        }
        if !is_held && kb.matches(ShortcutAction::SpeedFaster, key) {
            return Some(ReplayCommand::StepSpeed { faster: true });
        }
        if !is_held && kb.matches(ShortcutAction::JumpStart, key) {
            return Some(ReplayCommand::JumpStart);
        }
        if !is_held && kb.matches(ShortcutAction::JumpEnd, key) {
            return Some(ReplayCommand::JumpEnd);
        }

        // Preserve J/K/L shuttle alias when PlayPause is still on its default binding.
        if !is_held
            && kb.is_default(ShortcutAction::PlayPause)
            && !key.modifiers.modified()
            && key.key.eq_ignore_ascii_case("k")
        {
            return Some(ReplayCommand::TogglePlay);
        }

        None
    }

    impl Hub {
        pub(in crate::shell) fn handle_replay_key(
            &mut self,
            id: u64,
            event: &KeyDownEvent,
            window: &mut Window,
            cx: &mut Context<Self>,
        ) -> bool {
            if self.model.modal_open() {
                return false;
            }
            let Some(command) = replay_command(
                &event.keystroke,
                event.is_held,
                &self.model.prefs.keybindings,
            ) else {
                return false;
            };
            self.dispatch(Command::Replay(id, command), window, cx)
        }
    }
}

pub(super) fn field_actions() -> [(ShortcutAction, crate::sim::field_actions::SimFieldKey); 6] {
    use ozton_simulator::games::override_game::loaders::Loader;

    use crate::sim::field_actions::SimFieldKey;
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
}

fn sim_field_key(
    bindings: &Keybindings,
    key: &Keystroke,
    is_held: bool,
) -> Option<crate::sim::field_actions::SimFieldKey> {
    if is_held {
        return None;
    }
    field_actions()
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
        if id == 0 && !key.modifiers.modified() {
            if let Some(drawing) = self.model.robot_ui.drawing.as_mut() {
                let handled = match key.key.as_str() {
                    "backspace" => {
                        drawing.restart();
                        true
                    }
                    "space" if drawing.start.is_some() => {
                        if !event.is_held {
                            drawing.paused ^= true;
                        }
                        true
                    }
                    _ => false,
                };
                if handled {
                    self.model.robot_ui.notice = None;
                    cx.stop_propagation();
                    cx.notify();
                    return;
                }
            }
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
        if key.modifiers.control && key.modifiers.shift {
            self.camera(id, |r, bounds, field| {
                r.begin_navigation(bounds, field);
                r.pan_by(-direction * 24., bounds);
            });
        } else {
            self.dispatch_camera(
                id,
                CameraCommand::Orbit(direction * rotation_step(key.modifiers)),
            );
        }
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
        if self.model.palette_open
            && self.picker.is_none()
            && !event.keystroke.modifiers.modified()
            && matches!(event.keystroke.key.as_str(), "left" | "right")
            && self
                .palette
                .as_ref()
                .is_some_and(|state| state.read(cx).query(cx).is_empty())
        {
            self.dispatch(
                Command::BrowseActions(event.keystroke.key == "right"),
                window,
                cx,
            );
            cx.stop_propagation();
            return;
        }
        if self.model.modal_open()
            || self.appearance.dialog.is_some()
            || self.settings.capturing_shortcut.is_some()
        {
            return;
        }
        if self.input.forwarding {
            return;
        }
        let bindings = &self.model.prefs.keybindings;
        if bindings.matches(ShortcutAction::QuickActions, &event.keystroke)
            || bindings.matches(ShortcutAction::CommandPalette, &event.keystroke)
        {
            if !event.is_held {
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
            let fullscreen = self
                .model
                .prefs
                .keybindings
                .matches(ShortcutAction::FullscreenSimulation, k);
            if self.context_menu.is_none()
                && ((fullscreen
                    && (workspace_focused || k.key == "f11")
                    && self.driver_target().is_some())
                    || (k.key == "escape" && self.driver_id().is_some()))
            {
                if !e.is_held {
                    self.dispatch(Command::ToggleDriverView, window, cx);
                }
                cx.stop_propagation();
                return;
            }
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
            if k.key == "escape" {
                if let Some(form) = &self.model.creation {
                    form.cancel_clone();
                }
            }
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
            if m.modal_open() && !m.palette_open {
                m.creation = None;
                m.transition = None;
                m.feedback.dismiss_details();
                self.focus.focus(window, cx);
                cx.stop_propagation();
                cx.notify();
                return;
            }
            if m.page == Page::Robot
                && workspace_focused
                && self.context_menu.is_none()
                && !m.palette_open
            {
                m.sim_config.discard_motion();
                if m.robot_ui.adding.is_none() {
                    if m.require_finished_component() {
                        cx.stop_propagation();
                        cx.notify();
                        return;
                    }
                    m.sim_config.close_route();
                }
                m.robot_ui.clear_selection();
                m.robot_ui.clear_modes();
            }
            m.behaviors.view.cancel();
            self.context_menu = None;
            self.appearance.dialog = None;
            m.palette_open = false;
            self.palette = None;
            m.creation = None;
            self.focus.focus(window, cx);
        }
        if !workspace_focused || m.modal_open() {
            return;
        }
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
            } else if self.model.page == Page::Robot && kb.matches(ShortcutAction::AddNode, k) {
                self.open_robot_add_menu(window, cx);
                cx.stop_propagation();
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
