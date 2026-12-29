//! The main window owns input modality and the focus/driver boundary.
//! Each source uses the same GPUI controls and Hub command dispatch.
use super::*;

#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub(super) enum InputSource {
    #[default]
    Keyboard,
    Mouse,
    Gamepad,
}

#[derive(Default)]
pub(crate) struct Input {
    pub(super) source: InputSource,
    pub(super) forwarding: bool,
    pub(crate) active: bool,
}

impl Hub {
    pub(crate) fn using_gamepad(&self) -> bool {
        self.input.source == InputSource::Gamepad && self.controller.connected()
    }

    pub(crate) fn active_input_label(&self) -> &'static str {
        match self.input.source {
            InputSource::Keyboard => "Keyboard",
            InputSource::Mouse => "Mouse",
            InputSource::Gamepad => "Gamepad",
        }
    }

    pub(super) fn desktop_input(&mut self, source: InputSource) {
        if !self.input.forwarding {
            self.input.source = source;
            self.controller.dismiss_keyboard();
        }
    }

    pub(crate) fn release_held_input(&mut self) {
        self.fields.held = None;
    }

    pub(super) fn route_input(&mut self, dt: f64, window: &mut Window, cx: &mut Context<Self>) {
        self.input.active = window.is_window_active()
            && self.menu.is_none()
            && self.context_menu.is_none()
            && !self.settings.open
            && !self.model.v5.popover_open
            && !self.model.modal_open()
            && !self.popup_focused(window);
        let workspace_focused = self.focus.is_focused(window) || self.viewport_focused(window);
        if !self.input.active || !workspace_focused {
            self.release_held_input();
        }
        self.model.gamepads.poll();
        self.navigate_with_controller(dt, window, cx);
        if !self.controller.connected() && self.input.source == InputSource::Gamepad {
            self.input.source = InputSource::Keyboard;
        }
        self.model.update_sim_input(&self.input);
    }
}
