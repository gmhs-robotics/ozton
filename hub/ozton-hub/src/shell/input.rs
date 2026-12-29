//! The main window owns input modality and the focus/driver boundary.
//! Each source uses the same GPUI controls and Hub command dispatch.
use ozton_simulator::protocol::{btn, ControllerInput};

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
    pub(super) pressed: HashSet<String>,
    pub(super) modifiers: Modifiers,
    pub(crate) active: bool,
    typing: bool,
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
        self.input.pressed.clear();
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
        self.input.modifiers = window.modifiers();
        self.input.typing = !(self.focus.is_focused(window) || self.viewport_focused(window));
        if !self.input.active || self.input.typing {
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

impl Input {
    fn key_down(&self, key: &str) -> bool {
        self.pressed.contains(key)
    }

    pub(crate) fn keyboard_controller(&self) -> ControllerInput {
        if self.typing {
            return ControllerInput::default();
        }
        let axis = |pos: &str, neg: &str| -> i8 {
            match (self.key_down(pos), self.key_down(neg)) {
                (true, false) => 127,
                (false, true) => -127,
                _ => 0,
            }
        };

        let mut buttons = 0u16;
        if self.key_down("q") {
            buttons |= btn::L1;
        }
        if self.key_down("e") {
            buttons |= btn::L2;
        }
        if self.key_down("u") || self.modifiers.shift {
            buttons |= btn::R1;
        }
        if self.key_down("o") || self.modifiers.control {
            buttons |= btn::R2;
        }
        if self.key_down("space") || self.key_down("b") {
            buttons |= btn::B;
        }
        if self.key_down("x") {
            buttons |= btn::X;
        }
        if self.key_down("y") {
            buttons |= btn::Y;
        }
        if self.key_down("z") {
            buttons |= btn::A;
        }

        ControllerInput {
            id: 0,
            connected: true,
            left_x: axis("d", "a"),
            left_y: axis("w", "s"),
            right_x: axis("right", "left"),
            right_y: axis("up", "down"),
            buttons,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{btn, Input};

    #[test]
    fn typing_blocks_sticks_buttons_and_modifiers() {
        let mut input = Input::default();
        input.pressed.extend(["w", "left", "q"].map(String::from));
        input.modifiers.shift = true;
        let drive = input.keyboard_controller();
        assert_eq!((drive.left_y, drive.right_x), (127, -127));
        assert_eq!(drive.buttons, btn::L1 | btn::R1);
        input.typing = true;
        assert_eq!(input.keyboard_controller(), drive.released());
    }
}
