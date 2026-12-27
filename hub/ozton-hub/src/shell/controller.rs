//! The main window routes the primary pad either to GPUI or the simulated robot.
mod hints;
mod keyboard;
mod keys;
mod pointer;
mod routing;
mod tabs;
use gpui::{prelude::*, *};
use keys::send_key;
use ozton_sim_core::protocol::{btn, ControllerInput};

use super::{commands::Command, Hub, Source};
use crate::{
    app::controller::{Layout, PadButton},
    theme::Palette,
    ui::gamepad::Prompts,
};

#[derive(Default)]
pub(super) struct Navigation {
    owner: Option<gilrs::GamepadId>,
    detected: Layout,
    previous: u16,
    previous_extra: [bool; 3],
    route: routing::Route,
    repeat: keys::Repeat,
    pointer: pointer::Pointer,
    keyboard: Option<keyboard::Keyboard>,
}

impl Navigation {
    pub(super) fn connected(&self) -> bool {
        self.owner.is_some()
    }
}

impl Hub {
    fn can_cycle(&self) -> bool {
        !self.model.modal_open()
            && self.menu.is_none()
            && self.context_menu.is_none()
            && !self.model.v5.popover_open
            && self.appearance.dialog.is_none()
            && self.settings.editing_button.is_none()
            && self.settings.capturing_shortcut.is_none()
            && self.settings.shortcut_conflict.is_none()
    }

    pub(super) fn navigate_with_controller(
        &mut self,
        dt: f64,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) {
        let can_cycle = self.can_cycle();
        let model = &self.model;
        let target = model.controller_target();
        let sim = target.and_then(|id| {
            let tab = model.field.tabs.iter().find(|t| t.id == id)?;
            match &tab.source {
                Source::Simulation(sim) => Some(sim),
                _ => None,
            }
        });
        let driving = target.filter(|_| sim.is_some_and(|s| s.is_driver_active()));
        let pads = &model.gamepads;
        let source = sim.and_then(|s| s.pads.primary(pads)).or_else(|| {
            if driving.is_some() {
                None
            } else {
                pads.navigation()
            }
        });
        let nav = &mut self.controller;
        let Some((id, mut input)) = source.filter(|_| w.is_window_active()) else {
            nav.pointer.cancel(w, cx);
            *nav = Navigation::default();
            return;
        };
        let Some(pad) = pads.device(id) else { return };
        use gilrs::Button::{LeftThumb, RightThumb, Select};
        let extra = [LeftThumb, RightThumb, Select].map(|key| pad.is_pressed(key));
        if nav.owner != Some(id) {
            nav.pointer.cancel(w, cx);
            *nav = Navigation {
                owner: Some(id),
                detected: Layout::detect(pad.vendor_id(), pad.name()),
                ..Default::default()
            };
        }
        let menu = pads.menu_pressed == Some(id);
        let destination = nav.route.update(
            driving,
            self.keys.active,
            menu,
            neutral(input) && !extra.contains(&true),
        );
        self.keys.active &= destination == routing::Destination::Robot
            || (driving.is_none() && destination == routing::Destination::Hub);
        let bindings = model.prefs.controller.bindings;
        let raw_pressed = input.buttons & !nav.previous;
        let mut pressed = bindings.translate(raw_pressed);
        nav.previous = input.buttons;
        let [fullscreen, context, settings] =
            std::array::from_fn(|i| extra[i] && !nav.previous_extra[i]);
        nav.previous_extra = extra;
        if destination != routing::Destination::Hub {
            nav.keyboard = None;
            nav.repeat = Default::default();
            nav.pointer.cancel(w, cx);
            return;
        }
        // Capture physical edges before applying the current assignments.
        if self.settings.editing_button.is_some() {
            nav.pointer.cancel(w, cx);
            if menu || settings {
                self.settings.editing_button = None;
                cx.notify();
            } else if let Some(button) = PadButton::ALL
                .into_iter()
                .find(|b| b.mask() & raw_pressed != 0)
            {
                self.assign_controller_button(button);
                cx.notify();
            }
            return;
        }
        input.buttons = bindings.translate(input.buttons);
        pressed |= nav.repeat.directions(input.buttons, pressed);
        if self.settings.capturing_shortcut.is_some() {
            if pressed & btn::B != 0 {
                send_key("escape", w, cx);
            }
            nav.pointer.cancel(w, cx);
            return;
        }
        if nav.keyboard.is_some() && !keys::text_entry(w) {
            nav.keyboard = None;
        }
        if pressed & btn::X != 0 && self.focus.is_rendered(w) && keys::text_entry(w) {
            nav.keyboard = if nav.keyboard.is_some() {
                None
            } else {
                Some(Default::default())
            };
            nav.pointer.cancel(w, cx);
            return;
        }
        if let Some(keyboard) = &mut nav.keyboard {
            if keyboard.handle(pressed, w, cx) {
                nav.keyboard = None;
            }
            return;
        }
        if pressed & btn::B != 0 {
            nav.pointer.cancel(w, cx);
            send_key("escape", w, cx);
            return;
        }
        if settings || menu || fullscreen || pressed & (btn::Y | btn::L1 | btn::R1) != 0 {
            nav.pointer.cancel(w, cx);
            if !can_cycle {
                return;
            }
            if settings || menu {
                self.dispatch(Command::ToggleSettings, w, cx);
            } else if pressed & (btn::L1 | btn::R1) != 0 {
                self.cycle_tab(pressed & btn::R1 != 0, w, cx);
                // A newly selected simulation must never see the navigation press.
                self.keys.active = false;
            } else if !self.settings.open {
                if fullscreen && self.driver_target().is_some() {
                    self.toggle_driver_view(w, cx);
                } else if pressed & btn::Y != 0 {
                    self.dispatch(Command::QuickActions, w, cx);
                }
            }
            return;
        }
        if context && can_cycle && !self.settings.open {
            nav.pointer.context_menu(w, cx);
            return;
        }
        if keys::move_focus(pressed, !self.keys.typing, w, cx) {
            nav.pointer.cancel(w, cx);
            return;
        }
        if pressed & btn::A != 0 && !nav.pointer.active() && input.left_x == 0 && input.left_y == 0
        {
            send_key("enter", w, cx);
            return;
        }
        nav.pointer.update(input, pressed, dt, w, cx);
    }
}

fn neutral(input: ControllerInput) -> bool {
    input.buttons == 0
        && [input.left_x, input.left_y, input.right_x, input.right_y]
            .iter()
            .all(|&v| v == 0)
}
