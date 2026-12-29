//! Device selection, simulation ownership, and Hub navigation.
mod directions;
mod hints;
mod keyboard;
mod keys;
mod navigation;
mod routing;
mod tabs;
use gpui::{prelude::*, *};
use keys::send_key;
use ozton_simulator::protocol::{btn, ControllerInput};

use super::{commands::Command, input::InputSource, Hub, Source};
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
    repeat: directions::Repeat,
    keyboard: Option<keyboard::Keyboard>,
}

impl Navigation {
    pub(super) fn connected(&self) -> bool {
        self.owner.is_some()
    }

    pub(super) fn dismiss_keyboard(&mut self) {
        self.keyboard = None;
    }
}

impl Hub {
    pub(super) fn popup_focused(&self, window: &Window) -> bool {
        self.focus.is_rendered(window) && keys::popup(window)
    }

    pub(crate) fn navigation_device_label(&self) -> String {
        self.model.gamepads.navigation_label(self.controller.owner)
    }

    pub(crate) fn navigation_layout(&self) -> Layout {
        self.controller.detected
    }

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
        // The GPUI dispatch tree does not exist until after the first paint.
        if !self.focus.is_rendered(w) {
            return;
        }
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
        let source = pads.navigator(sim.and_then(|s| s.pads.navigator(pads)));
        let nav = &mut self.controller;
        let Some(id) = source.filter(|_| w.is_window_active()) else {
            *nav = Navigation::default();
            return;
        };
        let Some((input, taps, extra)) = pads.sample(id) else {
            return;
        };
        if nav.owner != Some(id) {
            let Some(pad) = pads.device(id) else { return };
            *nav = Navigation {
                owner: Some(id),
                detected: Layout::detect(pad.vendor_id(), pad.name()),
                ..Default::default()
            };
        }
        let menu = pads.menu_pressed == Some(id);
        let raw_pressed = taps | (input.buttons & !nav.previous);
        nav.previous = input.buttons;
        let edges = std::array::from_fn(|i| extra[i] && !nav.previous_extra[i]);
        nav.previous_extra = extra;
        let destination = nav.route.update(
            driving,
            self.input.active,
            menu,
            neutral(input) && !extra.contains(&true),
        );
        self.input.active &= destination == routing::Destination::Robot
            || (driving.is_none() && destination == routing::Destination::Hub);
        if menu || raw_pressed != 0 || edges.contains(&true) {
            self.input.source = InputSource::Gamepad;
        }
        if destination != routing::Destination::Hub {
            nav.keyboard = None;
            nav.repeat = Default::default();
            return;
        }
        // Remapping always captures the physical edge, before translation.
        if self.settings.editing_button.is_some() {
            if menu || edges[2] {
                self.settings.editing_button = None;
            } else if let Some(button) = PadButton::ALL
                .into_iter()
                .find(|b| b.mask() & raw_pressed != 0)
            {
                self.assign_controller_button(button);
            }
            return;
        }
        let direction = nav
            .repeat
            .step(input, raw_pressed, std::time::Instant::now());
        let pressed = model
            .prefs
            .controller
            .bindings
            .translate(raw_pressed & !directions::DIRECTIONS)
            | direction;
        if pressed == 0 && !menu && !edges.contains(&true) {
            if nav.keyboard.is_none()
                && !keys::text_entry(w)
                && !keys::popup(w)
                && self.can_cycle()
                && !self.settings.open
            {
                self.orbit_with_stick(input, dt);
            }
            return;
        }
        self.input.source = InputSource::Gamepad;
        self.handle_navigation(pressed, edges, menu, w, cx);
    }
}

fn neutral(input: ControllerInput) -> bool {
    input == input.released()
}
