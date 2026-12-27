//! The main window routes the primary pad either to GPUI or the simulated robot.
mod keyboard;
mod pointer;
#[cfg(test)]
mod tests;
use gpui::{prelude::*, *};
use ozton_sim_core::protocol::{btn, ControllerInput};

use super::{Hub, Source};
use crate::theme::Palette;

#[derive(Default)]
pub(super) struct Navigation {
    owner: Option<gilrs::GamepadId>,
    previous: u16,
    was_driving: bool,
    browsing: bool,
    wait_neutral: bool,
    pointer: pointer::Pointer,
    keyboard: Option<keyboard::Keyboard>,
}

impl Hub {
    pub(super) fn navigate_with_controller(
        &mut self,
        dt: f64,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) {
        let model = &self.model;
        let sim = model.controller_target().and_then(|id| {
            let tab = model.field.tabs.iter().find(|t| t.id == id)?;
            match &tab.source {
                Source::Simulation(sim) => Some(sim),
                _ => None,
            }
        });
        let driving = sim.is_some_and(|s| s.is_driver_active()) && self.keys.active;
        let pads = &model.gamepads;
        let source = sim.and_then(|s| s.pads.primary(pads)).or_else(|| {
            if driving {
                None
            } else {
                pads.navigation()
            }
        });
        let nav = &mut self.controller;
        let Some((id, input)) = source.filter(|_| w.is_window_active()) else {
            nav.pointer.cancel(w, cx);
            *nav = Navigation::default();
            return;
        };
        if nav.owner != Some(id) {
            nav.pointer.cancel(w, cx);
            *nav = Navigation {
                owner: Some(id),
                previous: input.buttons,
                wait_neutral: true,
                ..Default::default()
            };
        }
        let pressed = input.buttons & !nav.previous;
        nav.previous = input.buttons;

        if nav.was_driving != driving {
            nav.was_driving = driving;
            nav.wait_neutral = true;
        }
        if driving && pads.menu_pressed == Some(id) {
            nav.browsing = !nav.browsing;
            nav.keyboard = None;
            nav.wait_neutral = true;
        }
        if !driving {
            nav.browsing = false;
        }
        if nav.wait_neutral {
            nav.wait_neutral = !neutral(input);
            self.keys.active = false;
            nav.pointer.cancel(w, cx);
            return;
        }
        if driving && !nav.browsing {
            nav.keyboard = None;
            nav.pointer.cancel(w, cx);
            return;
        }
        let allow_view = self.keys.active;
        if nav.browsing {
            self.keys.active = false;
        }
        if pressed & btn::X != 0 {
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
            send_key("escape", w, cx);
        }
        if pressed & btn::Y != 0 && allow_view && self.driver_target().is_some() {
            self.toggle_driver_view(w, cx);
            return;
        }
        let nav = &mut self.controller;
        for (mask, key) in [
            (btn::UP, "up"),
            (btn::DOWN, "down"),
            (btn::LEFT, "left"),
            (btn::RIGHT, "right"),
        ] {
            if pressed & mask != 0 {
                send_key(key, w, cx);
            }
        }
        if pressed & (btn::L1 | btn::R1) != 0 {
            w.defer(cx, move |w, cx| {
                if pressed & btn::L1 != 0 {
                    w.focus_prev(cx)
                } else {
                    w.focus_next(cx)
                }
            });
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

fn send_key(key: &str, w: &Window, cx: &mut App) {
    let stroke = Keystroke {
        key: key.to_owned(),
        key_char: None,
        modifiers: Modifiers::default(),
    };
    w.defer(cx, move |w, cx| {
        w.dispatch_keystroke(stroke.clone(), cx);
        w.dispatch_event(PlatformInput::KeyUp(KeyUpEvent { keystroke: stroke }), cx);
    });
}

impl Navigation {
    pub(super) fn connected(&self) -> bool {
        self.owner.is_some()
    }
    pub(super) fn overlay(&self, p: Palette) -> Option<Div> {
        if let Some(keys) = &self.keyboard {
            return Some(keys.render(p));
        }
        let pointer = self.pointer.visible();
        if pointer.is_none() && !self.browsing {
            return None;
        }
        Some(
            div()
                .absolute()
                .inset_0()
                .when(self.browsing, |el| {
                    el.child(
                        div()
                            .absolute()
                            .left_3()
                            .top_3()
                            .px_3()
                            .py_2()
                            .bg(p.panel)
                            .text_color(p.accent)
                            .rounded_md()
                            .child("Navigating · Menu to drive"),
                    )
                })
                .when_some(pointer, |el, pos| {
                    el.child(
                        div()
                            .absolute()
                            .left(pos.x - px(8.))
                            .top(pos.y - px(8.))
                            .size(px(16.))
                            .rounded_full()
                            .border_2()
                            .border_color(rgb(0x151515))
                            .bg(p.accent)
                            .flex()
                            .items_center()
                            .justify_center()
                            .child(div().rounded_full().size(px(5.)).bg(p.on_action)),
                    )
                }),
        )
    }
}
