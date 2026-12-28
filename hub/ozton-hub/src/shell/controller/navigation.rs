use super::*;

impl Hub {
    pub(super) fn orbit_with_stick(&mut self, input: ControllerInput, dt: f64) {
        use crate::shell::Page;
        let id = match self.model.page {
            Page::Robot if self.model.project.is_some() => 0,
            Page::Field => match self.model.field.active {
                Some(id) => id,
                None => return,
            },
            _ => return,
        };
        let stick = emath::vec2(f32::from(input.right_x), -f32::from(input.right_y)) / 127.;
        let length = stick.length();
        // A radial dead zone suppresses drift. At full tilt a half-turn
        // takes a second, with finer control near the center.
        const DEAD_ZONE: f32 = 0.2;
        if length <= DEAD_ZONE {
            return;
        }
        let travel = ((length.min(1.) - DEAD_ZONE) / (1. - DEAD_ZONE)).powi(2);
        let angle = stick / length * (std::f32::consts::PI * dt.min(0.05) as f32 * travel);
        self.input.source = InputSource::Gamepad;
        self.dispatch_camera(id, super::super::commands::CameraCommand::Orbit(angle));
    }

    pub(super) fn handle_navigation(
        &mut self,
        pressed: u16,
        [fullscreen, actions, settings]: [bool; 3],
        menu: bool,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) {
        if self.settings.capturing_shortcut.is_some() {
            if pressed & btn::B != 0 {
                send_key("escape", w, cx);
            }
            return;
        }
        let text = keys::text_entry(w);
        let nav = &mut self.controller;
        if !text {
            nav.keyboard = None;
        }
        if pressed & btn::X != 0 && text {
            nav.keyboard = nav.keyboard.is_none().then(Default::default);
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
            return;
        }
        let bumpers = pressed & (btn::L1 | btn::R1);
        let popup = keys::popup(w);
        if self.model.palette_open && bumpers != 0 && self.picker.is_none() {
            self.dispatch(Command::BrowseActions(bumpers & btn::R1 != 0), w, cx);
            return;
        }
        if self.can_cycle() && !popup {
            if settings || menu {
                self.dispatch(Command::ToggleSettings, w, cx);
                return;
            }
            if bumpers != 0 {
                self.cycle_tab(bumpers & btn::R1 != 0, w, cx);
                self.input.active = false;
                return;
            }
            if fullscreen && !self.settings.open {
                self.dispatch(Command::ToggleDriverView, w, cx);
                return;
            }
            if actions || pressed & btn::Y != 0 {
                self.dispatch(Command::QuickActions, w, cx);
                return;
            }
        }
        // The workspace has its own arrow bindings (replay, camera, driver).
        // Enter the focus chain without invoking any of those bindings.
        let root = self.focus.is_focused(w)
            || self.viewport_focused(w)
            || self
                .overlay_focus
                .as_ref()
                .is_some_and(|(_, focus)| focus.is_focused(w))
            || w.focused(cx).is_none_or(|focus| !focus.is_rendered(w));
        if pressed & btn::A != 0 {
            if root {
                keys::traverse("tab", false, w, cx);
            } else {
                send_key("enter", w, cx);
            }
            return;
        }
        if let Some((mask, name)) = [
            (btn::L2, "tab"),
            (btn::R2, "tab"),
            (btn::UP, "up"),
            (btn::DOWN, "down"),
            (btn::LEFT, "left"),
            (btn::RIGHT, "right"),
        ]
        .into_iter()
        .find(|(mask, _)| pressed & mask != 0)
        {
            let backward = mask & (btn::UP | btn::LEFT | btn::L2) != 0;
            keys::traverse(if root { "tab" } else { name }, backward, w, cx);
        }
    }
}
