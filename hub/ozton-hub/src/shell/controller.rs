//! Device selection, simulation ownership, and Hub navigation.
mod directions {
    //! One directional event per step, shared by controls, menus and text entry.
    use std::time::{Duration, Instant};

    use ozton_simulator::protocol::{btn, ControllerInput};

    pub(super) const DIRECTIONS: u16 = btn::UP | btn::DOWN | btn::LEFT | btn::RIGHT;
    const FIRST_REPEAT: Duration = Duration::from_millis(360);
    const REPEAT: Duration = Duration::from_millis(95);

    // Separate entry and release thresholds prevent jitter at the dead zone.
    // Axes have already been dead-zone corrected and scaled to ±127 by the device.
    fn stick(x: i8, y: i8, previous: u16) -> u16 {
        const ENGAGE: u8 = 64;
        const RELEASE: u8 = 40;
        const AXIS_MARGIN: u8 = 16;
        let horizontal = if x > 0 { btn::RIGHT } else { btn::LEFT };
        let vertical = if y > 0 { btn::UP } else { btn::DOWN };
        let (x, y) = (x.unsigned_abs(), y.unsigned_abs());
        if (previous == horizontal && x >= RELEASE && x + AXIS_MARGIN >= y)
            || (previous == vertical && y >= RELEASE && y + AXIS_MARGIN >= x)
        {
            previous
        } else if x.max(y) < ENGAGE {
            0
        } else if x > y {
            horizontal
        } else {
            vertical
        }
    }

    #[derive(Default)]
    pub(super) struct Repeat {
        held: u16,
        next: Option<Instant>,
    }

    impl Repeat {
        pub fn step(&mut self, input: ControllerInput, taps: u16, now: Instant) -> u16 {
            let dpad = (input.buttons | taps) & DIRECTIONS;
            let dir = if dpad != 0 {
                // Prefer the newly pressed direction for diagonal hats.
                let new = dpad & !self.held;
                let bits = if new.is_power_of_two() && taps & new != 0 {
                    new
                } else if dpad & self.held != 0 {
                    self.held
                } else {
                    dpad
                };
                bits.isolate_lowest_one()
            } else {
                stick(input.left_x, input.left_y, self.held)
            };
            if dir == 0 {
                *self = Self::default();
            } else if dir != self.held || dir & taps != 0 {
                self.held = dir;
                self.next = Some(now + FIRST_REPEAT);
                return dir;
            } else if self.next.is_some_and(|next| now >= next) {
                self.next = Some(now + REPEAT);
                return dir;
            }
            0
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn drift_diagonal_hysteresis_and_repeat() {
            let mut repeat = Repeat::default();
            let now = Instant::now();
            let mut pad = ControllerInput {
                left_y: 35,
                ..Default::default()
            };
            assert_eq!(repeat.step(pad, 0, now), 0);
            pad.left_y = 80;
            assert_eq!(repeat.step(pad, 0, now), btn::UP);
            pad.left_x = 82;
            assert_eq!(repeat.step(pad, 0, now), 0);
            assert_eq!(repeat.step(pad, 0, now + FIRST_REPEAT), btn::UP);
            pad.left_y = 49;
            assert_eq!(repeat.step(pad, 0, now + FIRST_REPEAT), btn::RIGHT);
            assert_eq!(repeat.step(pad, btn::DOWN, now + FIRST_REPEAT), btn::DOWN);
            assert_eq!(repeat.step(Default::default(), 0, now + FIRST_REPEAT), 0);
        }
    }
}
mod hints;
mod keyboard {
    //! Controller text entry leaves focus on the original GPUI input.
    use super::*;
    const ROWS: [&str; 5] = [
        "1234567890",
        "qwertyuiop",
        "asdfghjkl-",
        "zxcvbnm_./",
        ":@+!?=,#~%",
    ];

    #[derive(Default)]
    pub(super) struct Keyboard {
        row: usize,
        col: usize,
        caps: bool,
    }

    impl Keyboard {
        pub(super) fn handle(&mut self, pressed: u16, w: &Window, cx: &mut Context<Hub>) -> bool {
            let step = |i: usize, n: usize, prev: u16, next: u16| {
                (i + n + usize::from(pressed & next != 0) - usize::from(pressed & prev != 0)) % n
            };
            self.row = step(self.row, ROWS.len(), btn::UP, btn::DOWN);
            self.col = step(self.col, ROWS[0].len(), btn::LEFT, btn::RIGHT);
            if pressed & btn::B != 0 {
                return true;
            }
            if pressed & btn::Y != 0 {
                self.caps = !self.caps;
            }
            if pressed & btn::L1 != 0 {
                send_key("backspace", w, cx);
            }
            if pressed & btn::R1 != 0 {
                send_key("space", w, cx);
            }
            if pressed & btn::A != 0 {
                send_key(&self.letter(self.row, self.col), w, cx);
            }
            false
        }
        fn letter(&self, row: usize, col: usize) -> String {
            let c = ROWS[row].as_bytes()[col] as char;
            if self.caps { c.to_ascii_uppercase() } else { c }.to_string()
        }

        fn row(&self, row: usize, p: Palette) -> Div {
            let keys = (0..ROWS[row].len()).map(|col| {
                let selected = row == self.row && col == self.col;
                div()
                    .flex()
                    .justify_center()
                    .items_center()
                    .flex_1()
                    .min_w_0()
                    .h(px(38.))
                    .rounded_md()
                    .bg(if selected { p.accent } else { p.raised })
                    .text_color(if selected { p.on_action } else { p.text })
                    .text_size(px(17.))
                    .child(self.letter(row, col))
            });
            div().flex().gap_1().children(keys)
        }

        pub(super) fn render(&self, prompts: Prompts) -> Div {
            use crate::app::controller::PadButton::*;
            let p = prompts.p;
            let hint = div()
                .pt_2()
                .flex()
                .flex_wrap()
                .gap_3()
                .child(prompts.hint(prompts.dpad(), "Move"))
                .children(
                    [
                        (South, "Type"),
                        (North, "Shift"),
                        (LeftBumper, "Delete"),
                        (RightBumper, "Space"),
                        (East, "Done"),
                    ]
                    .map(|(button, label)| prompts.hint(prompts.glyph(button), label)),
                );
            let board = div()
                .w(px(590.))
                .max_w_full()
                .flex()
                .flex_col()
                .p_3()
                .gap_1()
                .rounded_lg()
                .bg(p.panel)
                .border_1()
                .border_color(p.border)
                .children((0..ROWS.len()).map(|row| self.row(row, p)))
                .child(hint);
            div()
                .absolute()
                .bottom_3()
                .left_0()
                .right_0()
                .flex()
                .justify_center()
                .child(board)
        }
    }
}
mod keys {
    use super::*;

    pub(super) fn text_entry(w: &Window) -> bool {
        w.context_stack()
            .iter()
            .any(|context| context.contains("Input") || context.contains("Terminal"))
    }

    fn key(key: &str, shift: bool, w: &mut Window, cx: &mut App) -> bool {
        let stroke = Keystroke {
            key: key.to_owned(),
            key_char: None,
            modifiers: Modifiers {
                shift,
                ..Default::default()
            },
        };
        let handled = w.dispatch_keystroke(stroke.clone(), cx);
        w.dispatch_event(PlatformInput::KeyUp(KeyUpEvent { keystroke: stroke }), cx);
        handled
    }

    // Mark the synthetic keystroke only while it is being dispatched. A real
    // keyboard or mouse event can take over on the very next event.
    fn forward(w: &Window, cx: &mut Context<Hub>, f: impl FnOnce(&mut Window, &mut App) + 'static) {
        let hub = cx.weak_entity();
        let focus = w.focused(cx);
        w.defer(cx, move |w, cx| {
            if w.is_window_active()
                && w.focused(cx) == focus
                && hub.update(cx, |hub, _| hub.input.forwarding = true).is_ok()
            {
                f(w, cx);
                _ = hub.update(cx, |hub, _| hub.input.forwarding = false);
            }
        });
    }

    pub(super) fn send_key(key_name: &str, w: &Window, cx: &mut Context<Hub>) {
        let name = key_name.to_owned();
        forward(w, cx, move |w, cx| {
            key(&name, false, w, cx);
        });
    }

    /// Deliver native navigation keys to the focused widget. GPUI Kit owns
    /// list selection, focus traps and revealing a tab stop inside a scroll area.
    pub(super) fn traverse(
        key_name: &'static str,
        backward: bool,
        w: &Window,
        cx: &mut Context<Hub>,
    ) {
        forward(w, cx, move |w, cx| {
            if key_name != "tab" && key(key_name, false, w, cx) {
                return;
            }
            if !key("tab", backward, w, cx) {
                if backward {
                    w.focus_prev(cx)
                } else {
                    w.focus_next(cx)
                }
            }
        });
    }

    pub(super) fn popup(w: &Window) -> bool {
        w.context_stack()
            .iter()
            .any(|ctx| ctx.contains("PopupMenu"))
    }
}
mod navigation;
mod routing {
    //! A device, session or focus handoff must not replay held controls.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub(super) enum Destination {
        Hub,
        Robot,
        Release,
    }

    #[derive(Default)]
    pub(super) struct Route {
        pub driving: Option<u64>,
        pub browsing: bool,
        pub wait_neutral: bool,
        previous: Option<Destination>,
    }

    impl Route {
        pub fn update(
            &mut self,
            driving: Option<u64>,
            workspace_active: bool,
            menu: bool,
            neutral: bool,
        ) -> Destination {
            if self.driving != driving {
                self.driving = driving;
                self.browsing = false;
                self.previous = None;
            }
            if driving.is_some()
                && workspace_active
                && menu
                && !self.wait_neutral
                && self.previous.is_some()
            {
                self.browsing = !self.browsing;
            }
            let target = if driving.is_some() && workspace_active && !self.browsing {
                Destination::Robot
            } else {
                Destination::Hub
            };
            if self.previous.replace(target) != Some(target) {
                self.wait_neutral = true;
            }
            if self.wait_neutral {
                self.wait_neutral = !neutral;
                return Destination::Release;
            }
            target
        }
    }

    #[cfg(test)]
    mod tests {
        use super::{Destination::*, Route};

        #[test]
        fn driver_handoffs_require_release_even_across_modals_and_sessions() {
            let mut route = Route::default();
            let sim = Some(1);
            assert_eq!(route.update(sim, true, false, true), Release);
            assert_eq!(route.update(sim, true, false, false), Robot);
            assert_eq!(route.update(sim, false, false, false), Release);
            assert_eq!(route.update(sim, false, false, true), Release);
            assert_eq!(route.update(sim, false, false, false), Hub);
            assert_eq!(route.update(sim, true, false, false), Release);
            assert_eq!(route.update(sim, true, false, true), Release);
            assert_eq!(route.update(sim, true, false, false), Robot);
            assert_eq!(route.update(Some(2), true, false, false), Release);
        }

        #[test]
        fn browsing_survives_settings_until_explicit_resume() {
            let mut route = Route::default();
            let sim = Some(1);
            route.update(sim, true, false, true);
            assert_eq!(route.update(sim, true, true, true), Release);
            assert_eq!(route.update(sim, false, false, false), Hub);
            assert_eq!(route.update(sim, true, false, false), Hub);
            assert_eq!(route.update(sim, true, true, false), Release);
            assert_eq!(route.update(sim, true, false, true), Release);
            assert_eq!(route.update(sim, true, false, false), Robot);
        }
    }
}
mod tabs {
    use super::*;
    use crate::{shell::Page, workspaces::settings::NAV_GROUPS};

    fn adjacent<T: Copy + Eq>(items: &[T], current: T, forward: bool) -> Option<T> {
        let len = items.len();
        let index = match items.iter().position(|&item| item == current) {
            _ if len == 0 => return None,
            Some(i) if forward => (i + 1) % len,
            Some(i) => (i + len - 1) % len,
            None if forward => 0,
            None => len - 1,
        };
        Some(items[index])
    }

    impl Hub {
        pub(super) fn cycle_tab(&mut self, forward: bool, w: &mut Window, cx: &mut Context<Self>) {
            if self.settings.open {
                let sections: Vec<_> = NAV_GROUPS
                    .iter()
                    .flat_map(|group| group.sections.iter().copied())
                    .collect();
                if let Some(section) = adjacent(&sections, self.settings.section, forward) {
                    self.jump_to_setting(section, None, w, cx);
                }
                return;
            }
            // Treat each Field session as one stop, so the bumpers never trap the
            // user in a multi-session workspace. Include the launcher without a project.
            let model = &self.model;
            let mut tabs = Vec::new();
            for page in Page::ALL {
                if page == Page::Field && !model.field.tabs.is_empty() {
                    tabs.extend(model.field.attached().map(|tab| (page, Some(tab.id))));
                } else if Command::Navigate(page).enabled(self) {
                    tabs.push((page, None));
                }
            }
            let current = (
                model.page,
                model.field.active.filter(|_| model.page == Page::Field),
            );
            if let Some((page, id)) = adjacent(&tabs, current, forward) {
                self.focus.focus(w, cx);
                if let Some(id) = id {
                    self.dispatch(Command::FocusTab(id), w, cx);
                } else {
                    self.dispatch(Command::Navigate(page), w, cx);
                }
            }
        }
    }

    #[cfg(test)]
    mod tests {
        use super::adjacent;

        #[test]
        fn tabs_wrap_both_ways_and_recover_from_closed_selection() {
            let tabs = [11, 12, 13];
            assert_eq!(adjacent(&tabs, 11, false), Some(13));
            assert_eq!(adjacent(&tabs, 13, true), Some(11));
            assert_eq!(adjacent(&tabs, 12, false), Some(11));
            assert_eq!(adjacent(&tabs, 14, true), Some(11));
            assert_eq!(adjacent(&[], 14, true), None);
        }
    }
}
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
