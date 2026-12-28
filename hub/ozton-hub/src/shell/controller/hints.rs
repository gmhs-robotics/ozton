use super::*;
use crate::{app::controller::PadButton::*, theme::ui_px};

impl Hub {
    pub(crate) fn controller_prompts(&self, p: Palette) -> Prompts {
        let settings = self.model.prefs.controller;
        let layout = match settings.layout {
            Layout::Auto => self.controller.detected,
            selected => selected,
        };
        Prompts {
            layout,
            bindings: settings.bindings,
            p,
        }
    }

    pub(crate) fn navigation_prompts(&self, p: Palette) -> Option<Prompts> {
        let nav = &self.controller;
        (self.using_gamepad()
            && !self.model.prefs.controller.hide_hints
            && nav.keyboard.is_none()
            && !nav.route.wait_neutral
            && (nav.route.driving.is_none() || nav.route.browsing || !self.input.active)
            && self.can_cycle())
        .then(|| self.controller_prompts(p))
    }

    pub(crate) fn tab_prompts(&self, p: Palette) -> Option<Div> {
        self.navigation_prompts(p)
            .map(|g| g.pair(LeftBumper, RightBumper))
    }

    pub(in crate::shell) fn controller_hints(&self, p: Palette, w: &Window) -> Option<Div> {
        let nav = &self.controller;
        if !nav.connected() || nav.keyboard.is_some() {
            return None;
        }
        let g = self.controller_prompts(p);
        let bar = div()
            .w_full()
            .flex_none()
            .flex()
            .items_center()
            .justify_center()
            .flex_wrap()
            .gap_x_4()
            .gap_y_1()
            .px_2()
            .py_1p5()
            .border_t_1()
            .border_color(p.border)
            .bg(p.panel);
        let status = |label| {
            div()
                .text_size(ui_px(12.))
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(p.accent)
                .child(label)
        };
        if nav.route.wait_neutral {
            return Some(bar.child(status("Release sticks and buttons")));
        }
        if self.settings.editing_button.is_some() {
            return Some(
                bar.child(status("Press a face button, bumper or trigger"))
                    .child(g.hint(g.menu(), "Cancel")),
            );
        }
        if nav.route.driving.is_some() && self.input.active {
            return Some(
                bar.child(status("Driving"))
                    .child(g.hint(g.menu(), "Navigate Hub")),
            );
        }
        let resume = nav.route.browsing && self.can_cycle() && !self.settings.open;
        if self.model.prefs.controller.hide_hints {
            return resume.then(|| bar.child(g.hint(g.menu(), "Resume driving")));
        }
        if !self.using_gamepad() && !resume {
            return (self.model.project.is_none()
                && self.model.page == crate::shell::Page::Robot
                && self.can_cycle()
                && !self.settings.open)
                .then(|| {
                    bar.child(g.hint(g.dpad(), "Navigate"))
                        .child(g.hint(g.glyph(North), "Quick actions"))
                });
        }
        if self.settings.capturing_shortcut.is_some() {
            return Some(bar.child(g.hint(g.glyph(East), "Cancel shortcut")));
        }
        let width = f32::from(w.viewport_size().width) / self.model.prefs.ui_scale();
        let palette = self.model.palette_open && self.picker.is_none();
        let popup = keys::popup(w);
        let cycle = self.can_cycle() && !popup;
        let text = keys::text_entry(w);
        let mut bar = bar
            .child(g.hint(g.dpad(), "Move"))
            .child(g.hint(g.glyph(South), "Select"))
            .child(g.hint(g.glyph(East), "Back"))
            .when(text, |el| el.child(g.hint(g.glyph(West), "Keyboard")))
            .when(cycle || palette, |el| {
                let label = if palette {
                    "Groups"
                } else if self.settings.open {
                    "Sections"
                } else {
                    "Tabs"
                };
                el.child(g.hint(g.pair(LeftBumper, RightBumper), label))
            })
            .when(cycle, |el| {
                el.child(g.hint(g.glyph(North), "Quick actions"))
            })
            .when(!popup && !palette && (text || width >= 880.), |el| {
                el.child(g.hint(g.pair(LeftTrigger, RightTrigger), "Focus"))
            });
        if resume {
            bar = bar.child(g.hint(g.menu(), "Resume driving"));
        } else if cycle && !self.settings.open {
            bar = bar.child(g.hint(g.menu(), "Settings"));
        }
        if cycle && !self.settings.open && self.driver_target().is_some() && g.layout != Layout::Vex
        {
            bar = bar.child(g.hint(
                g.stick_press(false),
                if self.driver_id().is_some() {
                    "Exit fullscreen"
                } else {
                    "Fullscreen"
                },
            ));
        }
        Some(bar)
    }

    pub(in crate::shell) fn controller_overlay(&self, p: Palette) -> Option<Div> {
        self.controller
            .keyboard
            .as_ref()
            .map(|keys| keys.render(self.controller_prompts(p)))
    }
}
