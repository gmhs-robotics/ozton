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
        (nav.connected()
            && !self.model.prefs.controller.hide_hints
            && nav.keyboard.is_none()
            && !nav.route.wait_neutral
            && (nav.route.driving.is_none() || nav.route.browsing || !self.keys.active)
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
        if self.model.prefs.controller.hide_hints {
            return (nav.route.browsing && !self.settings.open)
                .then(|| bar.child(g.hint(g.menu(), "Resume driving")));
        }
        if nav.route.wait_neutral {
            return Some(bar.child(status("Release sticks and buttons")));
        }
        if nav.route.driving.is_some() && self.keys.active {
            return Some(
                bar.child(status("Driving"))
                    .child(g.hint(g.menu(), "Navigate Hub")),
            );
        }
        if self.settings.editing_button.is_some() {
            return Some(
                bar.child(status("Press a face button, bumper or trigger"))
                    .child(g.hint(g.menu(), "Cancel")),
            );
        }
        if self.settings.capturing_shortcut.is_some() {
            return Some(bar.child(g.hint(g.glyph(East), "Cancel shortcut")));
        }
        let width = f32::from(w.viewport_size().width) / self.model.prefs.ui_scale();
        let workspace = self.can_cycle() && !self.settings.open;
        let mut bar = bar
            .when(nav.route.browsing && workspace, |el| {
                el.child(g.hint(g.menu(), "Resume driving"))
            })
            .child(g.hint(
                g.glyph(South),
                if nav.pointer.active() {
                    "Click / drag"
                } else {
                    "Select"
                },
            ))
            .child(g.hint(g.glyph(East), "Back"))
            .child(g.hint(g.dpad(), "Move"))
            .when_some(self.tab_prompts(p), |el, tabs| {
                el.child(g.hint(
                    tabs,
                    if self.settings.open {
                        "Sections"
                    } else {
                        "Tabs"
                    },
                ))
            })
            .when(self.focus.is_rendered(w) && keys::text_entry(w), |el| {
                el.child(g.hint(g.glyph(West), "Keyboard"))
            });
        if workspace {
            bar = bar.child(g.hint(g.glyph(North), "Quick actions"));
            if self.driver_target().is_some() && g.layout != Layout::Vex {
                bar = bar.child(g.hint(
                    g.stick_press(false),
                    if self.driver_id().is_some() {
                        "Exit fullscreen"
                    } else {
                        "Fullscreen"
                    },
                ));
            }
            if !nav.route.browsing {
                bar = bar.child(g.hint(g.menu(), "Settings"));
            }
        }
        if width >= 820. {
            bar = bar
                .child(g.hint(g.stick(false), "Pointer"))
                .child(g.hint(g.stick(true), "Scroll"));
        }
        if workspace && nav.pointer.active() && g.layout != Layout::Vex {
            bar = bar.child(g.hint(g.stick_press(true), "Context menu"));
        }
        if width >= 1050. {
            bar = bar.child(g.hint(g.pair(LeftTrigger, RightTrigger), "Focus"));
        }
        Some(bar)
    }

    pub(in crate::shell) fn controller_overlay(&self, p: Palette) -> Option<Div> {
        let nav = &self.controller;
        if let Some(keys) = &nav.keyboard {
            return Some(keys.render(self.controller_prompts(p)));
        }
        let pos = nav.pointer.visible()?;
        Some(
            div()
                .absolute()
                .left(pos.x - px(8.))
                .top(pos.y - px(8.))
                .size(px(16.))
                .rounded_full()
                .border_2()
                .border_color(p.on_action)
                .bg(p.accent)
                .flex()
                .items_center()
                .justify_center()
                .child(div().rounded_full().size(px(5.)).bg(p.on_action)),
        )
    }
}
