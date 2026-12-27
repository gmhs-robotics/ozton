mod editor;
use super::{
    primitives::{section_block, setting_row, toggle_switch},
    *,
};
use crate::{app::controller::Layout, ui::gamepad::Prompts};

impl Hub {
    pub(super) fn controller_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let prompts = self.controller_prompts(p);
        let prefs = self.model.prefs.controller;
        let layouts = div()
            .flex()
            .flex_wrap()
            .gap_1()
            .children(Layout::OPTIONS.map(|(layout, name)| {
                let style = if prefs.layout == layout {
                    Button::Selected
                } else {
                    Button::Quiet
                };
                style
                    .component(("pad-layout", layout as usize), true, p)
                    .label(name)
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.model.prefs.controller.layout = layout;
                        hub.model.persist_preferences();
                        cx.notify();
                    }))
            }));
        let display = section_block(
            "Button prompts",
            Some(
                "These settings only affect Hub. The selected robot defines its driving controls.",
            ),
            vec![
                setting_row(
                    "Controller layout",
                    self.model.gamepads.status(),
                    self.settings.highlighted_id == Some("controller-ui"),
                    layouts,
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Show hints",
                    "Show available controls along the bottom of the window.",
                    false,
                    toggle_switch("pad-hints", !prefs.hide_hints, true, cx, |hub, _, _| {
                        let settings = &mut hub.model.prefs.controller;
                        settings.hide_hints = !settings.hide_hints;
                        hub.model.persist_preferences();
                    }),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        div()
            .flex()
            .flex_col()
            .gap_6()
            .child(display)
            .child(self.binding_editor(prompts, cx))
            .child(fixed_controls(prompts))
    }
}

fn fixed_controls(prompts: Prompts) -> Div {
    let p = prompts.p;
    let mut fixed = vec![
        (
            "Navigate",
            "Move between controls, list items and keyboard letters.",
            prompts.dpad(),
        ),
        (
            "Pointer",
            "Move the pointer for precise selection and dragging.",
            prompts.stick(false),
        ),
        (
            "Scroll",
            "Scroll vertically or horizontally at the pointer.",
            prompts.stick(true),
        ),
        (
            "Menu",
            "Open settings. During driver control, switch between Hub and driving.",
            prompts.menu(),
        ),
    ];
    if prompts.layout != Layout::Vex {
        fixed.extend([
            (
                "Fullscreen",
                "Press the left stick in a simulation.",
                prompts.stick_press(false),
            ),
            (
                "Context menu",
                "Press the right stick at the pointer.",
                prompts.stick_press(true),
            ),
            (
                "Settings",
                "Open or close settings while navigating.",
                prompts.view(),
            ),
        ]);
    }
    let fixed = fixed
        .into_iter()
        .map(|(title, detail, glyph)| {
            setting_row(title, detail, false, glyph, p).into_any_element()
        })
        .collect();
    section_block("Sticks and system buttons", None, fixed, p)
}
