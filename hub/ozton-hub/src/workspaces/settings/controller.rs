//! Controller bindings only affect the Hub interface.
mod callouts;
mod diagram;
mod editor;

use gpui_base::A11yDisabledExt as _;

use super::{primitives::toggle_switch, *};
use crate::{
    app::controller::{
        Layout,
        PadButton::{self, *},
    },
    ui::{gamepad::Prompts, interactive},
};

impl Hub {
    pub(super) fn controller_settings(
        &mut self,
        p: Palette,
        width: f32,
        w: &Window,
        cx: &Context<Self>,
    ) -> Div {
        let prompts = self.controller_prompts(p);
        let prefs = &self.model.prefs.controller;
        let layouts = super::presets::preset_choices(
            "pad-layout",
            &Layout::OPTIONS,
            prefs.selected_layout(self.navigation_layout()),
            p,
            cx,
            |hub, layout| {
                hub.settings.editing_button = None;
                let detected = hub.navigation_layout();
                hub.model.prefs.controller.set_layout(detected, layout);
            },
        );
        let header = div()
            .flex()
            .items_center()
            .flex_wrap()
            .gap_3()
            .child(
                div()
                    .flex_1()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(div().flex_none().size(ui_px(7.)).rounded_full().bg(
                        if self.model.gamepads.count() > 0 {
                            p.green
                        } else {
                            p.dim
                        },
                    ))
                    .child(self.navigation_device_label()),
            )
            .child("Show hints")
            .child(toggle_switch(
                "pad-hints",
                !prefs.hide_hints,
                true,
                cx,
                |hub, _, _| {
                    let settings = &mut hub.model.prefs.controller;
                    settings.hide_hints = !settings.hide_hints;
                    hub.model.persist_preferences();
                },
            ));
        let reset = Button::Quiet
            .component("pad-reset", prefs.bindings != Default::default(), p)
            .child(icon_sized("rotate_ccw", p.muted, 14.))
            .child("Reset buttons")
            .on_click(cx.listener(|hub, _, _, cx| {
                hub.model.prefs.controller.bindings = Default::default();
                hub.settings.editing_button = None;
                hub.model.persist_preferences();
                cx.notify();
            }));
        div()
            .flex()
            .flex_col()
            .gap_3()
            .text_color(p.muted)
            .text_size(ui_px(13.))
            .child(header)
            .child(layouts)
            .child(self.binding_editor(prompts, width, w, cx))
            .child(
                div()
                    .flex()
                    .items_center()
                    .flex_wrap()
                    .gap_2()
                    .child(div().flex_1().child(
                        "Choose an action or button to remap it. Your robot sets the driving controls.",
                    ))
                    .child(reset),
            )
            .child(fixed_controls(prompts))
    }
}

fn fixed_controls(g: Prompts) -> Div {
    let mut fixed = vec![
        g.hint(g.dpad(), "Navigate"),
        g.hint(g.stick(false), "Navigate"),
        g.hint(g.stick(true), "Orbit view"),
        g.hint(g.menu(), "Settings / drive"),
    ];
    if g.layout != Layout::Vex {
        fixed.extend([
            g.hint(g.stick_press(false), "Sim fullscreen"),
            g.hint(g.stick_press(true), "Quick actions"),
            g.hint(g.view(), "Settings"),
        ]);
    }
    div()
        .border_t_1()
        .border_color(g.p.border)
        .pt_3()
        .flex()
        .flex_wrap()
        .gap_x_4()
        .gap_y_2()
        .children(fixed)
}
