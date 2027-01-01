//! Keep the shortcut guide in sync with the active mouse bindings.
use super::{
    primitives::{section_block, setting_row, toggle_switch},
    *,
};
use crate::{
    app::mouse::{Chord, Motion, MousePreset},
    ui::KbdGroup,
};

impl Hub {
    pub(super) fn mouse_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let prefs = &self.model.prefs;
        let preset = prefs.mouse_preset;
        let highlighted = self.settings.highlighted_id;
        let choices = super::presets::preset_choices(
            "mouse-preset",
            &MousePreset::OPTIONS,
            preset,
            p,
            cx,
            |hub, next| {
                hub.model.prefs.mouse_preset = next;
            },
        );
        let bindings =
            div()
                .flex()
                .flex_wrap()
                .gap_x_5()
                .gap_y_2()
                .children(preset.bindings().iter().map(|&(motion, chord)| {
                    let action = match motion {
                        Motion::Orbit => "Orbit",
                        Motion::Pan => "Pan",
                        Motion::Zoom => "Zoom",
                    };
                    let keys = match chord {
                        Chord::Right => "Right drag",
                        Chord::CtrlRight => "Ctrl+Right drag",
                        Chord::Middle => "Middle drag",
                        Chord::ShiftMiddle => "Shift+Middle drag",
                        Chord::CtrlMiddle => "Ctrl+Middle drag",
                    };
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .text_size(ui_px(12.))
                        .text_color(p.muted)
                        .child(action)
                        .child(KbdGroup::from_shortcut(keys, p))
                }));
        let guide = div()
            .py_2()
            .flex()
            .flex_col()
            .gap_3()
            .when(highlighted == Some("viewport-mouse"), |el| {
                el.border_l_2().border_color(p.accent).pl_2()
            })
            .child(choices)
            .child(bindings);
        let wheel = setting_row(
            "Reverse wheel zoom",
            if prefs.reverse_wheel_zoom {
                "Scroll down to zoom in. Pinch direction stays the same."
            } else {
                "Scroll up to zoom in. Pinch direction stays the same."
            },
            highlighted == Some("viewport-wheel"),
            toggle_switch(
                "reverse-wheel-zoom",
                prefs.reverse_wheel_zoom,
                true,
                cx,
                |hub, _, _| {
                    hub.model.prefs.reverse_wheel_zoom = !hub.model.prefs.reverse_wheel_zoom;
                    hub.model.persist_preferences();
                },
            ),
            p,
        );
        section_block(
 "Mouse navigation",
 Some("Robot and Field share these controls. Double-click the middle button to fit the scene."),
 vec![guide.into_any_element(),wheel.into_any_element()],
 p,
 )
    }
}
