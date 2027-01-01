use gpui_component::{
    popover::{Popover, PopoverState},
    scroll::ScrollableElement as _,
};

use super::*;

impl Hub {
    pub(super) fn firmware_popover(&self, run: bool, p: Palette, cx: &Context<Self>) -> Popover {
        let (id, label) = if run {
            ("run-options", "Run options")
        } else {
            ("upload-options", "Build settings")
        };
        let owner = cx.entity().downgrade();
        let focus_owner = owner.clone();
        Popover::new(id)
            .appearance(false)
            .anchor(Anchor::TopRight)
            .trigger(
                Button::Quiet
                    .component_sized((id, 0usize), ButtonSize::Sm, true, p)
                    .accessibility_label(label)
                    .tooltip(label)
                    .px_0()
                    .w(ui_px(21.))
                    .child(icon_sized("down", p.muted, 12.)),
            )
            .on_open_change(move |open, _, cx| {
                if *open {
                    _ = focus_owner.update(cx, |hub, _| hub.release_held_input());
                }
            })
            .content(move |_, window, cx| {
                let popup = cx.entity();
                let height = (window.viewport_size().height - px(130.)).max(px(100.));
                owner
                    .update(cx, |hub, cx| {
                        let panel = div()
                            .flex()
                            .flex_col()
                            .bg(p.panel)
                            .text_color(p.text)
                            .text_size(ui_px(13.))
                            .rounded_lg()
                            .shadow_lg()
                            .border_1()
                            .border_color(p.border);
                        if run {
                            panel.w(ui_px(268.)).p_1().children(
                                [RunMode::Run, RunMode::Connect]
                                    .into_iter()
                                    .map(|mode| hub.run_choice(mode, popup.clone(), p, cx)),
                            )
                        } else {
                            panel
                                .w(ui_px(376.))
                                .child(
                                    div()
                                        .px_4()
                                        .py_2()
                                        .border_b_1()
                                        .border_color(p.border)
                                        .font_weight(FontWeight::MEDIUM)
                                        .child("Build settings"),
                                )
                                .child(
                                    div()
                                        .max_h(height)
                                        .px_4()
                                        .child(hub.firmware_controls(p, cx))
                                        .overflow_y_scrollbar(),
                                )
                        }
                    })
                    .unwrap_or_else(|_| div())
            })
    }

    fn run_choice(
        &self,
        mode: RunMode,
        popup: Entity<PopoverState>,
        p: Palette,
        cx: &Context<Self>,
    ) -> impl IntoElement {
        let blocked = self.model.run_blocked(mode);
        let (glyph, hint) = match mode {
            RunMode::Run => ("play", "Upload and start the program"),
            RunMode::Connect => ("usb", "Start and record live USB logs"),
        };
        let selected = mode == self.model.prefs.run_mode;
        Button::Quiet
            .component(mode.label(), blocked.is_none(), p)
            .h_auto()
            .w_full()
            .justify_start()
            .p_2()
            .gap_3()
            .child(icon_sized(
                glyph,
                if blocked.is_some() { p.dim } else { p.green },
                16.,
            ))
            .child(
                div()
                    .flex()
                    .flex_col()
                    .flex_1()
                    .items_start()
                    .gap_0p5()
                    .child(mode.label())
                    .child(div().text_size(ui_px(12.)).text_color(p.muted).child(hint)),
            )
            .when(selected, |el| el.child(icon_sized("check", p.accent, 14.)))
            .when_some(blocked, |el, reason| el.tooltip(reason))
            .on_click(cx.listener(move |hub, _, w, cx| {
                popup.update(cx, |s, cx| s.dismiss(w, cx));
                hub.dispatch(Command::RunWithMode(mode), w, cx);
            }))
    }
}
