//! Top-bar firmware Build, Upload, and Run action buttons.
use super::*;
use crate::theme::ui_px;

impl Hub {
    pub(super) fn deploy_bar(&self, p: Palette, icon_only: bool, cx: &Context<Self>) -> Div {
        let m = &self.model;
        let build_blocked = m.build_blocked();
        let pipe_blocked = m.pipeline_blocked();
        let build_tip = build_blocked.map_or_else(|| m.build_tooltip(), str::to_owned);
        let upload_tip = pipe_blocked.map_or_else(|| m.upload_tooltip(), str::to_owned);
        let run_tip = pipe_blocked.map_or_else(|| m.run_tooltip(), str::to_owned);

        let action_btn = |id: &'static str,
                          label: &'static str,
                          enabled: bool,
                          tip: String,
                          glyph: AnyElement,
                          accent: Option<Rgba>,
                          on_click: fn(&mut Model)| {
            let text_color = if !enabled {
                p.dim
            } else {
                accent.unwrap_or(p.text)
            };
            div()
                .id(id)
                .flex()
                .flex_none()
                .items_center()
                .justify_center()
                .gap_1p5()
                .h(ui_px(28.))
                .px(if icon_only { px(8.) } else { px(10.) })
                .rounded_md()
                .text_size(ui_px(12.))
                .font_weight(FontWeight::MEDIUM)
                .text_color(text_color)
                .when(!enabled, |el| el.opacity(0.45))
                .when(enabled, |el| {
                    el.cursor_pointer()
                        .hover(move |s| s.bg(p.raised))
                        .on_click(cx.listener(move |hub, _, window, cx| {
                            hub.focus.focus(window, cx);
                            hub.menu = None;
                            on_click(&mut hub.model);
                            cx.notify();
                        }))
                })
                .tooltip(move |w, cx| {
                    gpui_component::tooltip::Tooltip::new(tip.clone()).build(w, cx)
                })
                .child(glyph)
                .when(!icon_only, |el| el.child(label))
        };

        let mut group = div()
            .flex()
            .flex_none()
            .items_center()
            .gap_0p5()
            .p_0p5()
            .rounded_md()
            .bg(p.bg)
            .border_1()
            .border_color(p.border);

        if let Some(build) = m.active_build() {
            let sim_tab = build.sim_tab;
            let cancel_tip = if sim_tab.is_some() {
                "Cancel simulation build"
            } else {
                "Cancel firmware operation"
            };
            return group
                .child(
                    div()
                        .id("deploy-progress")
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .h(ui_px(28.))
                        .px_2()
                        .rounded_md()
                        .cursor_pointer()
                        .text_size(ui_px(12.))
                        .text_color(p.accent)
                        .hover(move |s| s.bg(p.raised))
                        .tooltip(|w, cx| {
                            gpui_component::tooltip::Tooltip::new("Show terminal output")
                                .build(w, cx)
                        })
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.model.terminal.reveal();
                            cx.notify();
                        }))
                        .child(icon("terminal", p.accent))
                        .when(!icon_only, |el| el.child(build.label)),
                )
                .child(
                    div()
                        .id("deploy-cancel")
                        .flex()
                        .items_center()
                        .justify_center()
                        .gap_1()
                        .h(ui_px(28.))
                        .px_2()
                        .rounded_md()
                        .cursor_pointer()
                        .text_size(ui_px(12.))
                        .text_color(p.red)
                        .hover(move |s| s.bg(p.raised))
                        .tooltip(move |w, cx| {
                            gpui_component::tooltip::Tooltip::new(cancel_tip).build(w, cx)
                        })
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.cancel_active_build(sim_tab);
                            cx.notify();
                        }))
                        .child(icon("stop", p.red))
                        .when(!icon_only, |el| el.child("Cancel")),
                );
        }

        group = group
            .child(action_btn(
                "top-build",
                "Build",
                build_blocked.is_none(),
                build_tip,
                icon(
                    "build",
                    if build_blocked.is_none() {
                        p.muted
                    } else {
                        p.dim
                    },
                )
                .into_any_element(),
                None,
                Model::start_build,
            ))
            .child(div().w_px().h(ui_px(16.)).bg(p.border))
            .child(action_btn(
                "top-upload",
                "Upload",
                pipe_blocked.is_none(),
                upload_tip,
                icon(
                    "upload",
                    if pipe_blocked.is_none() {
                        p.muted
                    } else {
                        p.dim
                    },
                )
                .into_any_element(),
                None,
                Model::start_upload,
            ))
            .child(div().w_px().h(ui_px(16.)).bg(p.border))
            .child(action_btn(
                "top-run",
                "Run",
                pipe_blocked.is_none(),
                run_tip,
                icons::icon_sized(
                    "play",
                    if pipe_blocked.is_none() {
                        p.green
                    } else {
                        p.dim
                    },
                    14.,
                )
                .into_any_element(),
                Some(p.green),
                Model::start_run,
            ));
        group
    }
}
