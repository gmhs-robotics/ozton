//! Top-bar firmware Build, Upload, and Run action buttons.
use super::*;
use crate::{desktop_shell::controls::Button, theme::ui_px};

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
            Button::Quiet
                .render(id, enabled, p)
                .px(if icon_only { ui_px(7.) } else { ui_px(9.) })
                .text_color(text_color)
                .when(enabled, |el| {
                    el.on_click(cx.listener(move |hub, _, window, cx| {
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

        let mut group = div().flex().flex_none().items_center().gap_0p5();

        if let Some(build) = m.active_build() {
            let sim_tab = build.sim_tab;
            let cancel_tip = if sim_tab.is_some() {
                "Cancel simulation build"
            } else {
                "Cancel firmware operation"
            };
            return group
                .child(
                    Button::Quiet
                        .render("deploy-progress", true, p)
                        .text_color(p.accent)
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
                    Button::Quiet
                        .render("deploy-cancel", true, p)
                        .text_color(p.danger)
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
                "Upload & Run",
                pipe_blocked.is_none(),
                run_tip,
                div()
                    .flex()
                    .items_center()
                    .when(icon_only, |el| {
                        el.child(icon(
                            "upload",
                            if pipe_blocked.is_none() {
                                p.muted
                            } else {
                                p.dim
                            },
                        ))
                    })
                    .child(icons::icon_sized(
                        "play",
                        if pipe_blocked.is_none() {
                            p.green
                        } else {
                            p.dim
                        },
                        14.,
                    ))
                    .into_any_element(),
                Some(p.green),
                Model::start_run,
            ));
        group
    }
}
