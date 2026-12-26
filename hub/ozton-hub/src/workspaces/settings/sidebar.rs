//! Left navigation sidebar inside the Settings pop-out modal
//! (ported from T3 Code's `SettingsSidebarNav.tsx`).
use gpui::{prelude::*, *};
use gpui_component::input::Input;

use super::{
    model::{search_settings, SettingsSection, NAV_GROUPS},
    primitives::kbd_cap,
};
use crate::{
    shell::Hub,
    theme::{ui_px, Palette},
    ui::{self as controls, icons::icon_sized},
};

impl Hub {
    pub(super) fn render_settings_sidebar(
        &mut self,
        p: Palette,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let search_input = self.ensure_settings_search(w, cx);
        let query = search_input.read(cx).value().to_string();
        let is_searching = !query.trim().is_empty();
        let results = if is_searching {
            search_settings(&query)
        } else {
            Vec::new()
        };
        if !results.is_empty() && self.settings.active_result >= results.len() {
            self.settings.active_result = results.len() - 1;
        }
        let active_result = self.settings.active_result;
        let active_section = self.settings.section;
        let has_error = self.model.feedback.has_error();

        let search_bar = div().px_2p5().pt_2p5().pb_2().flex_none().child(
            div()
                .h(ui_px(34.))
                .px_2p5()
                .rounded_lg()
                .flex()
                .items_center()
                .gap_2()
                .bg(p.bg)
                .border_1()
                .border_color(p.border)
                .child(icon_sized("search", p.dim, 14.))
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .child(Input::new(&search_input).appearance(false)),
                )
                .when_else(
                    is_searching,
                    |el| {
                        el.child(
                            div()
                                .id("settings-search-clear")
                                .size(ui_px(20.))
                                .rounded_sm()
                                .flex()
                                .items_center()
                                .justify_center()
                                .cursor_pointer()
                                .hover(move |s| s.bg(p.raised))
                                .child(icon_sized("close", p.dim, 12.))
                                .on_click(cx.listener(|hub, _, w, cx| {
                                    hub.clear_settings_search(w, cx);
                                    hub.focus_settings_search(w, cx);
                                    cx.notify();
                                })),
                        )
                    },
                    |el| el.child(kbd_cap("/", p)),
                ),
        );

        let mut list = div()
            .id("settings-nav-scroll")
            .flex_1()
            .min_h_0()
            .overflow_y_scroll()
            .px_2()
            .pb_3()
            .flex()
            .flex_col()
            .gap_1();

        if is_searching {
            if results.is_empty() {
                list = list.child(
                    div()
                        .px_2()
                        .py_6()
                        .text_center()
                        .text_size(ui_px(12.))
                        .text_color(p.dim)
                        .child("No settings found"),
                );
            } else {
                for (idx, item) in results.into_iter().enumerate() {
                    let selected = idx == active_result;
                    let target_section = item.section;
                    let target_id = item.id;
                    list = list.child(
                        div()
                            .id(("settings-result", idx))
                            .flex_none()
                            .map(|el| controls::interactive(el, p))
                            .flex()
                            .items_center()
                            .gap_2p5()
                            .px_2p5()
                            .py_1p5()
                            .rounded_lg()
                            .when(selected, |el| el.bg(p.raised))
                            .hover(move |s| s.bg(p.raised))
                            .child(icon_sized(
                                target_section.icon(),
                                if selected { p.text } else { p.dim },
                                15.,
                            ))
                            .child(
                                div()
                                    .flex_1()
                                    .min_w_0()
                                    .flex()
                                    .flex_col()
                                    .child(
                                        div()
                                            .truncate()
                                            .text_size(ui_px(13.))
                                            .font_weight(FontWeight::MEDIUM)
                                            .text_color(p.text)
                                            .child(item.title),
                                    )
                                    .child(
                                        div()
                                            .truncate()
                                            .text_size(ui_px(11.))
                                            .text_color(p.dim)
                                            .child(target_section.label()),
                                    ),
                            )
                            .on_mouse_move(cx.listener(move |hub, _, _, cx| {
                                if hub.settings.active_result != idx {
                                    hub.settings.active_result = idx;
                                    cx.notify();
                                }
                            }))
                            .on_click(cx.listener(move |hub, _, w, cx| {
                                hub.jump_to_setting(target_section, Some(target_id), w, cx);
                                cx.notify();
                            })),
                    );
                }
            }
        } else {
            if has_error {
                list = list.child(
                    div()
                        .id("settings-attention-banner")
                        .mb_2()
                        .px_2p5()
                        .py_2()
                        .rounded_lg()
                        .flex()
                        .items_center()
                        .gap_2()
                        .cursor_pointer()
                        .hover(move |s| s.bg(p.raised))
                        .child(icon_sized("alert", p.yellow, 14.))
                        .child(
                            div()
                                .flex_1()
                                .min_w_0()
                                .truncate()
                                .text_size(ui_px(12.))
                                .text_color(p.muted)
                                .child("Recent error in diagnostics"),
                        )
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.settings.section = SettingsSection::Diagnostics;
                            hub.settings.highlighted_id = Some("diagnostics-journal");
                            hub.settings.capturing_shortcut = None;
                            hub.settings.shortcut_conflict = None;
                            cx.notify();
                        })),
                );
            }

            for (g_idx, group) in NAV_GROUPS.iter().enumerate() {
                if let Some(heading) = group.heading {
                    list = list.child(
                        div()
                            .px_2p5()
                            .pt(px(if g_idx == 0 { 4. } else { 14. }))
                            .pb_1()
                            .text_size(ui_px(11.))
                            .font_weight(FontWeight::MEDIUM)
                            .text_color(p.dim)
                            .child(heading),
                    );
                }
                for &section in group.sections {
                    let active = section == active_section;
                    list = list.child(
                        div()
                            .id(("settings-nav", section as usize))
                            .flex_none()
                            .map(|el| controls::interactive(el, p))
                            .role(Role::Button)
                            .aria_label(section.label())
                            .aria_selected(active)
                            .h(ui_px(32.))
                            .px_2p5()
                            .rounded_lg()
                            .flex()
                            .items_center()
                            .gap_2p5()
                            .when(active, |el| el.bg(p.raised))
                            .hover(move |s| s.bg(p.raised))
                            .child(icon_sized(
                                section.icon(),
                                if active { p.text } else { p.dim },
                                15.,
                            ))
                            .child(
                                div()
                                    .flex_1()
                                    .min_w_0()
                                    .truncate()
                                    .text_size(ui_px(13.))
                                    .font_weight(if active {
                                        FontWeight::MEDIUM
                                    } else {
                                        FontWeight::NORMAL
                                    })
                                    .text_color(if active { p.text } else { p.muted })
                                    .child(section.label()),
                            )
                            .on_click(cx.listener(move |hub, _, _, cx| {
                                hub.settings.section = section;
                                hub.settings.highlighted_id = None;
                                hub.settings.capturing_shortcut = None;
                                hub.settings.shortcut_conflict = None;
                                hub.settings.runs_confirm_cleanup = false;
                                if section == SettingsSection::Recordings {
                                    hub.model.refresh_runs();
                                }
                                cx.notify();
                            })),
                    );
                }
            }
        }

        let project_label = self
            .model
            .project
            .as_ref()
            .map(|proj| proj.name.clone())
            .unwrap_or_else(|| "No project".into());

        let footer = div()
            .flex_none()
            .border_t_1()
            .border_color(p.border)
            .px_3()
            .py_2p5()
            .flex()
            .items_center()
            .justify_between()
            .gap_2()
            .child(
                div()
                    .min_w_0()
                    .truncate()
                    .text_size(ui_px(11.))
                    .text_color(p.dim)
                    .child(project_label),
            )
            .child(
                div()
                    .flex_none()
                    .font_family(crate::theme::mono_font())
                    .text_size(ui_px(11.))
                    .text_color(p.dimmer)
                    .child(format!("v{}", env!("CARGO_PKG_VERSION"))),
            );

        div()
            .w(ui_px(
                if w.viewport_size().width < ui_px(840.).to_pixels(w.rem_size()) {
                    196.
                } else {
                    236.
                },
            ))
            .max_w(relative(0.38))
            .flex_none()
            .h_full()
            .flex()
            .flex_col()
            .border_r_1()
            .border_color(p.border)
            .bg(p.panel)
            .rounded_l_lg()
            .child(search_bar)
            .child(list)
            .child(footer)
    }
}
