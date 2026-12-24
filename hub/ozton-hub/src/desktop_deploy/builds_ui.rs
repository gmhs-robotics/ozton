//! Staged firmware build list with profile filters, search, readable names, and quick actions.
use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};

use super::{
    super::format::{artifact_title, format_bytes, format_relative_ms, short_rev},
    slot_badge, small_ghost_btn,
};
use crate::{
    desktop_deploy::BuildFilter,
    desktop_shell::{Hub, icons::icon},
    theme::{Palette, mono_font, ui_px},
};

impl Hub {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn render_builds_card(
        &self,
        search_input: &Entity<InputState>,
        target_slot: u8,
        live_blocked: bool,
        busy: bool,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let dep = &self.model.deployment;
        let filter = dep.build_filter;
        let query = dep.build_search.trim().to_ascii_lowercase();
        let newest_id = dep.artifacts.first().map(|a| a.id.as_str());

        let visible: Vec<_> = dep
            .artifacts
            .iter()
            .filter(|a| match filter {
                BuildFilter::All => true,
                BuildFilter::Logging => a.logging,
                BuildFilter::Competition => !a.logging,
            })
            .filter(|a| {
                if query.is_empty() {
                    return true;
                }
                let title = artifact_title(a).to_ascii_lowercase();
                let profile = if a.logging { "logging" } else { "standard" };
                title.contains(&query)
                    || profile.contains(&query)
                    || a.id.to_ascii_lowercase().contains(&query)
                    || a.sha256.to_ascii_lowercase().contains(&query)
                    || a.source_revision
                        .as_deref()
                        .is_some_and(|r| r.to_ascii_lowercase().contains(&query))
            })
            .collect();

        let filter_pill = |id: &'static str, label: &'static str, val: BuildFilter| {
            let active = filter == val;
            div()
                .id(id)
                .px_2p5()
                .py_1()
                .rounded_md()
                .text_size(ui_px(12.))
                .font_weight(if active {
                    FontWeight::SEMIBOLD
                } else {
                    FontWeight::MEDIUM
                })
                .bg(if active { p.raised } else { rgba(0) })
                .text_color(if active { p.text } else { p.muted })
                .cursor_pointer()
                .hover(move |s| s.bg(p.raised).text_color(p.text))
                .child(label)
                .on_click(cx.listener(move |hub, _, _, cx| {
                    hub.model.deployment.build_filter = val;
                    cx.notify();
                }))
        };

        let clean_btn = if dep.artifacts.is_empty() {
            div()
        } else if dep.confirm_clean {
            div()
                .flex()
                .items_center()
                .gap_1p5()
                .child(
                    div()
                        .id("builds-clean-confirm")
                        .px_2p5()
                        .h(ui_px(28.))
                        .flex()
                        .items_center()
                        .rounded_md()
                        .bg(p.danger)
                        .text_color(p.on_danger)
                        .text_size(ui_px(12.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .cursor_pointer()
                        .child(format!("Confirm clean ({})", dep.artifacts.len()))
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.model.deployment.confirm_clean = false;
                            if let Some(root) = hub.model.deployment.root.clone() {
                                match ozton_analysis::deploy::clean_artifacts(&root) {
                                    Ok(n) => {
                                        let msg = format!("Cleaned {n} staged build(s)");
                                        hub.model.deployment.status = msg.clone();
                                        hub.model.deployment.refresh();
                                        hub.model.succeed(msg);
                                    }
                                    Err(e) => {
                                        hub.model.deployment.status = e.clone();
                                        hub.model.fail(e);
                                    }
                                }
                            }
                            cx.notify();
                        })),
                )
                .child(small_ghost_btn(
                    "builds-clean-cancel",
                    "close",
                    "Cancel",
                    p,
                    cx,
                    |hub| {
                        hub.model.deployment.confirm_clean = false;
                    },
                ))
        } else {
            div().child(small_ghost_btn(
                "builds-clean",
                "trash",
                "Clean all",
                p,
                cx,
                |hub| {
                    hub.model.deployment.confirm_clean = true;
                },
            ))
        };

        let mut list = div().flex().flex_col().gap_1p5();
        if dep.artifacts.is_empty() {
            list = list.child(
                div()
                    .p_6()
                    .rounded_lg()
                    .bg(p.bg)
                    .border_1()
                    .border_dashed()
                    .border_color(p.border)
                    .flex()
                    .flex_col()
                    .items_center()
                    .gap_2()
                    .child(
                        div()
                            .text_size(ui_px(13.))
                            .font_weight(FontWeight::MEDIUM)
                            .text_color(p.muted)
                            .child("No staged builds yet"),
                    )
                    .child(
                        div()
                            .text_size(ui_px(12.))
                            .text_color(p.dim)
                            .child("Use Build in the top toolbar (Ctrl+Shift+B) to compile and stage release firmware."),
                    ),
            );
        } else if visible.is_empty() {
            list = list.child(
                div()
                    .p_4()
                    .rounded_lg()
                    .bg(p.bg)
                    .text_size(ui_px(12.))
                    .text_color(p.dim)
                    .child("No staged builds match the current filter."),
            );
        } else {
            for (idx, a) in visible.iter().enumerate() {
                let selected = dep.selected.as_deref() == Some(a.id.as_str());
                let is_latest = newest_id == Some(a.id.as_str());
                let id_select = a.id.clone();
                let id_upload = a.id.clone();
                let id_copy = a.id.clone();
                let id_delete = a.id.clone();
                let title = artifact_title(a);
                let age = format_relative_ms(a.created_unix_ms);
                let size = format_bytes(a.bytes);
                let short_sha = a.sha256.get(..8).unwrap_or(&a.sha256);

                let mut meta_parts = vec![age, size, format!("sha {short_sha}")];
                if let Some(rev) = short_rev(a.source_revision.as_deref(), a.source_dirty) {
                    meta_parts.push(format!("rev {rev}"));
                }
                if let Some(oz) = short_rev(a.ozton_revision.as_deref(), a.ozton_dirty) {
                    meta_parts.push(format!("ozton {oz}"));
                }
                let meta_line = meta_parts.join(" · ");
                let full_id_tip = a.id.clone();
                let dirty = a.source_dirty == Some(true) || a.ozton_dirty == Some(true);

                list = list.child(
                    div()
                        .id(("build-row", idx))
                        .flex()
                        .items_center()
                        .justify_between()
                        .gap_3()
                        .pl_3()
                        .pr_2p5()
                        .py_2p5()
                        .rounded_lg()
                        .bg(if selected { p.raised } else { p.bg })
                        .border_1()
                        .border_color(if selected { p.outline } else { p.border })
                        .cursor_pointer()
                        .hover(move |s| s.bg(p.raised))
                        .tooltip(move |w, cx| {
                            gpui_component::tooltip::Tooltip::new(format!(
                                "Artifact ID: {full_id_tip}"
                            ))
                            .build(w, cx)
                        })
                        .child(
                            div()
                                .w(ui_px(3.))
                                .h(ui_px(32.))
                                .flex_none()
                                .rounded_full()
                                .bg(if selected { p.accent } else { rgba(0) }),
                        )
                        .child(
                            div()
                                .flex()
                                .flex_col()
                                .gap_1()
                                .min_w_0()
                                .flex_1()
                                .child(
                                    div()
                                        .flex()
                                        .items_center()
                                        .flex_wrap()
                                        .gap_1p5()
                                        .child(
                                            div()
                                                .text_size(ui_px(13.))
                                                .font_weight(FontWeight::SEMIBOLD)
                                                .text_color(p.text)
                                                .child(title),
                                        )
                                        .child(if a.logging {
                                            slot_badge("LOGGING", p.on_action, p.blue)
                                        } else {
                                            slot_badge("COMPETITION", p.on_action, p.green)
                                        })
                                        .when(is_latest, |el| {
                                            el.child(slot_badge("LATEST", p.text, p.panel))
                                        })
                                        .when(dirty, |el| {
                                            el.child(slot_badge("DIRTY", p.yellow, p.panel))
                                        }),
                                )
                                .child(
                                    div()
                                        .font_family(mono_font())
                                        .text_size(ui_px(11.))
                                        .text_color(p.dim)
                                        .truncate()
                                        .child(meta_line),
                                ),
                        )
                        .child(
                            div()
                                .flex()
                                .flex_none()
                                .items_center()
                                .gap_1()
                                .when(selected && !busy && !live_blocked, |el| {
                                    el.child(
                                        div()
                                            .id(("build-upload", idx))
                                            .flex()
                                            .items_center()
                                            .gap_1()
                                            .px_2p5()
                                            .h(ui_px(28.))
                                            .rounded_md()
                                            .bg(p.accent)
                                            .text_color(p.on_action)
                                            .text_size(ui_px(11.))
                                            .font_weight(FontWeight::SEMIBOLD)
                                            .cursor_pointer()
                                            .child(icon("upload", p.on_action))
                                            .child(format!("S{target_slot}"))
                                            .on_click(cx.listener(move |hub, _, _, cx| {
                                                cx.stop_propagation();
                                                hub.model.deployment.selected =
                                                    Some(id_upload.clone());
                                                hub.model.start_upload_selected();
                                                cx.notify();
                                            })),
                                    )
                                })
                                .child(row_icon_btn(
                                    ("build-copy", idx),
                                    "copy",
                                    "Copy artifact ID",
                                    p.muted,
                                    p,
                                    cx,
                                    move |hub| {
                                        if crate::clipboard::set_text(&id_copy) {
                                            hub.model.succeed("Artifact ID copied");
                                        }
                                    },
                                ))
                                .child(row_icon_btn(
                                    ("build-del", idx),
                                    "trash",
                                    "Delete staged build",
                                    p.danger,
                                    p,
                                    cx,
                                    move |hub| {
                                        if !hub.model.deployment.busy() {
                                            hub.model.deployment.confirm_clean = false;
                                            if let Some(root) = hub.model.deployment.root.clone() {
                                                match ozton_analysis::deploy::delete_artifact(
                                                    &root, &id_delete,
                                                ) {
                                                    Ok(()) => {
                                                        let msg =
                                                            format!("Deleted build {id_delete}");
                                                        hub.model.deployment.status = msg.clone();
                                                        hub.model.deployment.refresh();
                                                        hub.model.succeed(msg);
                                                    }
                                                    Err(e) => {
                                                        hub.model.deployment.status = e.clone();
                                                        hub.model.fail(e);
                                                    }
                                                }
                                            }
                                        }
                                    },
                                )),
                        )
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            hub.model.deployment.selected = Some(id_select.clone());
                            cx.notify();
                        })),
                );
            }
        }

        div()
            .p_4()
            .rounded_xl()
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .flex()
            .flex_col()
            .gap_3()
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .flex_wrap()
                    .gap_2()
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .child(icon("layers", p.accent))
                            .child(
                                div()
                                    .text_size(ui_px(15.))
                                    .font_weight(FontWeight::SEMIBOLD)
                                    .text_color(p.text)
                                    .child("Staged builds"),
                            )
                            .child(
                                div()
                                    .px_1p5()
                                    .py(ui_px(1.))
                                    .rounded_md()
                                    .bg(p.bg)
                                    .border_1()
                                    .border_color(p.border)
                                    .font_family(mono_font())
                                    .text_size(ui_px(11.))
                                    .text_color(p.dim)
                                    .child(dep.artifacts.len().to_string()),
                            ),
                    )
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_1p5()
                            .child(small_ghost_btn(
                                "builds-refresh",
                                "refresh",
                                "Refresh",
                                p,
                                cx,
                                |hub| {
                                    hub.model.deployment.confirm_clean = false;
                                    hub.model.deployment.refresh();
                                    hub.model.notify("Staged builds refreshed");
                                },
                            ))
                            .child(clean_btn),
                    ),
            )
            .when(!dep.artifacts.is_empty(), |el| {
                el.child(
                    div()
                        .flex()
                        .items_center()
                        .justify_between()
                        .flex_wrap()
                        .gap_2()
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_0p5()
                                .p_0p5()
                                .rounded_md()
                                .bg(p.bg)
                                .border_1()
                                .border_color(p.border)
                                .child(filter_pill("bf-all", "All", BuildFilter::All))
                                .child(filter_pill("bf-log", "Logging", BuildFilter::Logging))
                                .child(filter_pill(
                                    "bf-comp",
                                    "Standard",
                                    BuildFilter::Competition,
                                )),
                        )
                        .child(
                            div()
                                .w(ui_px(260.))
                                .max_w_full()
                                .child(Input::new(search_input)),
                        ),
                )
            })
            .child(
                div()
                    .id("builds-scroll")
                    .max_h(ui_px(380.))
                    .overflow_y_scroll()
                    .child(list),
            )
    }
}

fn row_icon_btn(
    id: impl Into<ElementId>,
    glyph: &'static str,
    tip: &'static str,
    fg: Rgba,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub) + 'static,
) -> Stateful<Div> {
    div()
        .id(id)
        .size(ui_px(28.))
        .flex()
        .items_center()
        .justify_center()
        .rounded_md()
        .cursor_pointer()
        .hover(move |s| s.bg(p.panel))
        .tooltip(move |w, cx| gpui_component::tooltip::Tooltip::new(tip).build(w, cx))
        .child(icon(glyph, fg))
        .on_click(cx.listener(move |hub, _, _, cx| {
            cx.stop_propagation();
            on_click(hub);
            cx.notify();
        }))
}
