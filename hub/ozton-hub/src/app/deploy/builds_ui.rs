//! Staged firmware build list with profile filters, search, readable names, and quick actions.
use gpui::{prelude::*, *};
use gpui_component::{
    input::{Input, InputState},
    scroll::ScrollableElement as _,
};

use super::{
    super::format::{artifact_title, format_bytes, format_relative_ms, short_rev},
    small_ghost_btn,
};
use crate::{
    app::deploy::BuildFilter,
    shell::{commands::Command, Hub},
    theme::{mono_font, ui_px, Palette},
    ui::{self as controls, icons::icon, Button},
};

impl Hub {
    pub(super) fn render_builds(
        &self,
        search_input: &Entity<InputState>,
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

        let filter_option = |id: &'static str, label: &'static str, val: BuildFilter| {
            let active = filter == val;
            controls::segment(id, active, true)
                .child(label)
                .on_click(cx.listener(move |hub, _, _, cx| {
                    hub.model.deployment.build_filter = val;
                    cx.notify();
                }))
        };

        let clean_btn = if dep.artifacts.is_empty() || dep.busy() {
            div()
        } else if dep.confirm_clean {
            div()
                .flex()
                .items_center()
                .gap_1p5()
                .child(
                    Button::Destructive
                        .component("builds-clean-confirm", true, p)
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
                                        hub.model.deployment.status = e.to_string();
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
                    |hub, _| {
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
                |hub, _| {
                    hub.model.deployment.confirm_clean = true;
                },
            ))
        };

        let mut list = div().flex().flex_col().gap_1p5();
        if dep.show_history {
            list=list.child(div().text_size(ui_px(12.)).text_color(p.muted).child("Build a trusted commit with its saved robot and Cargo.lock. Your working tree stays unchanged."));
            for (index, (hash, title)) in
                dep.history.iter().enumerate().filter(|(_, (hash, title))| {
                    hash.starts_with(&query) || title.to_lowercase().contains(&query)
                })
            {
                let revision = hash.clone();
                list = list.child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .p_2()
                        .child(
                            div()
                                .font_family(mono_font())
                                .text_color(p.accent)
                                .child(hash.chars().take(10).collect::<String>()),
                        )
                        .child(div().flex_1().truncate().child(title.clone()))
                        .child(
                            Button::Secondary
                                .component(("stage-revision", index), !dep.busy(), p)
                                .child("Build commit")
                                .on_click(cx.listener(move |hub, _, _, cx| {
                                    if !hub.model.deployment.busy() {
                                        hub.model.terminal.reveal_build();
                                        hub.model.deployment.show_history = false;
                                        hub.model.deployment.launch_revision(
                                            super::super::Operation::Build,
                                            None,
                                            Some(revision.clone()),
                                        );
                                        cx.notify();
                                    }
                                })),
                        ),
                );
            }
        } else if dep.artifacts.is_empty() {
            list = list.child(
                div()
                    .py_4()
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
                    .child(div().text_size(ui_px(12.)).text_color(p.dim).child(
                        "Use Build in the top toolbar to compile and stage release firmware.",
                    )),
            );
        } else if visible.is_empty() {
            list = list.child(
                div()
                    .py_2()
                    .text_size(ui_px(12.))
                    .text_color(p.dim)
                    .child("No staged builds match the current filter."),
            );
        } else {
            for (idx, a) in visible.iter().enumerate() {
                let selected = dep.selected.as_deref() == Some(a.id.as_str());
                let is_latest = newest_id == Some(a.id.as_str());
                let id_select = a.id.clone();

                let id_copy = a.id.clone();
                let id_delete = a.id.clone();
                let import_sd = a.source_revision.clone().map(Command::ImportSdRuns);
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
                let full_id_tip = if a.enabled_features.is_empty() {
                    format!("Artifact ID: {}", a.id)
                } else {
                    format!(
                        "Artifact ID: {}\nCargo features: {}",
                        a.id,
                        a.enabled_features.join(", ")
                    )
                };
                let dirty = a.source_dirty == Some(true) || a.ozton_dirty == Some(true);

                list = list.child(
                    div()
                        .id(("build-row", idx))
                        .flex()
                        .items_center()
                        .justify_between()
                        .gap_3()
                        .py_2()
                        .when(selected, |el| el.bg(p.raised))
                        .map(|el| controls::interactive(el, p))
                        .role(Role::Button)
                        .aria_selected(selected)
                        .hover(move |s| s.bg(p.raised))
                        .tooltip(move |w, cx| {
                            gpui_component::tooltip::Tooltip::new(full_id_tip.clone()).build(w, cx)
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
                                            div().text_color(p.blue).child("Logging")
                                        } else {
                                            div().text_color(p.green).child("Standard")
                                        })
                                        .when(is_latest, |el| {
                                            el.child(div().text_color(p.text).child("Latest"))
                                        })
                                        .when(dirty, |el| {
                                            el.child(div().text_color(p.yellow).child("Modified"))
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
                                .when_some(import_sd, |el, command| {
                                    el.child(
                                        Button::Secondary
                                            .component(
                                                ("build-import-sd", idx),
                                                command.enabled(self),
                                                p,
                                            )
                                            .child("Import SD runs")
                                            .on_click(cx.listener(move |hub, _, window, cx| {
                                                cx.stop_propagation();
                                                hub.dispatch(command.clone(), window, cx);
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
                                    move |hub, cx| {
                                        crate::clipboard::set_text(cx, &id_copy);
                                        hub.model.succeed("Artifact ID copied");
                                    },
                                ))
                                .child(row_icon_btn(
                                    ("build-del", idx),
                                    "trash",
                                    "Delete staged build",
                                    p.danger,
                                    p,
                                    cx,
                                    move |hub, _| {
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
                                                        hub.model.deployment.status = e.to_string();
                                                        hub.model.fail(e);
                                                    }
                                                }
                                            }
                                        }
                                    },
                                )),
                        )
                        .on_click(cx.listener(move |hub, _, _, cx| {
                            if !hub.model.deployment.busy() {
                                hub.model.deployment.selected = Some(id_select.clone());
                            }
                            cx.notify();
                        })),
                );
            }
        }

        div()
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
                                    .child(if dep.show_history {
                                        "Git history"
                                    } else {
                                        "Staged builds"
                                    }),
                            )
                            .child(
                                div()
                                    .font_family(mono_font())
                                    .text_size(ui_px(11.))
                                    .text_color(p.dim)
                                    .child(
                                        if dep.show_history {
                                            dep.history.len()
                                        } else {
                                            dep.artifacts.len()
                                        }
                                        .to_string(),
                                    ),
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
                                |hub, _| {
                                    hub.model.deployment.confirm_clean = false;
                                    hub.model.deployment.refresh();
                                    hub.model.notify("Staged builds refreshed");
                                },
                            ))
                            .when(
                                !dep.show_history && self.model.recordings.sd_card.is_some(),
                                |el| {
                                    el.child(
                                        Button::Secondary
                                            .component(
                                                "change-run-sd",
                                                Command::ChooseRunSdCard.enabled(self),
                                                p,
                                            )
                                            .child("Change SD card…")
                                            .on_click(cx.listener(|hub, _, window, cx| {
                                                hub.dispatch(Command::ChooseRunSdCard, window, cx);
                                            })),
                                    )
                                },
                            )
                            .when(!dep.history.is_empty(), |el| {
                                el.child(
                                    Button::Secondary
                                        .component("toggle-build-history", true, p)
                                        .child(if dep.show_history {
                                            "Staged builds"
                                        } else {
                                            "Git history"
                                        })
                                        .on_click(cx.listener(|hub, _, _, cx| {
                                            hub.model.deployment.show_history =
                                                !hub.model.deployment.show_history;
                                            cx.notify();
                                        })),
                                )
                            })
                            .when(!dep.show_history, |el| el.child(clean_btn)),
                    ),
            )
            .when(dep.show_history || !dep.artifacts.is_empty(), |el| {
                el.child(
                    div()
                        .flex()
                        .items_center()
                        .justify_between()
                        .flex_wrap()
                        .gap_2()
                        .child(
                            controls::segments(p)
                                .when(dep.show_history, |el| el.invisible())
                                .child(filter_option("bf-all", "All", BuildFilter::All))
                                .child(filter_option("bf-log", "Logging", BuildFilter::Logging))
                                .child(filter_option(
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
                    .overflow_y_scrollbar()
                    .id("builds-scroll")
                    .max_h(ui_px(380.))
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
    on_click: impl Fn(&mut Hub, &gpui::App) + 'static,
) -> gpui_component::button::Button {
    Button::Quiet
        .component(id, true, p)
        .w(ui_px(32.))
        .px_0()
        .accessibility_label(tip)
        .tooltip(tip)
        .child(icon(glyph, fg))
        .on_click(cx.listener(move |hub, _, _, cx| {
            cx.stop_propagation();
            on_click(hub, cx);
            cx.notify();
        }))
}
