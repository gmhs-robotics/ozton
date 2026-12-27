//! Tab 3: Chrome DevTools-style Filterable Structured Event & Telemetry Console.

use std::{collections::BTreeSet, sync::Arc, time::Instant};

use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};

use super::{
    console_model::{
        flatten_console_items, row_to_json, ConsoleCategory, ConsoleEntry, ConsoleFlatItem,
        ConsoleSeverity,
    },
    shared::{empty_state, filter_chip, format_timestamp, seek_field, with_alpha},
    TechInspectorWindow,
};
use crate::{
    log::Session,
    shell::Hub,
    theme::{self, ui_px, Palette},
    ui::{icons::icon_sized, interactive, Button, ButtonSize},
};

#[derive(Default)]
pub(super) struct ConsoleUiState {
    pub(super) filter_input: Option<Entity<InputState>>,
    pub(super) category: ConsoleCategory,
    pub(super) expanded: BTreeSet<usize>,
    pub(super) selected_row: Option<usize>,
    pub(super) copied: Option<(usize, Instant)>,
}

impl ConsoleUiState {
    pub(super) fn ensure_filter(
        &mut self,
        window: &mut Window,
        cx: &mut Context<TechInspectorWindow>,
    ) -> Entity<InputState> {
        if let Some(input) = &self.filter_input {
            return input.clone();
        }
        let input =
            cx.new(|cx| InputState::new(window, cx).placeholder("Filter log rows, streams, text…"));
        cx.observe(&input, |_, _, cx| cx.notify()).detach();
        self.filter_input = Some(input.clone());
        input
    }

    pub(super) fn query(&self, cx: &App) -> String {
        self.filter_input
            .as_ref()
            .map(|i| i.read(cx).value().to_string())
            .unwrap_or_default()
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn render_console_tab(
    s: &Arc<Session>,
    entries: &Arc<Vec<ConsoleEntry>>,
    tab_id: Option<u64>,
    state: &mut ConsoleUiState,
    owner: WeakEntity<Hub>,
    this_weak: WeakEntity<TechInspectorWindow>,
    p: Palette,
    window: &mut Window,
    cx: &mut Context<TechInspectorWindow>,
) -> Div {
    let filter_input = state.ensure_filter(window, cx);
    let query = filter_input.read(cx).value().to_string();
    let category = state.category;
    let selected_row = state.selected_row;
    let copied_row = state
        .copied
        .filter(|(_, at)| at.elapsed().as_secs_f32() < 1.5)
        .map(|(idx, _)| idx);

    let flat = Arc::new(flatten_console_items(
        s,
        entries,
        category,
        &query,
        &state.expanded,
    ));
    let match_count = flat
        .iter()
        .filter(|item| matches!(item, ConsoleFlatItem::Entry(_)))
        .count();

    let chips: Vec<AnyElement> = ConsoleCategory::ALL
        .into_iter()
        .map(|cat| {
            let accent = match cat {
                ConsoleCategory::Errors => p.red,
                ConsoleCategory::Warnings => p.yellow,
                ConsoleCategory::Ozton => p.accent,
                ConsoleCategory::Sensors => rgb(0x26E6D9),
                ConsoleCategory::Competition => p.green,
                ConsoleCategory::All => p.accent,
            };
            let this = this_weak.clone();
            filter_chip(
                format!("console-cat-{}", cat.label()),
                cat.label(),
                category == cat,
                accent,
                p,
            )
            .on_click(move |_, _, cx| {
                this.update(cx, |win, cx| {
                    win.console_ui.category = cat;
                    cx.notify();
                })
                .ok();
            })
            .into_any_element()
        })
        .collect();

    let toolbar = div()
        .flex()
        .flex_none()
        .items_center()
        .gap_2()
        .px_2p5()
        .py_1p5()
        .bg(p.panel)
        .border_b_1()
        .border_color(p.border)
        .child(
            div()
                .flex()
                .items_center()
                .gap_1p5()
                .w(ui_px(200.))
                .h(ui_px(24.))
                .px_2()
                .rounded_sm()
                .bg(p.bg)
                .border_1()
                .border_color(p.border)
                .child(icon_sized("search", p.dim, 12.))
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .text_size(ui_px(11.5))
                        .child(Input::new(&filter_input).appearance(false)),
                ),
        )
        .child(div().flex().items_center().gap_1().children(chips))
        .child(div().flex_1())
        .child(
            div()
                .font_family(theme::mono_font())
                .text_size(ui_px(10.5))
                .text_color(p.dim)
                .child(format!("{match_count} rows")),
        );

    let list_body: AnyElement = if flat.is_empty() {
        empty_state(
            "No matching console rows",
            "Adjust the category filter or search query.",
            p,
        )
        .into_any_element()
    } else {
        let count = flat.len();
        let flat_clone = Arc::clone(&flat);
        let entries_clone = Arc::clone(entries);
        let session_clone = Arc::clone(s);
        let expanded_snapshot = state.expanded.clone();

        uniform_list(
            ("devtools-console-list", tab_id.unwrap_or_default()),
            count,
            move |range, _, _| {
                range
                    .map(|idx| match &flat_clone[idx] {
                        ConsoleFlatItem::Entry(entry_idx) => {
                            let entry = &entries_clone[*entry_idx];
                            let row_index = entry.row_index;
                            let is_expanded = expanded_snapshot.contains(&row_index);
                            let is_selected = selected_row == Some(row_index);
                            let ts = entry.timestamp_s;
                            let (sev_col, row_bg) = match entry.severity {
                                ConsoleSeverity::Error => (p.red, with_alpha(p.red, 0.09)),
                                ConsoleSeverity::Warn => (p.yellow, with_alpha(p.yellow, 0.08)),
                                ConsoleSeverity::Info => (p.dim, rgba(0)),
                            };
                            let bg = if is_selected {
                                with_alpha(p.accent, 0.14)
                            } else {
                                row_bg
                            };
                            let this = this_weak.clone();
                            let owner_seek = owner.clone();
                            let session_copy = Arc::clone(&session_clone);
                            let this_copy = this_weak.clone();
                            let just_copied = copied_row == Some(row_index);

                            div()
                                .id(("console-row", row_index))
                                .w_full()
                                .h(ui_px(25.))
                                .flex()
                                .items_center()
                                .gap_1p5()
                                .px_2()
                                .bg(bg)
                                .border_b_1()
                                .border_color(with_alpha(p.border, 0.45))
                                .hover(move |s| s.bg(p.raised))
                                .cursor_pointer()
                                .on_click(move |_, _, cx| {
                                    this.update(cx, |win, cx| {
                                        win.console_ui.selected_row = Some(row_index);
                                        if !win.console_ui.expanded.remove(&row_index) {
                                            win.console_ui.expanded.insert(row_index);
                                        }
                                        cx.notify();
                                    })
                                    .ok();
                                })
                                .child(icon_sized(
                                    if is_expanded { "down" } else { "right" },
                                    p.dim,
                                    11.,
                                ))
                                .child(div().size(ui_px(6.)).rounded_full().bg(sev_col).flex_none())
                                .child(
                                    interactive(div().id(("console-ts", row_index)), p)
                                        .w(ui_px(64.))
                                        .flex_none()
                                        .font_family(theme::mono_font())
                                        .text_size(ui_px(10.5))
                                        .text_color(p.accent)
                                        .hover(|s| s.underline())
                                        .child(format_timestamp(ts))
                                        .on_click(move |_, window, cx| {
                                            cx.stop_propagation();
                                            seek_field(&owner_seek, tab_id, ts, window, cx);
                                        }),
                                )
                                .child(
                                    div()
                                        .w(ui_px(138.))
                                        .flex_none()
                                        .font_family(theme::mono_font())
                                        .text_size(ui_px(10.5))
                                        .text_color(match entry.severity {
                                            ConsoleSeverity::Error => p.red,
                                            ConsoleSeverity::Warn => p.yellow,
                                            ConsoleSeverity::Info => p.muted,
                                        })
                                        .truncate()
                                        .child(entry.kind.clone()),
                                )
                                .child(
                                    div()
                                        .flex_1()
                                        .min_w_0()
                                        .font_family(theme::mono_font())
                                        .text_size(ui_px(11.))
                                        .text_color(p.text)
                                        .truncate()
                                        .child(format!("{} · {}", entry.stream, entry.summary)),
                                )
                                .when(is_selected || is_expanded, |el| {
                                    let label = if just_copied { "Copied" } else { "JSON" };
                                    el.child(
                                        Button::Quiet
                                            .component_sized(
                                                ("console-copy-inline", row_index),
                                                ButtonSize::Xs,
                                                true,
                                                p,
                                            )
                                            .compact()
                                            .accessibility_label(label)
                                            .tooltip(if just_copied {
                                                "Row JSON copied"
                                            } else {
                                                "Copy row as JSON"
                                            })
                                            .child(icon_sized(
                                                if just_copied { "check" } else { "copy" },
                                                p.muted,
                                                13.,
                                            ))
                                            .child(label)
                                            .on_click(move |_, _, cx| {
                                                cx.stop_propagation();
                                                if let Some(row) = session_copy.rows.get(row_index)
                                                {
                                                    crate::clipboard::set_text(
                                                        cx,
                                                        &row_to_json(row),
                                                    );
                                                    this_copy
                                                        .update(cx, |win, cx| {
                                                            win.console_ui.copied =
                                                                Some((row_index, Instant::now()));
                                                            cx.notify();
                                                        })
                                                        .ok();
                                                }
                                            }),
                                    )
                                })
                                .into_any_element()
                        }
                        ConsoleFlatItem::Actions {
                            row_index,
                            timestamp_s,
                        } => {
                            let row_index = *row_index;
                            let ts = *timestamp_s;
                            let session_copy = Arc::clone(&session_clone);
                            let this_copy = this_weak.clone();
                            let owner_seek = owner.clone();
                            let just_copied = copied_row == Some(row_index);

                            div()
                                .id(("console-act", row_index))
                                .w_full()
                                .h(ui_px(25.))
                                .flex()
                                .items_center()
                                .gap_2()
                                .pl_6()
                                .pr_2()
                                .bg(p.panel)
                                .border_b_1()
                                .border_color(with_alpha(p.border, 0.45))
                                .child(
                                    div()
                                        .font_family(theme::mono_font())
                                        .text_size(ui_px(10.))
                                        .text_color(p.dim)
                                        .child(
                                            session_clone
                                                .rows
                                                .get(row_index)
                                                .map(|r| r.identity())
                                                .unwrap_or_default(),
                                        ),
                                )
                                .child(div().flex_1())
                                .child(
                                    Button::Secondary
                                        .component_sized(
                                            ("console-jump-btn", row_index),
                                            ButtonSize::Xs,
                                            true,
                                            p,
                                        )
                                        .compact()
                                        .border_1()
                                        .border_color(p.border)
                                        .accessibility_label("Jump")
                                        .tooltip("Jump Field playhead to this timestamp")
                                        .child(icon_sized("arrow_right", p.muted, 13.))
                                        .child("Jump")
                                        .on_click(move |_, window, cx| {
                                            seek_field(&owner_seek, tab_id, ts, window, cx);
                                        }),
                                )
                                .child({
                                    let label = if just_copied {
                                        "Copied JSON"
                                    } else {
                                        "Copy as JSON"
                                    };
                                    Button::Secondary
                                        .component_sized(
                                            ("console-json-btn", row_index),
                                            ButtonSize::Xs,
                                            true,
                                            p,
                                        )
                                        .compact()
                                        .border_1()
                                        .border_color(p.border)
                                        .accessibility_label(label)
                                        .tooltip("Copy row payload as JSON")
                                        .child(icon_sized(
                                            if just_copied { "check" } else { "copy" },
                                            p.muted,
                                            13.,
                                        ))
                                        .child(label)
                                        .on_click(move |_, _, cx| {
                                            if let Some(row) = session_copy.rows.get(row_index) {
                                                crate::clipboard::set_text(cx, &row_to_json(row));
                                                this_copy
                                                    .update(cx, |win, cx| {
                                                        win.console_ui.copied =
                                                            Some((row_index, Instant::now()));
                                                        cx.notify();
                                                    })
                                                    .ok();
                                            }
                                        })
                                })
                                .into_any_element()
                        }
                        ConsoleFlatItem::Field {
                            row_index,
                            key,
                            value,
                        } => div()
                            .id(("console-fld", (*row_index << 12) ^ idx))
                            .w_full()
                            .h(ui_px(25.))
                            .flex()
                            .items_center()
                            .gap_2()
                            .pl_8()
                            .pr_3()
                            .bg(with_alpha(p.panel, 0.7))
                            .border_b_1()
                            .border_color(with_alpha(p.border, 0.25))
                            .font_family(theme::mono_font())
                            .text_size(ui_px(10.5))
                            .child(
                                div()
                                    .w(ui_px(150.))
                                    .flex_none()
                                    .text_color(p.dim)
                                    .truncate()
                                    .child(key.clone()),
                            )
                            .child(
                                div()
                                    .flex_1()
                                    .min_w_0()
                                    .text_color(p.text)
                                    .truncate()
                                    .child(value.clone()),
                            )
                            .into_any_element(),
                    })
                    .collect()
            },
        )
        .size_full()
        .into_any_element()
    };

    div()
        .flex_1()
        .min_h_0()
        .min_w_0()
        .flex()
        .flex_col()
        .child(toolbar)
        .child(div().flex_1().min_h_0().overflow_hidden().child(list_body))
}
