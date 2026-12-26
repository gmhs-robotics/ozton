//! Consolidated Diagnostics settings section (the single Diagnostics surface in Ozton Hub).

use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};

use super::primitives::{outline_btn, path_row, section_block, setting_row};
use crate::{
    app::journal::line::{classify_line, LineKind},
    shell::Hub,
    theme::{mono_font, ui_px, Palette},
    ui::{self as controls, icons::icon_sized},
};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum DiagLevel {
    #[default]
    All,
    Errors,
    Warnings,
}

impl DiagLevel {
    const ALL: [(Self, &'static str); 3] = [
        (Self::All, "All"),
        (Self::Errors, "Errors"),
        (Self::Warnings, "Warnings"),
    ];

    fn matches(self, kind: LineKind) -> bool {
        match self {
            Self::All => true,
            Self::Errors => kind == LineKind::Error,
            Self::Warnings => kind == LineKind::Warning,
        }
    }
}

impl Hub {
    fn ensure_diag_search(
        &mut self,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Entity<InputState> {
        if let Some(input) = &self.settings.diag_search {
            return input.clone();
        }
        let input = cx.new(|cx| InputState::new(window, cx).placeholder("Filter diagnostic logs…"));
        cx.observe(&input, |_, _, cx| cx.notify()).detach();
        self.settings.diag_search = Some(input.clone());
        input
    }

    pub(super) fn render_diagnostics_settings(
        &mut self,
        p: Palette,
        w: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let hi = self.settings.highlighted_id;
        let search_input = self.ensure_diag_search(w, cx);
        let query = search_input.read(cx).value().trim().to_ascii_lowercase();
        let level = self.settings.diag_level;

        let last_error = self.model.feedback.last_error().map(str::to_owned);
        let (_, lines) = crate::app::journal::snapshot();
        let total_count = lines.len();
        let mut error_count = 0usize;
        let mut warn_count = 0usize;
        let mut filtered: Vec<(LineKind, String)> = Vec::new();
        for line in &lines {
            let kind = classify_line(line);
            if kind == LineKind::Error {
                error_count += 1;
            } else if kind == LineKind::Warning {
                warn_count += 1;
            }
            if !level.matches(kind) {
                continue;
            }
            if !query.is_empty() && !line.to_ascii_lowercase().contains(&query) {
                continue;
            }
            filtered.push((kind, line.clone()));
        }

        let copy_dump = filtered
            .iter()
            .map(|(_, line)| line.as_str())
            .collect::<Vec<_>>()
            .join("\n");
        let export_fallback = lines.join("\n");

        let mut summary_rows: Vec<AnyElement> = Vec::new();
        if let Some(jpath) = crate::app::journal::path().map(std::path::Path::to_path_buf) {
            let jdir = jpath.parent().unwrap_or(jpath.as_path()).to_path_buf();
            summary_rows.push(path_row(
                "path-journal",
                "Diagnostics journal",
                jpath,
                jdir,
                hi == Some("storage-journal") || hi == Some("diagnostics-journal"),
                p,
                cx,
            ));
        } else {
            summary_rows.push(
                setting_row(
                    "Diagnostics journal",
                    "Journal path unavailable",
                    hi == Some("storage-journal") || hi == Some("diagnostics-journal"),
                    div()
                        .text_size(ui_px(12.))
                        .text_color(p.dim)
                        .child("In-memory only"),
                    p,
                )
                .into_any_element(),
            );
        }

        if let Some(err) = last_error {
            let err_copy = err.clone();
            summary_rows.push(
                setting_row(
                    "Last error",
                    err,
                    false,
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .child(outline_btn(
                            "diag-copy-err",
                            Some("copy"),
                            "Copy",
                            true,
                            p,
                            cx,
                            move |hub, _, _| {
                                if crate::clipboard::set_text(&err_copy) {
                                    hub.model.succeed("Error copied");
                                } else {
                                    hub.model.fail("Clipboard unavailable");
                                }
                            },
                        ))
                        .child(outline_btn(
                            "diag-clear-err",
                            Some("close"),
                            "Dismiss",
                            true,
                            p,
                            cx,
                            |hub, _, _| {
                                hub.model.feedback.clear_error();
                            },
                        )),
                    p,
                )
                .into_any_element(),
            );
        }

        let summary = section_block("Diagnostics", None, summary_rows, p);

        let stats_label = format!(
            "{total_count} {} · {error_count} {} · {warn_count} {}",
            if total_count == 1 { "event" } else { "events" },
            if error_count == 1 { "error" } else { "errors" },
            if warn_count == 1 {
                "warning"
            } else {
                "warnings"
            },
        );

        let level_filter =
            controls::segments(p).children(DiagLevel::ALL.into_iter().map(|(choice, label)| {
                let active = level == choice;
                controls::segment(("diag-lvl", choice as usize), active, true, p)
                    .child(label)
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.settings.diag_level = choice;
                        cx.notify();
                    }))
            }));

        let console_header = div()
            .flex()
            .flex_wrap()
            .items_center()
            .justify_between()
            .gap_3()
            .px_1()
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_0p5()
                    .child(
                        div()
                            .text_size(ui_px(15.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.text)
                            .child("Journal log"),
                    )
                    .child(
                        div()
                            .text_size(ui_px(12.))
                            .text_color(p.dim)
                            .child(stats_label),
                    ),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2()
                    .child(outline_btn(
                        "diag-copy-logs",
                        Some("copy"),
                        "Copy logs",
                        !filtered.is_empty(),
                        p,
                        cx,
                        move |hub, _, _| {
                            if crate::clipboard::set_text(&copy_dump) {
                                hub.model.succeed("Diagnostic logs copied");
                            } else {
                                hub.model.fail("Clipboard unavailable");
                            }
                        },
                    ))
                    .child(outline_btn(
                        "diag-export-logs",
                        Some("export"),
                        "Export logs…",
                        total_count > 0 || crate::app::journal::path().is_some(),
                        p,
                        cx,
                        move |hub, _, _| {
                            export_diagnostics_log(hub, &export_fallback);
                        },
                    )),
            );

        let filter_bar = div()
            .flex()
            .flex_wrap()
            .items_center()
            .justify_between()
            .gap_2()
            .child(level_filter)
            .child(
                div()
                    .w(ui_px(260.))
                    .max_w_full()
                    .flex()
                    .items_center()
                    .gap_1p5()
                    .px_2p5()
                    .h(ui_px(32.))
                    .rounded_lg()
                    .bg(p.panel)
                    .border_1()
                    .border_color(p.border)
                    .child(icon_sized("search", p.dim, 13.))
                    .child(
                        div()
                            .flex_1()
                            .min_w_0()
                            .child(Input::new(&search_input).appearance(false)),
                    ),
            );

        let log_view = div()
            .id("diag-log-scroll")
            .w_full()
            .max_h(ui_px(420.))
            .overflow_y_scroll()
            .rounded_xl()
            .border_1()
            .border_color(p.border)
            .bg(p.panel)
            .p_3()
            .flex()
            .flex_col()
            .gap_0p5()
            .font_family(mono_font())
            .text_size(ui_px(11.5))
            .when(filtered.is_empty(), |el| {
                el.child(div().text_color(p.dim).child(if total_count == 0 {
                    "No journal events recorded yet."
                } else {
                    "No journal events match the current filter."
                }))
            })
            .children(filtered.into_iter().map(|(kind, line)| {
                let color = match kind {
                    LineKind::Error => p.danger,
                    LineKind::Warning => p.yellow,
                    LineKind::Success => p.green,
                    _ => p.muted,
                };
                div().text_color(color).child(line)
            }));

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(summary)
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_2p5()
                    .child(console_header)
                    .child(filter_bar)
                    .child(log_view),
            )
    }
}

fn export_diagnostics_log(hub: &mut Hub, buffered_fallback: &str) {
    let Some(dest) = rfd::FileDialog::new()
        .set_file_name("ozton-hub-diagnostics.log")
        .add_filter("Log files", &["log", "txt"])
        .save_file()
    else {
        return;
    };

    let full_text = crate::app::journal::path()
        .and_then(|path| std::fs::read_to_string(path).ok())
        .filter(|text| !text.is_empty())
        .unwrap_or_else(|| buffered_fallback.to_owned());

    match std::fs::write(&dest, full_text) {
        Ok(()) => hub
            .model
            .succeed(format!("Exported diagnostic logs to {}", dest.display())),
        Err(err) => hub
            .model
            .fail(format!("Failed to export diagnostic logs: {err}")),
    }
}
