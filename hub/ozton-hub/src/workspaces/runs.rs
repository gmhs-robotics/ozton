//! Reusable Recordings storage & library UI rendered inside Settings → Recordings,
//! plus readable display naming shared across Field session tabs.
use std::path::Path;

use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};

use crate::{
    app::deploy::format::{format_bytes, format_relative_ms, format_timestamp_ms},
    shell::{Hub, Page},
    theme::{mono_font, ui_px, Palette},
    ui::{self as controls, icons::icon, section_block, setting_row, Button},
};

#[derive(Default, Clone, Copy, PartialEq, Eq)]
pub(crate) enum RunSort {
    #[default]
    Newest,
    Oldest,
    Name,
    Largest,
}

// Both writers append a PID and sequence. Hub uses nanoseconds, the CLI milliseconds.
fn capture_timestamp_ms(rest: &str) -> Option<u64> {
    let (stamp, suffix) = rest.split_once('-')?;
    let (pid, sequence) = suffix.split_once('-')?;
    pid.parse::<u32>().ok()?;
    sequence.parse::<u64>().ok()?;
    let time = stamp.parse::<u64>().ok()?;
    match stamp.len() {
        13 => Some(time),
        19 => Some(time / 1_000_000),
        _ => None,
    }
}

/// Derives a readable display title and source badge from a recording filename.
pub(crate) fn recording_display_name(
    path: &Path,
    modified_unix_ms: Option<u64>,
) -> (String, &'static str) {
    let stem = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "Recording".to_owned());

    if !stem.is_empty() && stem.bytes().all(|b| b.is_ascii_digit()) {
        if stem.len() <= 5 {
            return (format!("SD Run #{stem}"), "SD LOG");
        }
        if let Ok(ms) = stem.parse::<u64>() {
            let ms = if ms < 10_000_000_000 { ms * 1000 } else { ms };
            return (format!("Run, {}", format_timestamp_ms(ms)), "LOG");
        }
    }

    for (prefix, title, badge) in [
        ("usb-", "USB Capture", "USB"),
        ("usb_", "USB Capture", "USB"),
        ("live-", "Live Capture", "USB"),
        ("live_", "Live Capture", "USB"),
        ("camera-", "Camera", "CAM"),
        ("sim-", "Simulation", "SIM"),
        ("sim_", "Simulation", "SIM"),
    ] {
        if let Some(rest) = stem.strip_prefix(prefix) {
            if let Some(ms) = capture_timestamp_ms(rest) {
                return (format!("{title}, {}", format_timestamp_ms(ms)), badge);
            }
            if let Ok(num) = rest.parse::<u64>() {
                let ms = if num < 10_000_000_000 {
                    num * 1000
                } else {
                    num
                };
                return (format!("{title}, {}", format_timestamp_ms(ms)), badge);
            }
            if let Some(ms) = modified_unix_ms {
                let human = humanize_slug(rest);
                if !human.is_empty() {
                    return (format!("{title}, {human}"), badge);
                }
                return (format!("{title}, {}", format_timestamp_ms(ms)), badge);
            }
        }
    }

    // Handle `YYYYMMDD-HHMMSS-<name>` naming scheme.
    if stem.len() >= 15
        && stem.as_bytes()[8] == b'-'
        && stem.as_bytes()[..8].iter().all(u8::is_ascii_digit)
        && stem.as_bytes()[9..15].iter().all(u8::is_ascii_digit)
    {
        let rest = stem[15..].trim_start_matches(['-', '_']);
        let human = humanize_slug(rest);
        let title = if human.is_empty() {
            "Recording".to_owned()
        } else {
            human
        };
        if let Some(ms) = modified_unix_ms {
            return (format!("{title}, {}", format_timestamp_ms(ms)), "LOG");
        }
        return (title, "LOG");
    }

    let badge = if stem.to_ascii_lowercase().contains("sim") {
        "SIM"
    } else if stem.to_ascii_lowercase().contains("usb") {
        "USB"
    } else {
        "LOG"
    };
    (humanize_slug(&stem), badge)
}

fn humanize_slug(raw: &str) -> String {
    let mut words = Vec::new();
    for part in raw.split(['_', '-', ' ']).filter(|s| !s.is_empty()) {
        let mut chars = part.chars();
        if let Some(first) = chars.next() {
            let mut word = String::new();
            for ch in first.to_uppercase() {
                word.push(ch);
            }
            word.push_str(chars.as_str());
            words.push(word);
        }
    }
    words.join(" ")
}

impl Hub {
    /// Renders the Recordings storage & library manager inside Settings → Recordings.
    pub(crate) fn runs_view(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let search_input = self.ensure_runs_search(window, cx);
        let query_raw = search_input.read(cx).value().to_string();
        if self.model.run_filter != query_raw {
            self.model.run_filter = query_raw;
        }
        let query = self.model.run_filter.trim().to_ascii_lowercase();
        let busy = self.model.recordings.busy();
        let has_project = self.model.project.is_some();
        let total_bytes: u64 = self.model.runs.iter().map(|r| r.bytes).sum();
        let deletable_count = self
            .model
            .runs
            .iter()
            .filter(|r| !self.model.field.capture_active(&r.path))
            .count();
        let sort = self.runs_sort;
        let hi = self.settings.highlighted_id == Some("recordings-library");
        let confirming_cleanup = self.settings.runs_confirm_cleanup;

        let mut rows: Vec<_> = self
            .model
            .runs
            .iter()
            .filter_map(|entry| {
                let filename = entry.path.file_name()?.to_string_lossy().into_owned();
                let (title, badge) = recording_display_name(&entry.path, entry.modified_unix_ms);
                if !query.is_empty()
                    && !filename.to_ascii_lowercase().contains(&query)
                    && !title.to_ascii_lowercase().contains(&query)
                    && !badge.to_ascii_lowercase().contains(&query)
                {
                    return None;
                }
                Some((filename, title, badge, entry.clone()))
            })
            .collect();

        match sort {
            RunSort::Newest => rows.sort_by(|a, b| {
                b.3.modified_unix_ms
                    .cmp(&a.3.modified_unix_ms)
                    .then_with(|| a.0.cmp(&b.0))
            }),
            RunSort::Oldest => rows.sort_by(|a, b| {
                a.3.modified_unix_ms
                    .cmp(&b.3.modified_unix_ms)
                    .then_with(|| a.0.cmp(&b.0))
            }),
            RunSort::Name => rows.sort_by_cached_key(|row| row.1.to_lowercase()),
            RunSort::Largest => rows.sort_by_key(|row| std::cmp::Reverse(row.3.bytes)),
        }

        let mut storage_rows: Vec<AnyElement> = Vec::new();
        if let Some(root) = self.model.root().map(Path::to_path_buf) {
            let runs_dir = root.join("runs");
            let dir_str = runs_dir.display().to_string();
            let dir_copy = dir_str.clone();
            storage_rows.push(
                setting_row(
                    "Project recordings folder",
                    dir_str,
                    hi,
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .child(toolbar_btn(
                            "runs-copy-dir",
                            "copy",
                            "Copy path",
                            true,
                            p,
                            cx,
                            move |hub, _, _| {
                                if crate::clipboard::set_text(&dir_copy) {
                                    hub.model.succeed("Recordings folder path copied");
                                } else {
                                    hub.model.fail("Clipboard unavailable");
                                }
                            },
                        ))
                        .child(toolbar_btn(
                            "runs-open-dir",
                            "folder",
                            "Open folder",
                            true,
                            p,
                            cx,
                            move |hub, _, _| {
                                if let Err(err) = std::fs::create_dir_all(&runs_dir) {
                                    hub.model.fail(err);
                                } else {
                                    crate::clipboard::open_folder(&runs_dir);
                                }
                            },
                        )),
                    p,
                )
                .into_any_element(),
            );
        } else {
            storage_rows.push(
                setting_row(
                    "Project recordings folder",
                    "Open a robot project to manage its `runs/` folder, or open any standalone `.log` file.",
                    hi,
                    div()
                        .text_size(ui_px(12.))
                        .text_color(p.dim)
                        .child("No project open"),
                    p,
                )
                .into_any_element(),
            );
        }

        let storage_summary = if has_project {
            format!(
                "{} {} ({})",
                self.model.runs.len(),
                if self.model.runs.len() == 1 {
                    "recording"
                } else {
                    "recordings"
                },
                format_bytes(total_bytes)
            )
        } else {
            "No project library loaded".to_owned()
        };

        let cleanup_controls = if confirming_cleanup {
            div()
                .flex()
                .items_center()
                .gap_1p5()
                .child(
                    Button::Destructive
                        .render("runs-cleanup-confirm", true, p)
                        .child(format!("Delete {deletable_count} recording(s)"))
                        .on_click(cx.listener(|hub, _, _, cx| {
                            hub.settings.runs_confirm_cleanup = false;
                            hub.runs_confirm_delete = None;
                            let targets: Vec<_> = hub
                                .model
                                .runs
                                .iter()
                                .filter(|r| !hub.model.field.capture_active(&r.path))
                                .map(|r| r.path.clone())
                                .collect();
                            let mut deleted = 0usize;
                            let mut errors = Vec::new();
                            for path in targets {
                                match std::fs::remove_file(&path) {
                                    Ok(()) => {
                                        hub.model.field.close_recordings_at(&path);
                                        deleted += 1;
                                    }
                                    Err(err) => {
                                        errors.push(format!("{}: {err}", path.display()));
                                    }
                                }
                            }
                            hub.model.refresh_runs();
                            if deleted > 0 {
                                hub.model.succeed(format!("Deleted {deleted} recording(s)"));
                            }
                            if !errors.is_empty() {
                                hub.model.fail(errors.join("\n"));
                            }
                            cx.notify();
                        })),
                )
                .child(ghost_btn(
                    "runs-cleanup-cancel",
                    "close",
                    "Cancel",
                    p,
                    cx,
                    |hub| {
                        hub.settings.runs_confirm_cleanup = false;
                    },
                ))
        } else {
            div().flex().items_center().gap_1p5().child(toolbar_btn(
                "runs-cleanup-ask",
                "trash",
                "Clean up all…",
                has_project && !busy && deletable_count > 0,
                p,
                cx,
                |hub, _, _| {
                    hub.settings.runs_confirm_cleanup = true;
                },
            ))
        };

        storage_rows.push(
            setting_row(
                "Library storage",
                storage_summary,
                false,
                cleanup_controls,
                p,
            )
            .into_any_element(),
        );

        let storage_section = section_block(
            "Storage & cleanup",
            Some("Recorded telemetry logs saved inside the active project."),
            storage_rows,
            p,
        );

        let actions_bar = div()
            .flex()
            .items_center()
            .justify_between()
            .flex_wrap()
            .gap_2()
            .child(
                div()
                    .px_1()
                    .text_size(ui_px(15.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_color(p.text)
                    .child("Recordings library"),
            )
            .child(
                div()
                    .flex()
                    .items_center()
                    .flex_wrap()
                    .gap_2()
                    .child(
                        Button::Primary
                            .render("runs-open-dialog", !busy, p)
                            .when(!busy, |el| {
                                el.on_click(cx.listener(|hub, _, w, cx| {
                                    let before = hub.model.field.pending_recordings.len();
                                    hub.model.open_recording();
                                    if hub.model.field.pending_recordings.len() > before {
                                        hub.model.page = Page::Field;
                                        hub.close_settings(w, cx);
                                    }
                                    cx.notify();
                                }))
                            })
                            .child(icon("record", if busy { p.muted } else { p.on_action }))
                            .child("Open recording…"),
                    )
                    .child(toolbar_btn(
                        "runs-import",
                        "plus",
                        "Import…",
                        has_project && !busy,
                        p,
                        cx,
                        |hub, _, _| hub.model.import_dialog(),
                    ))
                    .child(toolbar_btn(
                        "runs-compare",
                        "compare",
                        "Compare…",
                        !busy,
                        p,
                        cx,
                        |hub, w, cx| {
                            hub.model.compare_dialog();
                            if hub.model.recordings.busy() {
                                hub.model.page = Page::Field;
                                hub.close_settings(w, cx);
                            }
                        },
                    ))
                    .child(toolbar_btn(
                        "runs-refresh",
                        "refresh",
                        "Refresh",
                        has_project && !busy,
                        p,
                        cx,
                        |hub, _, _| hub.model.refresh_runs(),
                    )),
            );

        let sort_option = |id: &'static str, label: &'static str, val: RunSort| {
            let active = sort == val;
            controls::segment(id, active, true, p)
                .child(label)
                .on_click(cx.listener(move |hub, _, _, cx| {
                    hub.runs_sort = val;
                    cx.notify();
                }))
        };

        let mut list = div().flex().flex_col().gap_1();
        if self.model.runs.is_empty() {
            list = list.child(
                div()
                    .p_8()
                    .rounded_lg()
                    .bg(p.bg)
                    .border_1()
                    .border_dashed()
                    .border_color(p.border)
                    .flex()
                    .flex_col()
                    .items_center()
                    .gap_2()
                    .child(icon("record", p.dim))
                    .child(
                        div()
                            .text_size(ui_px(13.))
                            .font_weight(FontWeight::MEDIUM)
                            .text_color(p.muted)
                            .child(if has_project {
                                "No recordings in library yet"
                            } else {
                                "No project open"
                            }),
                    )
                    .child(
                        div()
                            .text_size(ui_px(12.))
                            .text_color(p.dim)
                            .child(if has_project {
                                "Import .log files or run a Live USB capture to populate your library."
                            } else {
                                "Open a project to browse its library, or use Open recording… for any standalone log."
                            }),
                    ),
            );
        } else if rows.is_empty() {
            list = list.child(
                div()
                    .p_5()
                    .rounded_lg()
                    .bg(p.bg)
                    .text_size(ui_px(12.))
                    .text_color(p.dim)
                    .child("No recordings match the current filter."),
            );
        } else {
            for (idx, (filename, title, _, entry)) in rows.into_iter().enumerate() {
                let opened = self.model.field.opened_path(&entry.path);
                let live_capture = self.model.field.capture_active(&entry.path);
                let confirming = self.runs_confirm_delete.as_ref() == Some(&entry.path);

                let mut meta_parts = vec![format_bytes(entry.bytes)];
                if let Some(ms) = entry.modified_unix_ms {
                    meta_parts.push(format_relative_ms(ms));
                }
                meta_parts.push(filename);
                let meta_line = meta_parts.join("    ");

                let path_open = entry.path.clone();
                let path_copy = entry.path.display().to_string();
                let path_del_ask = entry.path.clone();
                let path_del_confirm = entry.path.clone();
                let mut full_tip = entry.path.display().to_string();
                if let Some(ms) = entry.modified_unix_ms {
                    full_tip.push_str(&format!("\nModified {}", format_timestamp_ms(ms)));
                }

                list = list.child(
                    div()
                        .id(("run-row", idx))
                        .flex()
                        .items_center()
                        .justify_between()
                        .gap_3()
                        .pl_3()
                        .pr_2p5()
                        .py_2p5()
                        .border_b_1()
                        .border_color(p.border)
                        .map(|el| controls::interactive(el, p))
                        .role(Role::Button)
                        .aria_selected(opened)
                        .hover(move |s| s.bg(p.raised))
                        .tooltip(move |w, cx| {
                            gpui_component::tooltip::Tooltip::new(full_tip.clone()).build(w, cx)
                        })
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
                                        .gap_2()
                                        .child(
                                            div()
                                                .min_w_0()
                                                .truncate()
                                                .text_size(ui_px(13.5))
                                                .font_weight(FontWeight::MEDIUM)
                                                .text_color(p.text)
                                                .child(title),
                                        )
                                        .when(live_capture || opened, |el| {
                                            el.child(
                                                div()
                                                    .flex_none()
                                                    .text_size(ui_px(12.))
                                                    .text_color(if live_capture {
                                                        p.green
                                                    } else {
                                                        p.muted
                                                    })
                                                    .child(if live_capture {
                                                        "Recording"
                                                    } else {
                                                        "Open"
                                                    }),
                                            )
                                        }),
                                )
                                .child(
                                    div()
                                        .font_family(mono_font())
                                        .text_size(ui_px(12.))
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
                                .when(confirming, |el| {
                                    el.child(
                                        Button::Destructive
                                            .render(("run-del-confirm", idx), true, p)
                                            .child("Confirm delete")
                                            .on_click(cx.listener(move |hub, _, _, cx| {
                                                cx.stop_propagation();
                                                hub.runs_confirm_delete = None;
                                                match std::fs::remove_file(&path_del_confirm) {
                                                    Ok(()) => {
                                                        hub.model
                                                            .field
                                                            .close_recordings_at(&path_del_confirm);
                                                        hub.model.refresh_runs();
                                                        hub.model.succeed(format!(
                                                            "Deleted {}",
                                                            path_del_confirm
                                                                .file_name()
                                                                .map(|n| n
                                                                    .to_string_lossy()
                                                                    .into_owned())
                                                                .unwrap_or_else(|| {
                                                                    path_del_confirm
                                                                        .display()
                                                                        .to_string()
                                                                })
                                                        ));
                                                    }
                                                    Err(e) => hub.model.fail(format!(
                                                        "Could not delete {}: {e}",
                                                        path_del_confirm.display()
                                                    )),
                                                }
                                                cx.notify();
                                            })),
                                    )
                                    .child(ghost_btn(
                                        ("run-del-cancel", idx),
                                        "close",
                                        "Cancel",
                                        p,
                                        cx,
                                        |hub| {
                                            hub.runs_confirm_delete = None;
                                        },
                                    ))
                                })
                                .when(!confirming, |el| {
                                    el.child(ghost_btn(
                                        ("run-copy", idx),
                                        "copy",
                                        "",
                                        p,
                                        cx,
                                        move |hub| {
                                            if crate::clipboard::set_text(&path_copy) {
                                                hub.model.succeed("Recording path copied");
                                            }
                                        },
                                    ))
                                    .when(
                                        !busy && !live_capture,
                                        |el| {
                                            el.child(
                                                Button::Quiet
                                                    .render(("run-del", idx), true, p)
                                                    .w(ui_px(32.))
                                                    .px_0()
                                                    .tooltip(|w, cx| {
                                                        gpui_component::tooltip::Tooltip::new(
                                                            "Delete recording",
                                                        )
                                                        .build(w, cx)
                                                    })
                                                    .child(icon("trash", p.danger))
                                                    .on_click(cx.listener(move |hub, _, _, cx| {
                                                        cx.stop_propagation();
                                                        hub.runs_confirm_delete =
                                                            Some(path_del_ask.clone());
                                                        cx.notify();
                                                    })),
                                            )
                                        },
                                    )
                                }),
                        )
                        .on_click(cx.listener(move |hub, _, w, cx| {
                            if !hub.model.recordings.busy() {
                                hub.model.load_run(path_open.clone());
                                hub.model.page = Page::Field;
                                hub.close_settings(w, cx);
                                cx.notify();
                            }
                        })),
                );
            }
        }

        let library_card = div()
            .p_4()
            .rounded_xl()
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .flex()
            .flex_col()
            .gap_3()
            .when(!self.model.runs.is_empty(), |el| {
                el.child(
                    div()
                        .flex()
                        .items_center()
                        .justify_between()
                        .flex_wrap()
                        .gap_2()
                        .child(
                            controls::segments(p)
                                .child(sort_option("rs-new", "Newest", RunSort::Newest))
                                .child(sort_option("rs-old", "Oldest", RunSort::Oldest))
                                .child(sort_option("rs-name", "Name", RunSort::Name))
                                .child(sort_option("rs-size", "Largest", RunSort::Largest)),
                        )
                        .child(
                            div()
                                .w(ui_px(260.))
                                .max_w_full()
                                .child(Input::new(&search_input)),
                        ),
                )
            })
            .child(
                div()
                    .id("runs-scroll")
                    .max_h(ui_px(440.))
                    .overflow_y_scroll()
                    .child(list),
            );

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(storage_section)
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_2p5()
                    .child(actions_bar)
                    .child(library_card),
            )
    }

    fn ensure_runs_search(
        &mut self,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Entity<InputState> {
        if let Some(input) = &self.runs_search {
            return input.clone();
        }
        let initial = self.model.run_filter.clone();
        let input = cx.new(|cx| {
            InputState::new(window, cx)
                .default_value(initial)
                .placeholder("Filter recordings by name or date…")
        });
        cx.observe(&input, |_, _, cx| cx.notify()).detach();
        self.runs_search = Some(input.clone());
        input
    }
}

fn toolbar_btn(
    id: &'static str,
    glyph: &'static str,
    label: &'static str,
    enabled: bool,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub, &mut Window, &mut Context<Hub>) + 'static,
) -> Stateful<Div> {
    Button::Secondary
        .render(id, enabled, p)
        .when(enabled, |el| {
            el.on_click(cx.listener(move |hub, _, w, cx| {
                on_click(hub, w, cx);
                cx.notify();
            }))
        })
        .child(icon(glyph, if enabled { p.muted } else { p.dim }))
        .child(label)
}

fn ghost_btn(
    id: impl Into<ElementId>,
    glyph: &'static str,
    label: &'static str,
    p: Palette,
    cx: &Context<Hub>,
    on_click: impl Fn(&mut Hub) + 'static,
) -> Stateful<Div> {
    Button::Quiet
        .render(id, true, p)
        .when(label.is_empty(), |el| el.w(ui_px(32.)).px_0())
        .child(icon(glyph, p.dim))
        .when(!label.is_empty(), |el| el.child(label))
        .on_click(cx.listener(move |hub, _, _, cx| {
            cx.stop_propagation();
            on_click(hub);
            cx.notify();
        }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[core::prelude::v1::test]
    fn formats_recording_names_cleanly() {
        let (title, badge) = recording_display_name(Path::new("/runs/3.log"), None);
        assert_eq!(title, "SD Run #3");
        assert_eq!(badge, "SD LOG");

        let (title, badge) = recording_display_name(Path::new("/runs/match_q12_auton.log"), None);
        assert_eq!(title, "Match Q12 Auton");
        assert_eq!(badge, "LOG");

        let (title, badge) = recording_display_name(Path::new("/runs/usb-1709208000000.log"), None);
        assert!(title.starts_with("USB Capture, "));
        assert_eq!(badge, "USB");
        assert_eq!(
            recording_display_name(Path::new("usb-1709208000000123456-123-4.log"), None),
            (title, badge)
        );

        assert_eq!(
            recording_display_name(Path::new("sim-1709208000000-442854-0.log"), None),
            recording_display_name(Path::new("sim-1709208000000.log"), None)
        );
    }
}
