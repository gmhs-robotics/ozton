//! Reusable Recordings storage & library UI rendered inside Settings → Recordings,
//! plus readable display naming shared across Field session tabs.
use std::{io::Read, path::Path};

use gpui_component::scroll::ScrollableElement as _;

pub(crate) fn recording_link(path: &Path) -> std::io::Result<url::Url> {
    url::Url::from_file_path(std::path::absolute(path)?).map_err(|_| {
        std::io::Error::other(format!("Cannot create a file link for {}", path.display()))
    })
}

mod commands;
pub(crate) use commands::LibraryCommand;
use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};

use crate::{
    app::{
        commands::Action,
        deploy::format::{format_bytes, format_relative_ms, format_timestamp_ms},
    },
    shell::{commands::Command, Hub, Page},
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

// Older captures used millisecond stamps. Current writers use nanoseconds.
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

fn matches_recording(query: &str, filename: &str, title: &str, badge: &str) -> bool {
    if query.is_empty() {
        return true;
    }
    let searchable = format!("{title} {badge} {filename}").to_lowercase();
    query
        .split_whitespace()
        .all(|word| searchable.contains(word))
}

fn field_name(stem: &str) -> Option<(&'static str, u64)> {
    for (prefix, name) in [
        ("field-camera-", "Camera"),
        ("field-usb-", "USB"),
        ("field-simulation-", "Simulation"),
        ("field-", "Field session"),
        ("mixed-", "Field session"),
    ] {
        if let Some(stamp) = stem.strip_prefix(prefix).and_then(capture_timestamp_ms) {
            return Some((name, stamp));
        }
    }
    None
}

fn field_title(name: &str, stamp: u64) -> String {
    let Ok(time) = time::OffsetDateTime::from_unix_timestamp((stamp / 1000) as i64) else {
        return name.to_owned();
    };
    format!(
        "{name} · {} {:02}:{:02}:{:02} UTC",
        time.date(),
        time.hour(),
        time.minute(),
        time.second()
    )
}

// Only inspect opening declarations. A later connection can add other sources.
fn opening_sources(path: &Path) -> std::io::Result<String> {
    use crate::log::{RecordingReader, SessionBuilder};
    let file = std::fs::File::open(path)?;
    let mut reader = RecordingReader::new(file.take(32 * 1024))?;
    let mut decoder = ozton_log::Decoder::default();
    let mut builder = SessionBuilder::default();
    let mut buffer = [0; 4096];
    'prefix: for _ in 0..8 {
        let count = reader.read(&mut buffer)?;
        if count == 0 {
            break;
        }
        decoder.push(&buffer[..count]);
        for packet in decoder.by_ref() {
            if !matches!(
                packet.kind(),
                ozton_log::mixed::SESSION | ozton_log::mixed::INPUT
            ) {
                break 'prefix;
            }
            builder.push_packet(&packet)?;
        }
    }
    let sources = builder
        .snapshot()
        .into_iter()
        .filter_map(|session| session.input)
        .map(|info| info.references.get("title").cloned().unwrap_or(info.id))
        .collect::<Vec<_>>();
    Ok(sources.join(" + "))
}

pub(crate) fn library_display_name(path: &Path, modified: Option<u64>) -> (String, &'static str) {
    if let Some((fallback, stamp)) = path
        .file_stem()
        .and_then(|stem| stem.to_str())
        .and_then(field_name)
    {
        let sources = opening_sources(path).ok().filter(|names| !names.is_empty());
        return (
            field_title(sources.as_deref().unwrap_or(fallback), stamp),
            "FIELD",
        );
    }
    recording_display_name(path, modified)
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

    if let Some((name, stamp)) = field_name(&stem) {
        return (field_title(name, stamp), "FIELD");
    }
    if stem.split_once('-').is_some_and(|(commit, number)| {
        commit.len() == 7
            && commit.bytes().all(|byte| byte.is_ascii_hexdigit())
            && !number.is_empty()
            && number.bytes().all(|byte| byte.is_ascii_digit())
    }) {
        return (stem, "SD LOG");
    }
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
        let query = self.model.run_filter.trim().to_lowercase();
        let busy = self.model.recordings.busy();
        let has_project = self.model.project.is_some();
        let total_bytes: u64 = self.model.runs.iter().map(|r| r.bytes).sum();
        let deletable_count = self
            .model
            .runs
            .iter()
            .filter(|r| self.model.field.capture_state(&r.path).is_none())
            .count();
        let sort = self.runs_sort;
        let hi = self.settings.highlighted_id == Some("recordings-library");
        let confirmed_count = self.settings.runs_confirm_cleanup.len();

        let mut rows: Vec<_> = self
            .model
            .runs
            .iter()
            .filter_map(|entry| {
                let filename = entry.path.file_name()?.to_string_lossy().into_owned();
                let (title, badge) = &entry.display;
                if self.runs_confirm_delete.as_ref() != Some(&entry.path)
                    && !matches_recording(&query, &filename, title, badge)
                {
                    return None;
                }
                Some((filename, title.clone(), badge, entry))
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
                            move |hub, _, cx| {
                                crate::clipboard::set_text(cx, &dir_copy);
                                hub.model.succeed("Recordings folder path copied");
                            },
                        ))
                        .child(toolbar_btn(
                            "runs-open-dir",
                            "folder",
                            "Open folder",
                            true,
                            p,
                            cx,
                            move |hub, _, cx| {
                                if let Err(err) = std::fs::create_dir_all(&runs_dir) {
                                    hub.model.fail(err);
                                } else {
                                    cx.open_with_system(&runs_dir);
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

        let cleanup_controls = if confirmed_count != 0 {
            div()
                .flex()
                .items_center()
                .gap_1p5()
                .child(
                    Button::Destructive
                        .component("runs-cleanup-confirm", true, p)
                        .child(format!("Delete {confirmed_count} recording(s)"))
                        .on_click(cx.listener(|hub, _, window, cx| {
                            hub.dispatch(Command::Recordings(LibraryCommand::CleanUp), window, cx);
                        })),
                )
                .child(ghost_btn(
                    "runs-cleanup-cancel",
                    "close",
                    "Cancel",
                    p,
                    cx,
                    Command::Recordings(LibraryCommand::ConfirmCleanUp(false)),
                ))
        } else {
            div().flex().items_center().gap_1p5().child(toolbar_btn(
                "runs-cleanup-ask",
                "trash",
                "Clean up all…",
                has_project && !busy && deletable_count > 0,
                p,
                cx,
                |hub, window, cx| {
                    hub.dispatch(
                        Command::Recordings(LibraryCommand::ConfirmCleanUp(true)),
                        window,
                        cx,
                    );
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
                            .component("runs-open-dialog", !busy, p)
                            .when(!busy, |el| {
                                el.on_click(cx.listener(|hub, _, w, cx| {
                                    let before = hub.model.field.pending_recordings.len();
                                    hub.dispatch(Command::Action(Action::OpenRecording), w, cx);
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
                        |hub, window, cx| {
                            hub.dispatch(Command::Action(Action::Import), window, cx);
                        },
                    ))
                    .child(toolbar_btn(
                        "runs-compare",
                        "compare",
                        "Compare…",
                        !busy,
                        p,
                        cx,
                        |hub, w, cx| {
                            hub.dispatch(Command::CompareRecordings, w, cx);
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
                        |hub, window, cx| {
                            hub.dispatch(Command::Recordings(LibraryCommand::Refresh), window, cx);
                        },
                    )),
            );

        let sort_option = |id: &'static str, label: &'static str, val: RunSort| {
            let active = sort == val;
            controls::segment(id, active, true)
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
                                "Field sessions record automatically when a source is ready. You can also import .log files."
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
                let capture = self.model.field.capture_state(&entry.path);
                let confirming = self.runs_confirm_delete.as_ref() == Some(&entry.path);

                let mut meta_parts = vec![format_bytes(entry.bytes)];
                if let Some(ms) = entry.modified_unix_ms {
                    meta_parts.push(format_relative_ms(ms));
                }
                meta_parts.push(filename);
                let meta_line = meta_parts.join("    ");

                let path_open = entry.path.clone();
                let path_menu = entry.path.clone();
                let path_del_ask = entry.path.clone();
                let path_del_confirm = entry.path.clone();
                let mut full_tip = entry.path.display().to_string();
                if let Some(ms) = entry.modified_unix_ms {
                    full_tip.push_str(&format!("\nModified {}", format_timestamp_ms(ms)));
                }

                list = list.child(
                    div()
                        .id(("run-row", idx))
                        .on_mouse_down(
                            MouseButton::Right,
                            cx.listener(move |hub, event: &MouseDownEvent, w, cx| {
                                cx.stop_propagation();
                                hub.open_recording_menu(&path_menu, event.position, w, cx);
                            }),
                        )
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
                        .when(self.context_menu.is_none(), |el| {
                            el.tooltip(move |w, cx| {
                                gpui_component::tooltip::Tooltip::new(full_tip.clone()).build(w, cx)
                            })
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
                                        .when(capture.is_some() || opened, |el| {
                                            el.child(
                                                div()
                                                    .flex_none()
                                                    .text_size(ui_px(12.))
                                                    .text_color(match capture {
                                                        Some(crate::workspaces::field::CaptureStatus::Recording) => p.red,
                                                        Some(crate::workspaces::field::CaptureStatus::Failed) => p.danger,
                                                        _ => p.muted,
                                                    })
                                                    .child(capture.map_or("Open", |status| status.label())),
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
                                            .component(("run-del-confirm", idx), true, p)
                                            .child("Confirm delete")
                                            .on_click(cx.listener(move |hub, _, window, cx| {
                                                cx.stop_propagation();
                                                hub.dispatch(
                                                    Command::Recordings(LibraryCommand::Delete(
                                                        path_del_confirm.clone(),
                                                    )),
                                                    window,
                                                    cx,
                                                );
                                            })),
                                    )
                                    .child(ghost_btn(
                                        ("run-del-cancel", idx),
                                        "close",
                                        "Cancel",
                                        p,
                                        cx,
                                        Command::Recordings(LibraryCommand::ConfirmDelete(None)),
                                    ))
                                })
                                .when(!confirming, |el| {
                                    let actions = crate::shell::context_menus::recording_actions(&entry.path)
                                        .into_iter()
                                        .filter(|(_, _, action)| {
                                            !matches!(action, Command::CopyRecordingLink(_)) && action.enabled(self)
                                        })
                                        .map(|(label, glyph, action)| {
                                            ghost_btn((glyph, idx), glyph, "", p, cx, action)
                                                .accessibility_label(label)
                                                .tooltip(label)
                                        });
                                    el.children(actions)
                                    .when(
                                        !busy && capture.is_none(),
                                        |el| {
                                            el.child(
                                                Button::Quiet
                                                    .component(("run-del", idx), true, p)
                                                    .w(ui_px(32.))
                                                    .px_0()
                                                    .accessibility_label("Delete recording")
                                                    .tooltip("Delete recording")
                                                    .child(icon("trash", p.danger))
                                                    .on_click(cx.listener(
                                                        move |hub, _, window, cx| {
                                                            cx.stop_propagation();
                                                            hub.dispatch(
                                                                Command::Recordings(
                                                                    LibraryCommand::ConfirmDelete(
                                                                        Some(path_del_ask.clone()),
                                                                    ),
                                                                ),
                                                                window,
                                                                cx,
                                                            );
                                                        },
                                                    )),
                                            )
                                        },
                                    )
                                }),
                        )
                        .on_click(cx.listener(move |hub, _, w, cx| {
                            if hub.model.field.capture_busy(&path_open) {
                                hub.model.feedback.info("Pause recording and wait for saving to finish before opening it".into());
                                cx.notify();
                            } else if hub.dispatch(Command::LoadRecording(path_open.clone()), w, cx) {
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
                    .overflow_y_scrollbar()
                    .id("runs-scroll")
                    .max_h(ui_px(440.))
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
                .placeholder("Search source, date or filename…")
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
) -> gpui_component::button::Button {
    Button::Secondary
        .component(id, enabled, p)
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
    command: Command,
) -> gpui_component::button::Button {
    Button::Quiet
        .component(id, true, p)
        .when(label.is_empty(), |el| el.w(ui_px(32.)).px_0())
        .child(icon(glyph, p.dim))
        .when(!label.is_empty(), |el| el.child(label))
        .on_click(cx.listener(move |hub, _, window, cx| {
            cx.stop_propagation();
            hub.dispatch(command.clone(), window, cx);
        }))
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use super::{library_display_name, matches_recording, recording_link};

    #[test]
    fn sd_log_titles_keep_the_filterable_commit_and_run_number() {
        let name = "d49b821-25.log";
        let (title, badge) = library_display_name(Path::new(name), None);
        assert_eq!(title, "d49b821-25");
        assert_eq!(badge, "SD LOG");
        assert!(matches_recording("d49b821 sd", name, &title, badge));
        assert_eq!(
            library_display_name(Path::new("25.log"), None).0,
            "SD Run #25"
        );
    }

    #[test]
    fn legacy_mixed_camera_run_uses_the_source_and_start_time_even_after_copying() {
        use ozton_workspace::capture::{InputInfo, MixedWriter};
        let root = tempfile::tempdir().unwrap();
        let filename = "mixed-1798707911347446684-43333-2.log";
        let path = root.path().join(filename);
        assert_eq!(
            library_display_name(&path, None).0,
            "Field session · 2026-12-31 09:05:11 UTC"
        );
        let mut writer = MixedWriter::compact(&path).unwrap();
        let mut info = InputInfo::new("camera-1", "robot-1", None);
        info.references
            .insert("title".into(), "Camera · Tripod".into());
        writer.attach(&info).unwrap();
        writer.finish().unwrap();
        let (title, badge) = library_display_name(&path, Some(0));
        assert_eq!(title, "Camera · Tripod · 2026-12-31 09:05:11 UTC");
        for query in ["camera 09:05", "field tripod", "mixed 2026-12-31", filename] {
            assert!(matches_recording(query, filename, &title, badge));
        }
        assert!(!matches_recording("usb", filename, &title, badge));
        assert_eq!(
            library_display_name(Path::new("field-camera-1798707911347-1-2.log"), None).0,
            "Camera · 2026-12-31 09:05:11 UTC"
        );
    }

    #[test]
    fn recording_links_round_trip_relative_paths_and_reserved_characters() {
        let path = Path::new("runs/replay #2 100% Δ.log");
        let link = recording_link(path).unwrap();
        assert_eq!(link.scheme(), "file");
        assert!(link.fragment().is_none());
        assert_eq!(
            link.to_file_path().unwrap(),
            std::path::absolute(path).unwrap()
        );
    }
}
