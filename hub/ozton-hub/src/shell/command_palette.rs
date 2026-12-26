//! T3 Code-inspired floating command palette with `>` actions filter and keyboard navigation.
use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};

use super::{icons::icon, Hub, Page};
use crate::theme::{mono_font, ui_px, ColorScheme, Palette};

#[derive(Default)]
pub(super) struct PaletteState {
    input: Option<Entity<InputState>>,
    selected: usize,
    scroll: ScrollHandle,
    reveal: bool,
    last_query: String,
    pub(super) was_open: bool,
}

impl PaletteState {
    fn reset_selection(&mut self) {
        self.selected = 0;
        self.reveal = true;
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Group {
    Navigate,
    Firmware,
    Project,
    Recordings,
    Appearance,
}

impl Group {
    fn label(self) -> &'static str {
        match self {
            Self::Navigate => "Navigate",
            Self::Firmware => "Firmware & Brain",
            Self::Project => "Project & workspace",
            Self::Recordings => "Recordings",
            Self::Appearance => "Appearance",
        }
    }
}

struct PaletteItem {
    group: Group,
    glyph: &'static str,
    title: String,
    subtitle: Option<String>,
    shortcut: &'static [&'static str],
    enabled: bool,
    run: fn(&mut Hub),
}

fn nav_page(hub: &mut Hub, page: Page) {
    hub.model.page = page;
}

fn build_items(hub: &Hub) -> Vec<PaletteItem> {
    let m = &hub.model;
    let has_project = m.project.is_some();
    let slot = m.deployment.target_slot();
    let build_blocked = m.build_blocked();
    let pipe_blocked = m.pipeline_blocked();
    let brain_ready = m.v5.brain_device().is_some()
        || m.v5.snapshot.as_ref().is_some_and(|s| {
            matches!(
                s.link,
                ozton_v5::ControllerLink::Tethered | ozton_v5::ControllerLink::Wireless
            )
        });
    let scheme = m.prefs.scheme();

    vec![
        // Navigation
        PaletteItem {
            group: Group::Navigate,
            glyph: "robot",
            title: "Go to Robot".into(),
            subtitle: Some("Geometry, hardware devices, sensor mounts".into()),
            shortcut: &[],
            enabled: has_project,
            run: |h| nav_page(h, Page::Robot),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "field",
            title: "Go to Field".into(),
            subtitle: Some("Live USB, camera, simulation, and replay".into()),
            shortcut: &[],
            enabled: true,
            run: |h| nav_page(h, Page::Field),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "nodes",
            title: "Go to Behaviors".into(),
            subtitle: Some("Edit simulated teammate profiles and route assignments".into()),
            shortcut: &[],
            enabled: has_project,
            run: |h| nav_page(h, Page::Behaviors),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "record",
            title: "Manage Recordings".into(),
            subtitle: Some("Browse, import, and clean up telemetry logs in Settings".into()),
            shortcut: &[],
            enabled: true,
            run: |h| {
                h.model.open_settings_requested =
                    Some(crate::workspaces::settings::SettingsSection::Recordings);
            },
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "chip",
            title: "Go to Firmware".into(),
            subtitle: Some("Brain slots, build profiles, and staged artifacts".into()),
            shortcut: &[],
            enabled: has_project,
            run: |h| nav_page(h, Page::Deploy),
        },
        PaletteItem {
            group: Group::Navigate,
            glyph: "gear",
            title: "Open Settings".into(),
            subtitle: Some("General, appearance, workspace, 3D, firmware, MCP".into()),
            shortcut: &["Ctrl", ","],
            enabled: true,
            run: |h| {
                h.model.open_settings_requested =
                    Some(crate::workspaces::settings::SettingsSection::General);
            },
        },
        // Firmware & Brain
        PaletteItem {
            group: Group::Firmware,
            glyph: "build",
            title: "Build and stage firmware".into(),
            subtitle: build_blocked
                .map(str::to_owned)
                .or_else(|| Some(format!("Target Slot {slot}"))),
            shortcut: &["Ctrl", "Shift", "B"],
            enabled: build_blocked.is_none(),
            run: |h| h.model.start_build(),
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "upload",
            title: format!("Build and upload to Slot {slot}"),
            subtitle: pipe_blocked.map(str::to_owned),
            shortcut: &["Ctrl", "Shift", "U"],
            enabled: pipe_blocked.is_none(),
            run: |h| h.model.start_upload(),
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "play",
            title: format!("Build, upload and run Slot {slot}"),
            subtitle: pipe_blocked.map(str::to_owned),
            shortcut: &["Ctrl", "Shift", "R"],
            enabled: pipe_blocked.is_none(),
            run: |h| h.model.start_run(),
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "play",
            title: format!("Run Brain Slot {slot}"),
            subtitle: (!brain_ready).then(|| "Connect a V5 Brain".into()),
            shortcut: &[],
            enabled: brain_ready && !m.deployment.busy(),
            run: |h| {
                match h.model.deployment.run_target_slot() {
                    Ok(msg) => h.model.succeed(msg),
                    Err(e) => h.model.fail(e),
                }
                h.model.v5.trigger_refresh();
            },
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "stop",
            title: format!("Stop Brain Slot {slot}"),
            subtitle: (!brain_ready).then(|| "Connect a V5 Brain".into()),
            shortcut: &[],
            enabled: brain_ready && !m.deployment.busy() && !m.field.usb_active(),
            run: |h| {
                match h.model.deployment.stop_target_slot() {
                    Ok(msg) => h.model.succeed(msg),
                    Err(e) => h.model.fail(e),
                }
                h.model.v5.trigger_refresh();
            },
        },
        PaletteItem {
            group: Group::Firmware,
            glyph: "refresh",
            title: "Refresh connected V5 devices".into(),
            subtitle: Some("Re-scan USB ports, Brain slots, and batteries".into()),
            shortcut: &[],
            enabled: !m.v5.paused_for_io,
            run: |h| h.model.v5.trigger_refresh(),
        },
        // Project & Workspace
        PaletteItem {
            group: Group::Project,
            glyph: "plus",
            title: "New robot project…".into(),
            subtitle: None,
            shortcut: &[],
            enabled: !m.busy() && !m.has_changes() && !m.recordings_active(),
            run: |h| h.model.new_project(),
        },
        PaletteItem {
            group: Group::Project,
            glyph: "folder",
            title: "Open project folder…".into(),
            subtitle: None,
            shortcut: &[],
            enabled: !m.busy(),
            run: |h| h.model.pick_project(),
        },
        PaletteItem {
            group: Group::Project,
            glyph: "check",
            title: "Save changes".into(),
            subtitle: (!m.has_changes()).then(|| "No unsaved changes".into()),
            shortcut: &["Ctrl", "S"],
            enabled: has_project && m.has_changes() && !m.busy(),
            run: |h| {
                h.model.save_changes();
            },
        },
        PaletteItem {
            group: Group::Project,
            glyph: "close",
            title: "Close project".into(),
            subtitle: None,
            shortcut: &[],
            enabled: has_project && !m.busy() && !m.field.usb_active(),
            run: |h| h.model.close_project(),
        },
        PaletteItem {
            group: Group::Project,
            glyph: "terminal",
            title: "Toggle Terminal panel".into(),
            subtitle: None,
            shortcut: &["Ctrl", "`"],
            enabled: true,
            run: |h| h.model.terminal.toggle(),
        },
        // Recordings
        PaletteItem {
            group: Group::Recordings,
            glyph: "record",
            title: "Open recording…".into(),
            subtitle: None,
            shortcut: &["Ctrl", "O"],
            enabled: !m.recordings.busy(),
            run: |h| h.model.open_recording(),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "plus",
            title: "Import recordings…".into(),
            subtitle: None,
            shortcut: &[],
            enabled: has_project && !m.recordings.busy(),
            run: |h| h.model.import_dialog(),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "compare",
            title: "Compare recordings…".into(),
            subtitle: None,
            shortcut: &[],
            enabled: !m.recordings.busy(),
            run: |h| h.model.compare_dialog(),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "play",
            title: "Play / Run recording".into(),
            subtitle: None,
            shortcut: &["F5"],
            enabled: has_project && !m.recordings.busy(),
            run: |h| h.model.run_recording(),
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "export",
            title: "Export to Blender…".into(),
            subtitle: Some("Export the active Field recording as a .blend scene".into()),
            shortcut: &[],
            enabled: m
                .field
                .tabs
                .iter()
                .any(|tab| Some(tab.id) == m.field.active && tab.has_route_history()),
            run: |h| {
                if let Some(id) = h.model.field.active {
                    h.model.open_export(id);
                }
            },
        },
        PaletteItem {
            group: Group::Recordings,
            glyph: "export",
            title: "Export run report…".into(),
            subtitle: None,
            shortcut: &[],
            enabled: has_project && m.field.recording().is_some(),
            run: |h| h.model.export_report(),
        },
        // Appearance
        PaletteItem {
            group: Group::Appearance,
            glyph: "moon",
            title: "Switch to Dark theme".into(),
            subtitle: (scheme == ColorScheme::Dark).then(|| "Active".into()),
            shortcut: &[],
            enabled: true,
            run: |h| {
                h.model.prefs.set_scheme(ColorScheme::Dark);
                h.model.persist_preferences();
            },
        },
        PaletteItem {
            group: Group::Appearance,
            glyph: "sun",
            title: "Switch to Light theme".into(),
            subtitle: (scheme == ColorScheme::Light).then(|| "Active".into()),
            shortcut: &[],
            enabled: true,
            run: |h| {
                h.model.prefs.set_scheme(ColorScheme::Light);
                h.model.persist_preferences();
            },
        },
        PaletteItem {
            group: Group::Appearance,
            glyph: "display",
            title: "Follow System appearance".into(),
            subtitle: (scheme == ColorScheme::System).then(|| "Active".into()),
            shortcut: &[],
            enabled: true,
            run: |h| {
                h.model.prefs.set_scheme(ColorScheme::System);
                h.model.persist_preferences();
            },
        },
        PaletteItem {
            group: Group::Appearance,
            glyph: "refresh",
            title: "Reset UI scale to 100%".into(),
            subtitle: None,
            shortcut: &[],
            enabled: m.prefs.scale.is_some(),
            run: |h| {
                h.model.prefs.scale = None;
                h.model.persist_preferences();
            },
        },
    ]
}

impl Hub {
    fn ensure_palette_input(
        &mut self,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Entity<InputState> {
        if let Some(input) = self.palette.input.clone() {
            if !self.palette.was_open {
                input.update(cx, |state, cx| {
                    state.set_value(String::new(), window, cx);
                });
                input.focus_handle(cx).focus(window, cx);
                self.palette.reset_selection();
                self.palette.last_query.clear();
            }
            self.palette.was_open = true;
            return input;
        }
        let input = cx.new(|cx| {
            InputState::new(window, cx).placeholder("Search commands, or type > for actions…")
        });
        cx.observe(&input, |_, _, cx| cx.notify()).detach();
        input.focus_handle(cx).focus(window, cx);
        self.palette.input = Some(input.clone());
        self.palette.was_open = true;
        self.palette.reset_selection();
        input
    }

    pub(super) fn command_palette(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let input = self.ensure_palette_input(window, cx);
        let height = f32::from(window.viewport_size().height) / self.model.prefs.ui_scale();
        let top = (height * 0.10).min(88.);
        let results_height = (height - top - 112.).clamp(48., 390.);
        let raw_query = input.read(cx).value().to_string();
        if raw_query != self.palette.last_query {
            self.palette.last_query.clone_from(&raw_query);
            self.palette.reset_selection();
        }

        let trimmed = raw_query.trim_start();
        let actions_only = trimmed.starts_with('>');
        let filter = trimmed
            .strip_prefix('>')
            .unwrap_or(trimmed)
            .trim()
            .to_ascii_lowercase();

        let all_items = build_items(self);
        let filtered: Vec<(usize, PaletteItem)> = all_items
            .into_iter()
            .filter(|item| !actions_only || item.group != Group::Navigate)
            .filter(|item| {
                if filter.is_empty() {
                    return true;
                }
                item.title.to_ascii_lowercase().contains(&filter)
                    || item
                        .subtitle
                        .as_deref()
                        .is_some_and(|s| s.to_ascii_lowercase().contains(&filter))
                    || item.group.label().to_ascii_lowercase().contains(&filter)
            })
            .enumerate()
            .collect();

        let total = filtered.len();
        if total > 0 && self.palette.selected >= total {
            self.palette.reset_selection();
        }
        let selected_idx = self.palette.selected;
        let active_run: Option<fn(&mut Hub)> = filtered
            .iter()
            .find(|(idx, item)| *idx == selected_idx && item.enabled)
            .map(|(_, item)| item.run);

        let mut list = div()
            .id("palette-scroll")
            .track_scroll(&self.palette.scroll)
            .max_h(ui_px(results_height))
            .overflow_y_scroll()
            .p_2();
        let reveal = std::mem::take(&mut self.palette.reveal);
        let mut headings = 0;
        if filtered.is_empty() {
            list = list.child(
                div()
                    .py_8()
                    .flex()
                    .justify_center()
                    .text_size(ui_px(13.))
                    .text_color(p.dim)
                    .child("No matching commands"),
            );
        } else {
            let mut last_group: Option<Group> = None;
            for (idx, item) in filtered {
                if last_group != Some(item.group) {
                    last_group = Some(item.group);
                    headings += 1;
                    list = list.child(
                        div()
                            .px_2p5()
                            .pt_2()
                            .pb_1()
                            .text_size(ui_px(10.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.dim)
                            .child(item.group.label()),
                    );
                }
                let is_sel = idx == selected_idx;
                if is_sel && reveal {
                    self.palette
                        .scroll
                        .scroll_to_item(if idx == 0 { 0 } else { idx + headings });
                }
                let enabled = item.enabled;
                let run_fn = item.run;
                let fg = if !enabled {
                    p.dim
                } else if is_sel {
                    p.text
                } else {
                    p.muted
                };
                list = list.child(
                    div()
                        .id(("cmd-item", idx))
                        .flex()
                        .items_center()
                        .justify_between()
                        .gap_3()
                        .h(ui_px(38.))
                        .px_2p5()
                        .rounded_lg()
                        .bg(if is_sel { p.raised } else { rgba(0) })
                        .when(!enabled, |el| el.opacity(0.8))
                        .when(enabled, |el| el.cursor_pointer())
                        .on_mouse_move(cx.listener(move |hub, _, _, cx| {
                            if hub.palette.selected != idx {
                                hub.palette.selected = idx;
                                cx.notify();
                            }
                        }))
                        .on_click(cx.listener(move |hub, _, window, cx| {
                            if enabled {
                                hub.close_palette(window, cx);
                                run_fn(hub);
                                cx.notify();
                            }
                        }))
                        .child(
                            div()
                                .flex()
                                .items_center()
                                .gap_2p5()
                                .min_w_0()
                                .flex_1()
                                .child(
                                    div()
                                        .w(ui_px(2.))
                                        .h(ui_px(18.))
                                        .flex_none()
                                        .rounded_full()
                                        .bg(if is_sel && enabled { p.accent } else { rgba(0) }),
                                )
                                .child(icon(
                                    item.glyph,
                                    if is_sel && enabled { p.accent } else { fg },
                                ))
                                .child(
                                    div()
                                        .text_size(ui_px(13.))
                                        .font_weight(if is_sel {
                                            FontWeight::MEDIUM
                                        } else {
                                            FontWeight::NORMAL
                                        })
                                        .text_color(fg)
                                        .truncate()
                                        .child(item.title),
                                )
                                .when_some(
                                    item.subtitle.filter(|_| {
                                        window.viewport_size().width
                                            > ui_px(540.).to_pixels(window.rem_size())
                                    }),
                                    |el, sub| {
                                        el.child(
                                            div()
                                                .text_size(ui_px(11.))
                                                .text_color(p.dim)
                                                .truncate()
                                                .child(sub),
                                        )
                                    },
                                ),
                        )
                        .when(!item.shortcut.is_empty(), |el| {
                            el.child(div().flex().flex_none().items_center().gap_1().children(
                                item.shortcut.iter().map(|key| {
                                    div()
                                        .px_1p5()
                                        .py(ui_px(1.))
                                        .rounded_sm()
                                        .bg(p.bg)
                                        .border_1()
                                        .border_color(p.border)
                                        .font_family(mono_font())
                                        .text_size(ui_px(10.))
                                        .text_color(p.dim)
                                        .child(*key)
                                }),
                            ))
                        }),
                );
            }
        }

        let card = div()
            .id("command-palette")
            .w(ui_px(580.))
            .max_w(relative(0.92))
            .bg(p.panel)
            .border_1()
            .border_color(p.border)
            .rounded_xl()
            .overflow_hidden()
            .shadow_lg()
            .flex()
            .flex_col()
            .on_mouse_down(MouseButton::Left, |_, _, cx| cx.stop_propagation())
            .on_key_down(cx.listener(move |hub, e: &KeyDownEvent, window, cx| {
                match e.keystroke.key.as_str() {
                    "escape" => {
                        hub.close_palette(window, cx);
                        cx.stop_propagation();
                        cx.notify();
                    }
                    "down" => {
                        if total > 0 {
                            hub.palette.reveal = true;
                            hub.palette.selected = (hub.palette.selected + 1) % total;
                            cx.stop_propagation();
                            cx.notify();
                        }
                    }
                    "up" => {
                        if total > 0 {
                            hub.palette.reveal = true;
                            hub.palette.selected = if hub.palette.selected == 0 {
                                total - 1
                            } else {
                                hub.palette.selected - 1
                            };
                            cx.stop_propagation();
                            cx.notify();
                        }
                    }
                    "enter" => {
                        if let Some(run_fn) = active_run {
                            hub.close_palette(window, cx);
                            run_fn(hub);
                            cx.stop_propagation();
                            cx.notify();
                        }
                    }
                    _ => {}
                }
            }))
            .child(
                div()
                    .flex()
                    .items_center()
                    .gap_2p5()
                    .px_3p5()
                    .py_2p5()
                    .border_b_1()
                    .border_color(p.border)
                    .child(icon("search", p.accent))
                    .when(actions_only, |el| {
                        el.child(
                            div()
                                .px_1p5()
                                .py(ui_px(1.))
                                .rounded_sm()
                                .bg(p.raised)
                                .border_1()
                                .border_color(p.border)
                                .text_size(ui_px(10.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.accent)
                                .child("Actions"),
                        )
                    })
                    .child(
                        div()
                            .flex_1()
                            .min_w_0()
                            .child(Input::new(&input).appearance(false)),
                    )
                    .child(
                        div()
                            .id("palette-esc-hint")
                            .px_1p5()
                            .py_0p5()
                            .rounded_sm()
                            .bg(p.bg)
                            .border_1()
                            .border_color(p.border)
                            .font_family(mono_font())
                            .text_size(ui_px(10.))
                            .text_color(p.dim)
                            .cursor_pointer()
                            .child("ESC")
                            .on_click(cx.listener(|hub, _, window, cx| {
                                hub.close_palette(window, cx);
                                cx.notify();
                            })),
                    ),
            )
            .child(list)
            .child(
                div()
                    .flex()
                    .items_center()
                    .justify_between()
                    .px_3p5()
                    .py_2()
                    .border_t_1()
                    .border_color(p.border)
                    .bg(p.bg)
                    .text_size(ui_px(11.))
                    .text_color(p.dim)
                    .child("↑↓  Navigate      ↵  Run      >  Actions only")
                    .child("Esc Close"),
            );

        div()
            .absolute()
            .inset_0()
            .bg(rgba(0x00000066))
            .flex()
            .justify_center()
            .items_start()
            .pt(ui_px(top))
            .occlude()
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|hub, _, window, cx| {
                    hub.close_palette(window, cx);
                    cx.notify();
                }),
            )
            .child(card)
    }

    pub(super) fn close_palette(&mut self, window: &mut Window, cx: &mut Context<Self>) {
        self.model.command = None;
        self.palette.was_open = false;
        self.focus.focus(window, cx);
    }
}
