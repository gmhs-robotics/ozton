//! Firmware & Deploy, Companion & Phone, Agent & MCP, Storage & Paths,
//! Diagnostics, and About settings panels.
use gpui::{prelude::*, *};

use super::primitives::{outline_btn, section_block, setting_row, stepper_control, toggle_switch};
use crate::{
    desktop_shell::{icons::brand, Hub, Menu, Page},
    prefs_path,
    theme::{ui_px, Palette, ThemeCatalog},
};

impl Hub {
    pub(super) fn render_firmware_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id;
        let slot = if self.model.project.is_some() {
            self.model.deployment.slot.clamp(1, 8)
        } else {
            self.model.prefs.default_slot()
        };
        let logging = if self.model.project.is_some() {
            self.model.deployment.logging
        } else {
            self.model.prefs.default_logging_build()
        };
        let logging_supported = self
            .model
            .deployment
            .firmware
            .as_ref()
            .map_or(true, |f| f.logging_available);
        let cold = if self.model.project.is_some() {
            self.model.deployment.cold
        } else {
            self.model.prefs.default_cold_upload()
        };

        let firmware_info = self
            .model
            .deployment
            .firmware
            .as_ref()
            .map(|f| format!("{} / {} · thumbv7a-vex-v5", f.package, f.binary))
            .unwrap_or_else(|| "Open a robot project to inspect its firmware target.".into());

        let defaults_section = section_block(
            "Build & upload defaults",
            Some("Saved on this device and synced with the active project’s deployment controls."),
            vec![
                setting_row(
                    "Default Brain slot",
                    "Target V5 Brain program slot (1–8) used by Build, Upload, and Run.",
                    hi == Some("firmware-slot"),
                    stepper_control(
                        "fw-slot",
                        format!("Slot {slot}"),
                        slot > 1,
                        slot < 8,
                        self.model.prefs.default_slot.is_some(),
                        p,
                        cx,
                        |hub| {
                            let next = hub.model.deployment.slot.saturating_sub(1).clamp(1, 8);
                            hub.model.deployment.slot = next;
                            hub.model.prefs.default_slot = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            let next = (hub.model.deployment.slot + 1).clamp(1, 8);
                            hub.model.deployment.slot = next;
                            hub.model.prefs.default_slot = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            hub.model.prefs.default_slot = None;
                            hub.model.deployment.slot = hub
                                .model
                                .deployment
                                .firmware
                                .as_ref()
                                .map_or(1, |f| f.slot);
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Enable diagnostic logging",
                    if logging_supported {
                        "Compile firmware with the `logging` feature for USB diagnostics and SD card `.log` recording."
                    } else {
                        "The active project does not declare a `logging` Cargo feature."
                    },
                    hi == Some("firmware-logging"),
                    toggle_switch(
                        "fw-logging",
                        logging && logging_supported,
                        logging_supported && !self.model.deployment.busy(),
                        p,
                        cx,
                        |hub, _, _| {
                            let next = !hub.model.deployment.logging;
                            hub.model.deployment.logging = next;
                            hub.model.prefs.default_logging_build = Some(next);
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Refresh differential upload base",
                    "Upload the full cold image instead of an incremental patch on the next transfer.",
                    hi == Some("firmware-cold"),
                    toggle_switch(
                        "fw-cold",
                        cold,
                        !self.model.deployment.busy(),
                        p,
                        cx,
                        |hub, _, _| {
                            let next = !hub.model.deployment.cold;
                            hub.model.deployment.cold = next;
                            hub.model.prefs.default_cold_upload = Some(next);
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        let project_section = section_block(
            "Active target",
            None,
            vec![
                self.project_sdk(p, cx),
                setting_row(
                    "Project firmware",
                    firmware_info,
                    false,
                    outline_btn(
                        "fw-open-workspace",
                        Some("chip"),
                        "Open Firmware",
                        self.model.project.is_some(),
                        p,
                        cx,
                        |hub, w, cx| {
                            hub.model.page = Page::Deploy;
                            hub.close_settings(w, cx);
                        },
                    ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(defaults_section)
            .child(project_section)
    }

    pub(super) fn render_companion_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id;
        let has_project = self.model.project.is_some();
        let active_url = self.model.field.companion_url();
        let publisher_count = self.model.field.companion_publisher_count();

        let status_desc = if let Some(url) = &active_url {
            if publisher_count > 0 {
                format!("Listening on {url} · {publisher_count} active camera stream(s).")
            } else {
                format!("Listening on {url} · waiting for an iPhone companion connection.")
            }
        } else if has_project {
            "Stopped. Start the opt-in pinned HTTPS listener to pair Ozton on iOS over Wi-Fi, USB tether, or Tailscale.".to_owned()
        } else {
            "Open a robot project to record and pair iPhone companion sessions.".to_owned()
        };

        let section = section_block(
            "iPhone Companion",
            Some("Pinned HTTPS listener for private local Wi-Fi, USB tether, and Tailscale connections."),
            vec![
                setting_row(
                    "Private companion listener",
                    status_desc,
                    hi == Some("companion-listener"),
                    outline_btn(
                        "comp-configure",
                        Some("phone"),
                        if active_url.is_some() {
                            "Manage pairing…"
                        } else {
                            "Configure listener…"
                        },
                        has_project,
                        p,
                        cx,
                        |hub, w, cx| {
                            hub.close_settings(w, cx);
                            hub.menu = Some(Menu::Phone);
                        },
                    ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        div().flex().flex_col().w_full().gap_7().child(section)
    }

    pub(super) fn render_agent_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id;
        let ipc_running = self.model.ipc.is_some();

        let mcp_section = section_block(
            "Model Context Protocol (MCP)",
            Some("Connect coding agents to the same project, log analysis, and simulation engine used by Ozton Hub."),
            vec![
                setting_row(
                    "Local MCP stdio server",
                    "Configure your agent client with `ozton-cli` and argument `[\"mcp\"]`.",
                    hi == Some("agent-mcp"),
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(
                            div()
                                .px_2p5()
                                .py_1()
                                .rounded_md()
                                .bg(p.bg)
                                .border_1()
                                .border_color(p.border)
                                .font_family(crate::theme::mono_font())
                                .text_size(ui_px(12.))
                                .text_color(p.text)
                                .child("ozton-cli mcp"),
                        )
                        .child(outline_btn(
                            "agent-copy-mcp",
                            Some("copy"),
                            "Copy",
                            true,
                            p,
                            cx,
                            |hub, _, _| {
                                crate::clipboard::set_text("ozton-cli mcp");
                                hub.model.succeed("MCP command copied");
                            },
                        )),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "CLI capabilities probe",
                    "Inspect all supported JSON analysis and simulation subcommands.",
                    false,
                    outline_btn(
                        "agent-copy-caps",
                        Some("copy"),
                        "Copy command",
                        true,
                        p,
                        cx,
                        |hub, _, _| {
                            crate::clipboard::set_text("ozton-cli capabilities");
                            hub.model.succeed("Capabilities command copied");
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Workspace IPC bridge",
                    if ipc_running {
                        "Active — `workspace_state` exposes the open Hub project and active recording to local CLI/MCP calls."
                    } else {
                        "Inactive — could not bind the local Hub workspace IPC socket."
                    },
                    hi == Some("agent-ipc"),
                    div()
                        .flex()
                        .items_center()
                        .gap_1p5()
                        .px_2p5()
                        .py_1()
                        .rounded_full()
                        .bg(p.bg)
                        .border_1()
                        .border_color(p.border)
                        .child(
                            div()
                                .size(ui_px(7.))
                                .rounded_full()
                                .bg(if ipc_running { p.green } else { p.red }),
                        )
                        .child(
                            div()
                                .text_size(ui_px(11.5))
                                .font_weight(FontWeight::MEDIUM)
                                .text_color(p.text)
                                .child(if ipc_running { "Running" } else { "Unavailable" }),
                        ),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        div().flex().flex_col().w_full().gap_7().child(mcp_section)
    }

    pub(super) fn render_storage_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id;
        let prefs_file = prefs_path();
        let themes_dir = ThemeCatalog::user_dir();
        let journal_file = crate::desktop_journal::path().map(std::path::Path::to_path_buf);
        let project_root = self.model.root().map(std::path::Path::to_path_buf);

        let path_row = |id_base: &'static str,
                        title: &'static str,
                        path: std::path::PathBuf,
                        open_dir: std::path::PathBuf,
                        highlighted: bool| {
            let display = path.display().to_string();
            let copy_text = display.clone();
            setting_row(
                title,
                display,
                highlighted,
                div()
                    .flex()
                    .items_center()
                    .gap_1p5()
                    .child(outline_btn(
                        (id_base, 0usize),
                        Some("copy"),
                        "Copy",
                        true,
                        p,
                        cx,
                        move |hub, _, _| {
                            crate::clipboard::set_text(&copy_text);
                            hub.model.succeed("Path copied");
                        },
                    ))
                    .child(outline_btn(
                        (id_base, 1usize),
                        Some("folder"),
                        "Open",
                        true,
                        p,
                        cx,
                        move |hub, _, _| {
                            if let Err(err) = std::fs::create_dir_all(&open_dir) {
                                hub.model.fail(err);
                            } else {
                                crate::clipboard::open_folder(&open_dir);
                            }
                        },
                    )),
                p,
            )
            .into_any_element()
        };

        let prefs_dir = prefs_file
            .parent()
            .unwrap_or(prefs_file.as_path())
            .to_path_buf();
        let mut rows = vec![
            path_row(
                "path-prefs",
                "Preferences file",
                prefs_file,
                prefs_dir,
                hi == Some("storage-prefs"),
            ),
            path_row(
                "path-themes",
                "User themes folder",
                themes_dir.clone(),
                themes_dir,
                hi == Some("storage-themes"),
            ),
        ];

        if let Some(jpath) = journal_file {
            let jdir = jpath.parent().unwrap_or(jpath.as_path()).to_path_buf();
            rows.push(path_row(
                "path-journal",
                "Diagnostics journal",
                jpath,
                jdir,
                hi == Some("storage-journal"),
            ));
        }

        if let Some(root) = project_root {
            let runs = root.join("runs");
            rows.push(path_row(
                "path-project",
                "Active project folder",
                root.clone(),
                root,
                false,
            ));
            rows.push(path_row(
                "path-runs",
                "Project recordings folder",
                runs.clone(),
                runs,
                false,
            ));
        }

        let section = section_block(
            "Local files & directories",
            Some("Configuration, custom TOML themes, and diagnostic logs stored on this machine."),
            rows,
            p,
        );

        div().flex().flex_col().w_full().gap_7().child(section)
    }

    pub(super) fn render_diagnostics_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id;
        let last_error = self.model.feedback.last_error().map(str::to_owned);
        let (_, lines) = crate::desktop_journal::snapshot();
        let tail_start = lines.len().saturating_sub(40);
        let recent_lines: Vec<String> = lines[tail_start..].to_vec();
        let copy_dump = recent_lines.join("\n");
        let journal_label = crate::desktop_journal::path()
            .map(|p| p.display().to_string())
            .unwrap_or_else(|| "Journal path unavailable".into());

        let mut rows = vec![setting_row(
            "Hub diagnostic journal",
            journal_label,
            hi == Some("diagnostics-journal"),
            div().flex().items_center().gap_1p5().child(outline_btn(
                "diag-copy-logs",
                Some("copy"),
                "Copy recent logs",
                !recent_lines.is_empty(),
                p,
                cx,
                move |hub, _, _| {
                    crate::clipboard::set_text(&copy_dump);
                    hub.model.succeed("Recent diagnostic logs copied");
                },
            )),
            p,
        )
        .into_any_element()];

        if let Some(err) = last_error {
            let err_copy = err.clone();
            rows.push(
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
                                crate::clipboard::set_text(&err_copy);
                                hub.model.succeed("Error copied");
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

        let summary = section_block("Diagnostics", None, rows, p);

        let console_card = div()
            .flex()
            .flex_col()
            .gap_2p5()
            .child(
                div()
                    .px_3()
                    .text_size(ui_px(15.))
                    .font_weight(FontWeight::SEMIBOLD)
                    .text_color(p.text)
                    .child("Recent journal events"),
            )
            .child(
                div()
                    .id("diag-log-scroll")
                    .w_full()
                    .max_h(ui_px(340.))
                    .overflow_y_scroll()
                    .rounded_xl()
                    .border_1()
                    .border_color(p.border)
                    .bg(p.panel)
                    .p_3()
                    .flex()
                    .flex_col()
                    .gap_0p5()
                    .font_family(crate::theme::mono_font())
                    .text_size(ui_px(11.5))
                    .when(recent_lines.is_empty(), |el| {
                        el.child(
                            div()
                                .text_color(p.dim)
                                .child("No journal events recorded yet."),
                        )
                    })
                    .children(recent_lines.into_iter().map(|line| {
                        let color = if line.contains(" ERROR ") {
                            p.danger
                        } else if line.contains(" WARN ") {
                            p.yellow
                        } else {
                            p.muted
                        };
                        div().text_color(color).child(line)
                    })),
            );

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(summary)
            .child(console_card)
    }

    pub(super) fn render_about_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id == Some("about-version");
        let version = env!("CARGO_PKG_VERSION");
        let platform = format!("{} · {}", std::env::consts::OS, std::env::consts::ARCH);

        let header = div()
            .flex()
            .items_center()
            .gap_4()
            .p_4()
            .rounded_xl()
            .border_1()
            .border_color(p.border)
            .bg(p.panel)
            .child(brand(p.is_light, 28.))
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_0p5()
                    .child(
                        div()
                            .text_size(ui_px(14.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.text)
                            .child("Ozton Hub"),
                    )
                    .child(
                        div()
                            .text_size(ui_px(12.))
                            .text_color(p.dim)
                            .child("Native robotics engineering workspace for VEX V5 · Garces Memorial · 28002A"),
                    ),
            );

        let details = section_block(
            "Environment",
            None,
            vec![
                setting_row(
                    "Version",
                    format!("Ozton Hub {version}"),
                    hi,
                    outline_btn(
                        "hub-releases",
                        None,
                        "View releases",
                        true,
                        p,
                        cx,
                        |_, _, cx| {
                            cx.open_url("https://github.com/gmhs-robotics/ozton/releases");
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Project toolchain",
                    "Rust and Cargo are required to build and simulate.",
                    false,
                    outline_btn(
                        "hub-rustup",
                        None,
                        "Install Rust…",
                        true,
                        p,
                        cx,
                        |_, _, cx| {
                            cx.open_url("https://rustup.rs/");
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Platform",
                    "Host operating system and CPU architecture.",
                    false,
                    div()
                        .font_family(crate::theme::mono_font())
                        .text_size(ui_px(12.))
                        .text_color(p.text)
                        .child(platform),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "UI & 3D Renderer",
                    "Native GPU desktop shell and shared wgpu scene pipeline.",
                    false,
                    div()
                        .font_family(crate::theme::mono_font())
                        .text_size(ui_px(12.))
                        .text_color(p.text)
                        .child("GPUI 0.3 + wgpu 31"),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "License",
                    "Dual-licensed open source software.",
                    false,
                    div()
                        .font_family(crate::theme::mono_font())
                        .text_size(ui_px(12.))
                        .text_color(p.text)
                        .child("MIT OR Apache-2.0"),
                    p,
                )
                .into_any_element(),
            ],
            p,
        );

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(header)
            .child(details)
    }
}
