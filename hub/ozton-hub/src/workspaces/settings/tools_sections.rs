//! Firmware & Deploy, Companion & Phone, Agent & MCP, and About settings panels.
use gpui::{prelude::*, *};

use super::primitives::{outline_btn, section_block, setting_row, stepper_control, toggle_switch};
use crate::{
    shell::{Hub, Menu, Page},
    theme::{ui_px, Palette},
    ui::icons::brand,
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
            .is_none_or(|f| f.logging_available);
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
