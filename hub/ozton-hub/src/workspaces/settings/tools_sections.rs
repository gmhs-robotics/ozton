//! Firmware & Deploy and Companion & Phone settings panels.
use gpui::{prelude::*, *};

use super::primitives::{outline_btn, section_block, setting_row, stepper_control, toggle_switch};
use crate::{
    shell::{Hub, Menu, Page},
    theme::Palette,
};

impl Hub {
    pub(super) fn render_firmware_settings(&self, p: Palette, cx: &Context<Self>) -> Div {
        let hi = self.settings.highlighted_id;
        let slot = self.model.prefs.default_slot();
        let logging = self.model.prefs.default_logging_build();
        let cold = self.model.prefs.default_cold_upload();

        let defaults_section = section_block(
            "Build & upload defaults",
            Some("Used when a project opens without its own build or deployment choices."),
            vec![
                setting_row(
                    "Default Brain slot",
                    "Target V5 Brain program slot (1–8) used for transfers and program controls.",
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
                            let next = hub.model.prefs.default_slot().saturating_sub(1).clamp(1, 8);
                            hub.model.prefs.default_slot = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            let next = (hub.model.prefs.default_slot() + 1).clamp(1, 8);
                            hub.model.prefs.default_slot = Some(next);
                            hub.model.persist_preferences();
                        },
                        |hub| {
                            hub.model.prefs.default_slot = None;
                            hub.model.persist_preferences();
                        },
                    ),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Enable diagnostic logging",
                    "Prefer the logging build when the project declares the logging feature.",
                    hi == Some("firmware-logging"),
                    toggle_switch("fw-logging", logging, true, cx, |hub, _, _| {
                        hub.model.prefs.default_logging_build = Some(!hub.model.prefs.default_logging_build());
                        hub.model.persist_preferences();
                    }),
                    p,
                )
                .into_any_element(),
                setting_row(
                    "Refresh differential upload base",
                    "Use a full image for every differential upload in projects that inherit this default.",
                    hi == Some("firmware-cold"),
                    toggle_switch(
                        "fw-cold",
                        cold,
                        true, cx,
                        |hub, _, _| {
                            let next = !hub.model.prefs.default_cold_upload();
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
            vec![setting_row(
                "Project firmware",
                "Edit the active project’s build settings, stage artifacts, and deploy.",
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
            .into_any_element()],
            p,
        );

        div()
            .flex()
            .flex_col()
            .w_full()
            .gap_7()
            .child(defaults_section)
            .child(project_section)
            .child(self.toolchain_row(p, cx))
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
}
