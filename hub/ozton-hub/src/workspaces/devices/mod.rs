//! Unified Devices workspace for V5 Brains, controllers/HID gamepads, and multi-iPhone sync.
mod array;
mod controllers;
mod iphones;
mod v5;

use std::{path::PathBuf, sync::mpsc};

use gpui::{prelude::*, *};
use gpui_component::input::InputState;
use ozton_v5::ControllerLink;

use crate::{
    companion,
    shell::Hub,
    theme::{mono_font, ui_px, Palette},
    ui::{icons::icon, Button, Card},
    workspaces::field::Source,
};

#[derive(Default)]
pub(crate) enum CombinedCapture {
    #[default]
    Idle,
    Recording {
        publishers: Vec<String>,
    },
    Fusing(mpsc::Receiver<Result<PathBuf, crate::HubError>>),
}

#[derive(Default)]
pub(crate) struct DevicesState {
    pub(crate) selected_cameras: Vec<String>,
    pub(crate) combined_capture: CombinedCapture,
    pub(crate) show_qr: bool,
    pub(crate) address_input: Option<Entity<InputState>>,
    pub(crate) last_fused_recording: Option<PathBuf>,
    pub(crate) last_fusion_error: Option<String>,
}

impl DevicesState {
    pub(crate) fn is_selected(&self, publisher: &str) -> bool {
        self.selected_cameras.iter().any(|id| id == publisher)
    }

    pub(crate) fn toggle_camera(&mut self, publisher: &str) {
        if let Some(idx) = self.selected_cameras.iter().position(|id| id == publisher) {
            self.selected_cameras.remove(idx);
        } else if self.selected_cameras.len() < companion::MAX_CAMERAS {
            self.selected_cameras.push(publisher.to_owned());
        }
    }

    pub(crate) fn is_recording(&self) -> bool {
        matches!(self.combined_capture, CombinedCapture::Recording { .. })
    }

    pub(crate) fn is_fusing(&self) -> bool {
        matches!(self.combined_capture, CombinedCapture::Fusing(_))
    }

    pub(crate) fn begin_combined_recording(&mut self, publishers: Vec<String>) {
        self.last_fusion_error = None;
        self.combined_capture = CombinedCapture::Recording { publishers };
    }

    pub(crate) fn take_recording_publishers(&mut self) -> Option<Vec<String>> {
        match std::mem::take(&mut self.combined_capture) {
            CombinedCapture::Recording { publishers } => Some(publishers),
            other => {
                self.combined_capture = other;
                None
            }
        }
    }

    pub(crate) fn begin_fusing(
        &mut self,
        receiver: mpsc::Receiver<Result<PathBuf, crate::HubError>>,
    ) {
        self.combined_capture = CombinedCapture::Fusing(receiver);
    }

    pub(crate) fn reset_capture(&mut self) {
        self.combined_capture = CombinedCapture::Idle;
    }

    pub(crate) fn poll_combined(&mut self) -> Option<Result<PathBuf, crate::HubError>> {
        let CombinedCapture::Fusing(rx) = &self.combined_capture else {
            return None;
        };
        let outcome = match rx.try_recv() {
            Ok(res) => res,
            Err(mpsc::TryRecvError::Empty) => return None,
            Err(mpsc::TryRecvError::Disconnected) => {
                Err("Multi-iPhone recording fusion stopped unexpectedly".into())
            }
        };
        self.combined_capture = CombinedCapture::Idle;
        match &outcome {
            Ok(path) => {
                self.last_fused_recording = Some(path.clone());
                self.last_fusion_error = None;
            }
            Err(err) => {
                self.last_fusion_error = Some(err.to_string());
            }
        }
        Some(outcome)
    }
}

pub(super) fn status_pill(label: impl Into<String>, color: Rgba, p: Palette) -> Div {
    div()
        .flex()
        .flex_none()
        .items_center()
        .gap_1p5()
        .px_2()
        .py_0p5()
        .rounded_full()
        .bg(p.bg)
        .border_1()
        .border_color(color.opacity(0.45))
        .text_size(ui_px(11.5))
        .font_weight(FontWeight::MEDIUM)
        .text_color(color)
        .child(div().size(ui_px(6.)).rounded_full().bg(color))
        .child(label.into())
}

pub(super) fn detail_row(label: &'static str, value: String, color: Rgba, p: Palette) -> Div {
    div()
        .flex()
        .items_center()
        .justify_between()
        .gap_4()
        .px_4()
        .py_2p5()
        .text_size(ui_px(12.5))
        .child(div().text_color(p.dim).child(label))
        .child(
            div()
                .font_family(mono_font())
                .text_color(color)
                .truncate()
                .child(value),
        )
}

impl Hub {
    pub(crate) fn devices_view(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        self.model.gamepads.poll();

        let v5 = &self.model.v5;
        let snap = v5.snapshot.as_ref();
        let brain_connected = v5.brain_device().is_some()
            || snap.is_some_and(|s| {
                matches!(s.link, ControllerLink::Tethered | ControllerLink::Wireless)
            });
        let brain_summary = if v5.paused_for_io {
            ("Serial busy".to_owned(), p.yellow)
        } else if brain_connected {
            let name = snap
                .and_then(|s| s.brain_name.as_deref())
                .filter(|n| !n.is_empty())
                .unwrap_or("Connected");
            (name.to_owned(), p.green)
        } else {
            ("Not connected".to_owned(), p.dim)
        };

        let hid_count = self.model.gamepads.count();
        let ctrl_connected = v5.controller_device().is_some()
            || snap.is_some_and(|s| s.radio_connected || s.controller_battery_pct.is_some());
        let ctrl_summary = if hid_count > 0 {
            (format!("{hid_count} HID gamepad(s)"), p.green)
        } else if ctrl_connected {
            ("V5 Controller linked".to_owned(), p.green)
        } else {
            ("No controller".to_owned(), p.dim)
        };

        let listener_running = self.model.field.listener().is_some();
        let phone_count = self.model.field.publishers().len();
        let phone_summary = if !listener_running {
            ("Listener stopped".to_owned(), p.dim)
        } else if phone_count == 0 {
            ("Listening · 0 iPhones".to_owned(), p.yellow)
        } else {
            (format!("{phone_count} iPhone(s) active"), p.green)
        };

        let summary_card =
            |glyph: &'static str, title: &'static str, (status, color): (String, Rgba)| {
                Card::new(p)
                    .padded()
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .justify_between()
                            .gap_2()
                            .child(
                                div()
                                    .flex()
                                    .items_center()
                                    .gap_2()
                                    .child(icon(glyph, color))
                                    .child(
                                        div()
                                            .text_size(ui_px(12.5))
                                            .font_weight(FontWeight::SEMIBOLD)
                                            .text_color(p.text)
                                            .child(title),
                                    ),
                            )
                            .child(status_pill(status, color, p)),
                    )
                    .into_div()
                    .flex_1()
                    .min_w(ui_px(220.))
            };

        let refreshing = self.model.v5.refreshing();
        let header = div()
            .flex()
            .items_start()
            .justify_between()
            .flex_wrap()
            .gap_4()
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_1()
                    .min_w_0()
                    .child(
                        div()
                            .text_size(ui_px(22.))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.text)
                            .child("Devices"),
                    )
                    .child(
                        div()
                            .text_size(ui_px(13.))
                            .text_color(p.dim)
                            .child("Manage V5 Brains, controllers, HID gamepads, and multi-iPhone sync arrays."),
                    ),
            )
            .child(
                Button::Secondary
                    .component("devices-refresh-all", !refreshing, p)
                    .child(icon("refresh", p.muted))
                    .child(if refreshing {
                        "Refreshing…"
                    } else {
                        "Refresh all"
                    })
                    .on_click(cx.listener(|hub, _, _, cx| {
                        for tab in &mut hub.model.field.tabs {
                            if let Source::Usb(live) = &mut tab.source {
                                live.invalidate_devices();
                            }
                        }
                        hub.model.gamepads.refresh();
                        hub.model.v5.trigger_refresh();
                        cx.notify();
                    })),
            );

        let v5_section = self.devices_v5_section(p, cx);
        let controllers_section = self.devices_controllers_section(p, cx);
        let iphones_section = self.devices_iphones_section(p, window, cx);

        div()
            .w_full()
            .max_w(ui_px(960.))
            .mx_auto()
            .pb_8()
            .flex()
            .flex_col()
            .gap_6()
            .child(header)
            .child(
                div()
                    .flex()
                    .flex_wrap()
                    .gap_3()
                    .child(summary_card("brain", "V5 Brain", brain_summary))
                    .child(summary_card("controller", "Controllers", ctrl_summary))
                    .child(summary_card("phone", "iPhone Sync", phone_summary)),
            )
            .child(v5_section)
            .child(controllers_section)
            .child(iphones_section)
    }
}
