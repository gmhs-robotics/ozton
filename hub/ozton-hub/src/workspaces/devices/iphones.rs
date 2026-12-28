//! iPhone Sync companion listener controls, interface picker, and pairing QR card.
use gpui::{prelude::*, *};

use super::status_pill;
use crate::{
    companion::MAX_CAMERAS,
    shell::{
        commands::{Command, DeviceCommand, PairingValue},
        Hub,
    },
    theme::{mono_font, ui_px, Palette},
    ui::{icons::icon, toggle_switch, Button, SectionBlock},
};

impl Hub {
    pub(super) fn devices_iphones_section(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let mut rows: Vec<AnyElement> = Vec::new();

        if self.model.field.listener().is_some() {
            rows.push(self.iphone_listener_running_row(p, cx).into_any_element());
            if self.model.field.devices.show_qr {
                if let Some(qr_row) = self.iphone_qr_row(p, cx) {
                    rows.push(qr_row.into_any_element());
                }
            }
        } else {
            rows.push(
                self.iphone_listener_stopped_row(p, window, cx)
                    .into_any_element(),
            );
        }

        let err = self.model.field.listener_error().to_owned();
        if !err.is_empty() {
            rows.push(
                div()
                    .px_4()
                    .py_2()
                    .text_size(ui_px(12.))
                    .text_color(p.red)
                    .child(err)
                    .into_any_element(),
            );
        }

        rows.push(self.iphone_publishers_row(p, cx).into_any_element());
        rows.push(self.iphone_combined_array_row(p, cx).into_any_element());

        SectionBlock::new("Ozton on iPhone", p)
            .description(format!(
                "Watch sessions and batches, print tags or sync up to {MAX_CAMERAS} cameras. Hub remembers the network across launches."
            ))
            .rows(rows)
            .into_div()
    }

    fn iphone_listener_running_row(&self, p: Palette, cx: &Context<Self>) -> Div {
        let Some(listener) = self.model.field.listener() else {
            return div();
        };
        let url = listener.url();
        let fingerprint = listener.certificate_fingerprint.clone();
        let is_loopback = listener.address.ip().is_loopback();
        let polled = listener.has_recent_status_poll();
        let show_qr = self.model.field.devices.show_qr;

        let mut copy_group = div()
            .flex()
            .items_center()
            .gap_1()
            .child(
                Button::Quiet
                    .component_sized("devices-copy-url", crate::ui::ButtonSize::Sm, true, p)
                    .child(icon("copy", p.muted))
                    .child("URL")
                    .on_click(cx.listener({
                        move |hub, _, window, cx| {
                            hub.dispatch(
                                Command::Device(DeviceCommand::CopyPairingValue(PairingValue::Url)),
                                window,
                                cx,
                            );
                        }
                    })),
            )
            .child(
                Button::Quiet
                    .component_sized("devices-copy-token", crate::ui::ButtonSize::Sm, true, p)
                    .child(icon("copy", p.muted))
                    .child("Token")
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        hub.dispatch(
                            Command::Device(DeviceCommand::CopyPairingValue(PairingValue::Token)),
                            window,
                            cx,
                        );
                    })),
            );
        if fingerprint.is_some() {
            copy_group = copy_group.child(
                Button::Quiet
                    .component_sized("devices-copy-fp", crate::ui::ButtonSize::Sm, true, p)
                    .child(icon("copy", p.muted))
                    .child("Fingerprint")
                    .on_click(cx.listener(move |hub, _, window, cx| {
                        hub.dispatch(
                            Command::Device(DeviceCommand::CopyPairingValue(
                                PairingValue::Fingerprint,
                            )),
                            window,
                            cx,
                        );
                    })),
            );
        }

        div()
            .flex()
            .flex_col()
            .gap_3()
            .px_4()
            .py_3p5()
            .child(
                div()
                    .flex()
                    .flex_wrap()
                    .items_center()
                    .justify_between()
                    .gap_3()
                    .child(
                        div()
                            .flex()
                            .flex_wrap()
                            .items_center()
                            .gap_2()
                            .child(icon("radio", p.green))
                            .child(status_pill(
                                if polled {
                                    "Listening · Companion synced"
                                } else {
                                    "Listening · Waiting for iPhone"
                                },
                                p.green,
                                p,
                            ))
                            .child(
                                div()
                                    .px_2()
                                    .py_0p5()
                                    .rounded_md()
                                    .bg(p.bg)
                                    .border_1()
                                    .border_color(p.border)
                                    .font_family(mono_font())
                                    .text_size(ui_px(12.))
                                    .text_color(p.text)
                                    .child(url),
                            ),
                    )
                    .child(
                        Button::Destructive
                            .component("devices-stop-listener", true, p)
                            .child(icon("stop", p.on_danger))
                            .child("Stop and forget")
                            .on_click(cx.listener(|hub, _, window, cx| {
                                hub.dispatch(
                                    Command::Device(DeviceCommand::StopListener),
                                    window,
                                    cx,
                                );
                            })),
                    ),
            )
            .child(
                div()
                    .flex()
                    .flex_wrap()
                    .items_center()
                    .justify_between()
                    .gap_3()
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .child(toggle_switch(
                                "devices-toggle-qr",
                                show_qr,
                                !is_loopback,
                                cx,
                                |hub, window, cx| {
                                    hub.dispatch(
                                        Command::Device(DeviceCommand::TogglePairingCode),
                                        window,
                                        cx,
                                    );
                                },
                            ))
                            .child(
                                div()
                                    .text_size(ui_px(12.5))
                                    .text_color(if is_loopback { p.dim } else { p.text })
                                    .child(if is_loopback {
                                        "Pairing QR unavailable on loopback"
                                    } else {
                                        "Show pairing QR"
                                    }),
                            ),
                    )
                    .child(copy_group),
            )
    }
}
