//! Single entry point for companion pairing, camera streams and combined recording.
use gpui::{prelude::*, *};

use super::{status_pill, PairingPanel};
use crate::{
    shell::{
        commands::{Command, DeviceCommand},
        Hub,
    },
    theme::{mono_font, ui_px, Palette},
    ui::{Button, ButtonSize, SectionBlock},
};

impl Hub {
    pub(super) fn devices_iphones_section(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let mut rows = Vec::new();
        if self.model.field.listener().is_some() {
            rows.push(self.iphone_connection(p, cx).into_any_element());
        } else {
            rows.push(
                self.iphone_listener_stopped_row(p, window, cx)
                    .into_any_element(),
            );
        }
        let field = &self.model.field;
        let panel = field.devices.pairing;
        match panel {
            PairingPanel::Scan | PairingPanel::Manual => {
                rows.push(self.iphone_pairing(panel, p, cx).into_any_element());
            }
            PairingPanel::Forget => {
                rows.push(
                    div()
                        .px_4()
                        .py_3()
                        .flex()
                        .flex_wrap()
                        .items_center()
                        .gap_3()
                        .child(
                            div()
                                .flex_1()
                                .min_w(ui_px(180.))
                                .child("Stop streaming and revoke access for all paired iPhones?"),
                        )
                        .child(
                            Button::Secondary
                                .component("keep-phones", true, p)
                                .label("Cancel")
                                .on_click(cx.listener(|hub, _, w, cx| {
                                    hub.dispatch(
                                        Command::Device(DeviceCommand::HidePairingCode),
                                        w,
                                        cx,
                                    );
                                })),
                        )
                        .child(
                            Button::Destructive
                                .component("remove-phones", true, p)
                                .label("Stop and forget")
                                .on_click(cx.listener(|hub, _, w, cx| {
                                    hub.dispatch(
                                        Command::Device(DeviceCommand::StopListener),
                                        w,
                                        cx,
                                    );
                                })),
                        )
                        .into_any_element(),
                );
            }
            PairingPanel::Closed => {}
        }
        if !field.listener_error().is_empty() {
            rows.push(
                div()
                    .px_4()
                    .py_2()
                    .text_color(p.red)
                    .child(field.listener_error().to_owned())
                    .into_any_element(),
            );
        }
        let devices = &field.devices;
        let phones = field.paired_phones();
        if !field.publishers().is_empty() || !phones.is_empty() {
            rows.push(
                self.iphone_publishers_row(&phones, p, cx)
                    .into_any_element(),
            );
        }
        if field.publishers().len() > 1
            || devices.is_recording()
            || devices.is_fusing()
            || devices.last_fused_recording.is_some()
            || devices.last_fusion_error.is_some()
        {
            rows.push(self.iphone_combined_array_row(p, cx).into_any_element());
        }
        SectionBlock::new("iPhone", p).rows(rows).into_div()
    }

    fn iphone_connection(&self, p: Palette, cx: &Context<Self>) -> Div {
        let field = &self.model.field;
        let Some(listener) = field.listener() else {
            return div();
        };
        let local = listener.address.ip().is_loopback();
        let (status, color) = if local {
            ("Local only", p.dim)
        } else if listener.connected_phone_count() > 0
            || listener.has_recent_status_poll()
            || field.companion_publisher_count() > 0
        {
            ("Connected", p.green)
        } else {
            ("Waiting for iPhone", p.yellow)
        };
        let closed = field.devices.pairing == PairingPanel::Closed;
        div()
            .flex()
            .flex_wrap()
            .items_center()
            .justify_between()
            .gap_3()
            .px_4()
            .py_3()
            .child(
                div()
                    .flex()
                    .flex_col()
                    .items_start()
                    .gap_2()
                    .child(status_pill(status, color, p))
                    .child(
                        div()
                            .font_family(mono_font())
                            .text_color(p.muted)
                            .text_size(ui_px(12.))
                            .child(listener.url()),
                    ),
            )
            .when(closed, |el| {
                el.child(
                    div()
                        .flex()
                        .items_center()
                        .gap_2()
                        .child(
                            Button::Secondary
                                .component_sized("stop-listener", ButtonSize::Sm, true, p)
                                .label("Stop listener")
                                .on_click(cx.listener(|hub, _, window, cx| {
                                    hub.dispatch(
                                        Command::Device(DeviceCommand::PauseListener),
                                        window,
                                        cx,
                                    );
                                })),
                        )
                        .child(
                            Button::Quiet
                                .component_sized("forget-phones", ButtonSize::Sm, true, p)
                                .label("Stop and forget…")
                                .on_click(cx.listener(|hub, _, w, cx| {
                                    hub.dispatch(
                                        Command::Device(DeviceCommand::ConfirmForget),
                                        w,
                                        cx,
                                    );
                                })),
                        )
                        .when(!local, |row| {
                            row.child(
                                Button::Primary
                                    .component("pair-iphone", true, p)
                                    .label("Pair iPhone")
                                    .on_click(cx.listener(|hub, _, w, cx| {
                                        hub.dispatch(
                                            Command::Device(DeviceCommand::ShowPairingCode),
                                            w,
                                            cx,
                                        );
                                    })),
                            )
                        }),
                )
            })
    }
}
