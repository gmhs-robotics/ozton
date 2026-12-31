use gpui::{prelude::*, *};

use super::PairingPanel;
use crate::{
    shell::{
        commands::{Command, DeviceCommand, PairingValue},
        Hub,
    },
    theme::{ui_px, Palette},
    ui::{self, icons::icon, Button, ButtonSize},
};

impl Hub {
    pub(super) fn iphone_pairing(
        &self,
        panel: PairingPanel,
        p: Palette,
        cx: &Context<Self>,
    ) -> Div {
        let scan = panel == PairingPanel::Scan;
        let tabs = ui::segments(p).children(
            [
                ("QR code", scan, DeviceCommand::ShowPairingCode),
                ("Manual", !scan, DeviceCommand::ManualPairing),
            ]
            .into_iter()
            .map(|(name, active, command)| {
                ui::segment(name, active, true)
                    .px_3()
                    .child(name)
                    .on_click(cx.listener(move |hub, _, w, cx| {
                        hub.dispatch(Command::Device(command.clone()), w, cx);
                    }))
            }),
        );
        let mut body = div()
            .flex()
            .flex_col()
            .items_center()
            .gap_3()
            .px_4()
            .py_4()
            .child(
                div()
                    .flex()
                    .w_full()
                    .items_center()
                    .justify_between()
                    .child(tabs)
                    .child(
                        Button::Secondary
                            .component_sized("close-pairing", ButtonSize::Sm, true, p)
                            .label("Done")
                            .on_click(cx.listener(|hub, _, w, cx| {
                                hub.dispatch(
                                    Command::Device(DeviceCommand::HidePairingCode),
                                    w,
                                    cx,
                                );
                            })),
                    ),
            );
        if scan {
            if let Some(pair) = &self.model.field.pairing_code {
                body = body
                    .child(pairing_image(pair.code()))
                    .child("On iPhone, open Hub → Connect to Hub → Scan pairing QR.");
            }
        } else {
            let fingerprint = self
                .model
                .field
                .listener()
                .is_some_and(|l| l.certificate_fingerprint.is_some());
            body = body
                .child("In Ozton on iPhone, choose Manual pairing.")
                .child(
                    div().flex().flex_wrap().justify_center().gap_2().children(
                        [
                            ("Hub URL", PairingValue::Url),
                            ("Pairing token", PairingValue::Token),
                            ("Fingerprint", PairingValue::Fingerprint),
                        ]
                        .into_iter()
                        .filter(|(_, v)| fingerprint || !matches!(v, PairingValue::Fingerprint))
                        .map(|(name, value)| {
                            Button::Secondary
                                .component(name, true, p)
                                .accessibility_label(format!("Copy {name}"))
                                .child(icon("copy", p.muted))
                                .child(name)
                                .on_click(cx.listener(move |hub, _, w, cx| {
                                    hub.dispatch(
                                        Command::Device(DeviceCommand::CopyPairingValue(value)),
                                        w,
                                        cx,
                                    );
                                }))
                        }),
                    ),
                );
        }
        body.child(
            div()
                .text_size(ui_px(12.))
                .text_color(p.muted)
                .child("Use a new code for each phone. Unused codes expire after five minutes."),
        )
    }
}

fn pairing_image(code: &qrcode::QrCode) -> impl IntoElement {
    let modules = code.width() + 8;
    let colors = code.to_colors();
    canvas(
        |_, _, _| (),
        move |bounds, _, window, _| {
            let step = (f32::from(bounds.size.width) / modules as f32)
                .floor()
                .max(1.);
            let padding = ((f32::from(bounds.size.width) - modules as f32 * step) / 2.).floor();
            let origin = bounds.origin + point(px(padding), px(padding));
            window.paint_quad(fill(bounds, rgb(0xffffff)));
            for (i, c) in colors.iter().enumerate() {
                if *c == qrcode::Color::Dark {
                    let origin = origin
                        + point(
                            px(((i % (modules - 8)) + 4) as f32 * step),
                            px(((i / (modules - 8)) + 4) as f32 * step),
                        );
                    window.paint_quad(fill(Bounds::new(origin, size(px(step), px(step))), rgb(0)));
                }
            }
        },
    )
    .size(px(280.))
}
