use gpui::{prelude::*, *};

use crate::{
    shell::Hub,
    theme::{mono_font, ui_px, Palette},
    ui::Button,
};

impl Hub {
    pub(super) fn iphone_qr_row(&self, p: Palette, cx: &Context<Self>) -> Option<Div> {
        let code = self.model.field.pairing_code.as_ref()?.code();
        let listener = self.model.field.listener()?;
        let modules = code.width() + 8;
        let colors = code.to_colors();
        let qr = canvas(
            |_, _, _| (),
            move |bounds, _, window, _| {
                let step = (f32::from(bounds.size.width) / modules as f32)
                    .floor()
                    .max(1.);
                window.paint_quad(fill(bounds, rgb(0xffffff)));
                for (i, c) in colors.iter().enumerate() {
                    if *c == qrcode::Color::Dark {
                        let origin = bounds.origin
                            + point(
                                px(((i % (modules - 8)) + 4) as f32 * step),
                                px(((i / (modules - 8)) + 4) as f32 * step),
                            );
                        window.paint_quad(fill(
                            Bounds::new(origin, size(px(step), px(step))),
                            rgb(0),
                        ));
                    }
                }
            },
        )
        .size(px(210.))
        .rounded_md()
        .overflow_hidden();

        Some(
            div()
                .flex()
                .flex_wrap()
                .items_center()
                .gap_5()
                .px_4()
                .py_4()
                .bg(p.bg)
                .child(qr)
                .child(
                    div()
                        .flex_1()
                        .min_w(ui_px(220.))
                        .flex()
                        .flex_col()
                        .gap_2()
                        .child(
                            div()
                                .text_size(ui_px(14.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.text)
                                .child("Scan with one or more iPhones"),
                        )
                        .child(
                            div()
                                .text_size(ui_px(12.5))
                                .text_color(p.muted)
                                .child("In Ozton on each iPhone, open Hub → Scan pairing QR. Multiple iPhones can scan the same code simultaneously and stream into one combined pose array."),
                        )
                        .child(
                            div()
                                .font_family(mono_font())
                                .text_size(ui_px(12.))
                                .text_color(p.text)
                                .child(listener.url()),
                        )
                        .child(
                            div()
                                .text_size(ui_px(11.5))
                                .text_color(p.dim)
                                .child("Keep this code private. Stop and forget revokes access for all phones."),
                        )
                        .child(
                            div().pt_1().child(
                                Button::Secondary
                                    .component("devices-hide-qr", true, p)
                                    .child("Hide QR")
                                    .on_click(cx.listener(|hub, _, _, cx| {
                                        hub.model.field.devices.show_qr = false;
                                        cx.notify();
                                    })),
                            ),
                        ),
                ),
        )
    }
}
