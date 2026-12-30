use gpui::{prelude::*, *};

use super::category::DeviceCategory;
use crate::{
    shell::Hub,
    theme::{ui_px, Palette},
    ui::{icons::icon, interactive, Button},
    workspaces::field::Source,
};

impl Hub {
    pub(crate) fn iphone_devices_open(&self) -> bool {
        self.model.page == crate::shell::Page::Devices
            && self.model.field.devices.category == DeviceCategory::Tracking
    }

    pub(crate) fn show_iphone_devices(&mut self) {
        self.model.field.devices.category = DeviceCategory::Tracking;
        self.model.page = crate::shell::Page::Devices;
    }

    pub(crate) fn show_inputs(&mut self) {
        self.model.field.devices.category = DeviceCategory::Inputs;
        self.model.page = crate::shell::Page::Devices;
    }

    pub(crate) fn show_brain_devices(&mut self) {
        self.model.field.devices.category = DeviceCategory::Connections;
        self.model.page = crate::shell::Page::Devices;
    }

    pub(crate) fn devices_view(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let selected = self.model.field.devices.category;
        let client_width = f32::from(window.viewport_size().width) / self.model.prefs.ui_scale();
        let navigator_width = if crate::theme::responsive_layout(client_width).workspace_tabs {
            self.panels.nav
        } else {
            0.
        };
        let wide = client_width - navigator_width >= 780.;
        let refreshing = self.model.v5.refreshing();
        let header = div()
            .flex()
            .items_start()
            .justify_between()
            .flex_wrap()
            .gap_4()
            .child(
                div().flex().flex_col().gap_1().min_w_0().child(
                    div()
                        .text_size(ui_px(22.))
                        .font_weight(FontWeight::SEMIBOLD)
                        .text_color(p.text)
                        .child("Devices"),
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

        let categories = div()
            .flex()
            .flex_none()
            .gap_1()
            .when_else(wide, |el| el.flex_col().w(ui_px(208.)), |el| el.flex_wrap())
            .children(DeviceCategory::ALL.iter().copied().map(|category| {
                let (label, glyph) = category.presentation();
                let (status, status_color) = category.status(self, p);
                let active = category == selected;
                div()
                    .id(("device-category", category as usize))
                    .map(|el| interactive(el, p))
                    .role(Role::Button)
                    .aria_selected(active)
                    .flex()
                    .items_center()
                    .gap_3()
                    .rounded_md()
                    .border_l(px(3.))
                    .border_color(if active { p.accent } else { rgba(0x00000000) })
                    .px_3()
                    .py_2()
                    .when(active, |el| el.bg(p.raised))
                    .hover(move |el| el.bg(p.raised))
                    .child(icon(glyph, if active { p.accent } else { p.dim }))
                    .child(
                        div()
                            .min_w_0()
                            .flex()
                            .flex_col()
                            .gap_0p5()
                            .child(div().text_size(ui_px(13.)).text_color(p.text).child(label))
                            .child(
                                div()
                                    .truncate()
                                    .text_size(ui_px(11.5))
                                    .text_color(status_color)
                                    .child(status),
                            ),
                    )
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        hub.model.field.devices.category = category;
                        cx.notify();
                    }))
            }));

        div()
            .w_full()
            .max_w(ui_px(1180.))
            .mx_auto()
            .pb_8()
            .flex()
            .flex_col()
            .gap_4()
            .child(header)
            .child(
                div()
                    .flex()
                    .items_start()
                    .when(!wide, |el| el.flex_col())
                    .gap_4()
                    .child(categories)
                    .child(
                        div()
                            .min_w_0()
                            .when_else(wide, |el| el.flex_1(), |el| el.w_full())
                            .child(selected.render_detail(self, p, window, cx)),
                    ),
            )
    }
}
