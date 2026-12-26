//! iPhone Sync companion listener controls, interface picker, and pairing QR card.
use std::net::{Ipv4Addr, SocketAddr};

use gpui::{prelude::*, *};
use gpui_component::input::{Input, InputState};

use super::status_pill;
use crate::{
    clipboard,
    companion::MAX_CAMERAS,
    shell::Hub,
    theme::{mono_font, ui_px, Palette},
    ui::{icons::icon, toggle_switch, Button, ButtonGroup, ButtonSize, SectionBlock},
};

const DEFAULT_COMPANION_PORT: u16 = 8710;

impl Hub {
    pub(super) fn devices_iphones_section(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let mut rows: Vec<AnyElement> = Vec::new();

        // Official Multi-iPhone Support Notice
        rows.push(
            div()
                .flex()
                .items_start()
                .gap_3()
                .px_4()
                .py_3()
                .bg(p.bg)
                .child(icon("layers", p.accent))
                .child(
                    div()
                        .flex_1()
                        .flex()
                        .flex_col()
                        .gap_1()
                        .child(
                            div()
                                .text_size(ui_px(13.))
                                .font_weight(FontWeight::SEMIBOLD)
                                .text_color(p.text)
                                .child(format!(
                                    "Official Multi-iPhone Sync & Pose Fusion (up to {MAX_CAMERAS} iPhones)"
                                )),
                        )
                        .child(
                            div()
                                .text_size(ui_px(12.))
                                .text_color(p.muted)
                                .child("Pair multiple iPhones simultaneously to this single pinned HTTPS listener and combine them into one fused field pose stream. Multi-camera fusion eliminates single-camera occlusions and improves AprilTag pose accuracy via inverse-variance weighting."),
                        ),
                )
                .into_any_element(),
        );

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

        SectionBlock::new("iPhone Sync & Camera Array", p)
            .description("Private pinned HTTPS companion listener for single or multi-iPhone field tracking and synchronized recording fusion.")
            .rows(rows)
            .into_div()
    }

    fn ensure_address_input(
        &mut self,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Entity<InputState> {
        let current = self.model.field.listen_address().to_owned();
        let input = self
            .model
            .field
            .devices
            .address_input
            .get_or_insert_with(|| {
                let entity = cx.new(|cx| {
                    InputState::new(window, cx)
                        .default_value(current.clone())
                        .placeholder("e.g. 192.168.1.20:8710")
                });
                cx.observe(&entity, |_, _, cx| cx.notify()).detach();
                entity
            })
            .clone();

        let edited = input.read(cx).value().to_string();
        if edited != current {
            self.model.field.set_listen_address(edited);
        }
        input
    }

    fn iphone_listener_stopped_row(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let address_input = self.ensure_address_input(window, cx);
        let address_val = self.model.field.listen_address().trim().to_owned();
        let has_project = self.model.field.companion_project().is_some();
        let port = address_val
            .parse::<SocketAddr>()
            .map_or(DEFAULT_COMPANION_PORT, |addr| addr.port());

        let mut iface_chips = div().flex().flex_wrap().items_center().gap_1p5();
        for (idx, (label, ip)) in available_interfaces().into_iter().enumerate() {
            let target = SocketAddr::from((ip, port)).to_string();
            let selected = address_val == target;
            let input_ref = address_input.clone();
            iface_chips = iface_chips.child(
                Button::builder(
                    if selected {
                        Button::Selected
                    } else {
                        Button::Secondary
                    },
                    ("devices-iface", idx),
                    p,
                )
                .size(ButtonSize::Sm)
                .label(format!("{label} · {ip}"))
                .into_div()
                .on_click(cx.listener(move |hub, _, w, cx| {
                    hub.model.field.set_listen_address(target.clone());
                    input_ref.update(cx, |state, cx| {
                        state.set_value(target.clone(), w, cx);
                    });
                    cx.notify();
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
                    .items_center()
                    .justify_between()
                    .gap_2()
                    .child(
                        div()
                            .flex()
                            .items_center()
                            .gap_2()
                            .child(icon("phone", p.dim))
                            .child(status_pill("Listener stopped", p.dim, p)),
                    )
                    .when(!has_project, |el| {
                        el.child(
                            div()
                                .text_size(ui_px(11.5))
                                .text_color(p.yellow)
                                .child("Open a project to record & fuse .log runs"),
                        )
                    }),
            )
            .child(
                div()
                    .flex()
                    .flex_col()
                    .gap_1p5()
                    .child(
                        div()
                            .text_size(ui_px(11.5))
                            .font_weight(FontWeight::SEMIBOLD)
                            .text_color(p.dim)
                            .child("NETWORK INTERFACE"),
                    )
                    .child(iface_chips),
            )
            .child(
                div()
                    .flex()
                    .flex_wrap()
                    .items_center()
                    .gap_2()
                    .child(
                        div()
                            .flex_1()
                            .min_w(ui_px(220.))
                            .font_family(mono_font())
                            .child(Input::new(&address_input).h(ui_px(32.))),
                    )
                    .child(
                        Button::Primary
                            .render("devices-start-listener", !address_val.is_empty(), p)
                            .child(icon("radio", p.on_action))
                            .child("Start Private Listener")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                match hub.model.field.start_companion_listener() {
                                    Ok(msg) => hub.model.succeed(msg),
                                    Err(err) => hub.model.fail(err),
                                }
                                cx.notify();
                            })),
                    ),
            )
    }

    fn iphone_listener_running_row(&self, p: Palette, cx: &Context<Self>) -> Div {
        let Some(listener) = self.model.field.listener() else {
            return div();
        };
        let url = listener.url();
        let token = listener.token.clone();
        let fingerprint = listener.certificate_fingerprint.clone();
        let is_loopback = listener.address.ip().is_loopback();
        let polled = listener.has_recent_status_poll();
        let show_qr = self.model.field.devices.show_qr;

        let mut copy_group = ButtonGroup::new(p)
            .child(
                ButtonGroup::item(Button::Quiet, "devices-copy-url", true, p)
                    .child(icon("copy", p.muted))
                    .child("URL")
                    .on_click(cx.listener({
                        let url = url.clone();
                        move |hub, _, _, cx| {
                            if clipboard::set_text(&url) {
                                hub.model.succeed("Hub URL copied");
                            } else {
                                hub.model.fail("Clipboard unavailable");
                            }
                            cx.notify();
                        }
                    })),
            )
            .child(
                ButtonGroup::item(Button::Quiet, "devices-copy-token", true, p)
                    .child(icon("copy", p.muted))
                    .child("Token")
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        if clipboard::set_text(&token) {
                            hub.model.succeed("Pairing token copied");
                        } else {
                            hub.model.fail("Clipboard unavailable");
                        }
                        cx.notify();
                    })),
            );
        if let Some(fp) = fingerprint {
            copy_group = copy_group.child(
                ButtonGroup::item(Button::Quiet, "devices-copy-fp", true, p)
                    .child(icon("copy", p.muted))
                    .child("Fingerprint")
                    .on_click(cx.listener(move |hub, _, _, cx| {
                        if clipboard::set_text(&fp) {
                            hub.model.succeed("Certificate fingerprint copied");
                        } else {
                            hub.model.fail("Clipboard unavailable");
                        }
                        cx.notify();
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
                            .render("devices-stop-listener", true, p)
                            .child(icon("stop", p.on_danger))
                            .child("Stop Listener")
                            .on_click(cx.listener(|hub, _, _, cx| {
                                hub.model.field.stop_companion_listener();
                                hub.model.notify("Companion listener stopped");
                                cx.notify();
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
                                p,
                                cx,
                                |hub, _, _| {
                                    if hub.model.field.devices.show_qr {
                                        hub.model.field.devices.show_qr = false;
                                    } else {
                                        match hub.model.field.ensure_pairing_code() {
                                            Ok(()) => hub.model.field.devices.show_qr = true,
                                            Err(err) => hub.model.fail(err),
                                        }
                                    }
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

    fn iphone_qr_row(&self, p: Palette, cx: &Context<Self>) -> Option<Div> {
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
                                .child("Access remains valid until this listener stops."),
                        )
                        .child(
                            div().pt_1().child(
                                Button::Secondary
                                    .render("devices-hide-qr", true, p)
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

fn available_interfaces() -> Vec<(String, Ipv4Addr)> {
    let mut out = Vec::new();
    #[cfg(unix)]
    if let Ok(ifaces) = private_interfaces() {
        for (name, ip) in ifaces {
            let label = match name.as_str() {
                "oztoniphone" => "iPhone USB tether".to_owned(),
                _ => name,
            };
            out.push((label, ip));
        }
    }
    out.push(("Loopback".to_owned(), Ipv4Addr::LOCALHOST));
    out
}

#[cfg(unix)]
fn private_interfaces() -> nix::Result<Vec<(String, Ipv4Addr)>> {
    use nix::{ifaddrs::getifaddrs, net::if_::InterfaceFlags};

    let mut interfaces: Vec<_> = getifaddrs()?
        .filter_map(|interface| {
            if !interface.flags.contains(InterfaceFlags::IFF_UP)
                || interface.flags.contains(InterfaceFlags::IFF_LOOPBACK)
            {
                return None;
            }
            let ip = interface.address?.as_sockaddr_in()?.ip();
            ip.is_private().then_some((interface.interface_name, ip))
        })
        .collect();
    interfaces.sort_unstable_by(|a, b| (a.0 != "oztoniphone", a).cmp(&(b.0 != "oztoniphone", b)));
    interfaces.dedup();
    Ok(interfaces)
}
