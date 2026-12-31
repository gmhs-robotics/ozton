use std::net::SocketAddr;

use gpui::{prelude::*, *};
use gpui_component::{
    button::Button as MenuButton,
    input::{Input, InputState},
};

use super::status_pill;
use crate::{
    shell::{
        commands::{Command, DeviceCommand},
        context_menus::toggle_command,
        popup_menus::popup_button,
        Hub,
    },
    theme::{mono_font, ui_px, Palette},
    ui::{icons::icon, Button},
    workspaces::field::companion_network::{available_interfaces, interface_target},
};

impl Hub {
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
                cx.observe(&entity, |hub, input, cx| {
                    let address = input.read(cx).value().to_string();
                    if hub.model.field.listen_address() != address {
                        hub.model.field.set_listen_address(address);
                        cx.notify();
                    }
                })
                .detach();
                entity
            })
            .clone();

        let edited = input.read(cx).value().to_string();
        if edited != current {
            input.update(cx, |state, cx| state.set_value(current, window, cx));
        }
        input
    }

    pub(super) fn iphone_listener_stopped_row(
        &mut self,
        p: Palette,
        window: &mut Window,
        cx: &mut Context<Self>,
    ) -> Div {
        let address_input = self.ensure_address_input(window, cx);
        let address_val = self.model.field.listen_address().trim().to_owned();
        let has_project = self.model.field.companion_project().is_some();
        let address = address_val.parse::<SocketAddr>();
        let interfaces = available_interfaces();
        let interface = address
            .as_ref()
            .ok()
            .and_then(|address| interfaces.iter().find(|(_, ip)| address.ip() == *ip));
        let local_only = address
            .as_ref()
            .is_ok_and(|address| address.ip().is_loopback());
        let interface_label = match interface {
            Some((label, ip)) => format!("{label} · {ip}"),
            None if address_val.is_empty() => "Choose network interface".into(),
            None => "Manual address".into(),
        };
        let interface_picker = popup_button(
            MenuButton::new("devices-interface")
                .label(interface_label)
                .child(icon("down", p.dim)),
            Anchor::TopLeft,
            |hub| {
                let address = hub.model.field.listen_address().trim();
                available_interfaces()
                    .into_iter()
                    .map(|(label, ip)| {
                        let target = interface_target(ip, address).to_string();
                        toggle_command(
                            format!("{label} · {ip}"),
                            target == address,
                            Command::Device(DeviceCommand::SetListenAddress(target)),
                        )
                    })
                    .collect()
            },
            p,
            cx,
        );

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
                    .flex_wrap()
                    .items_end()
                    .gap_3()
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .gap_1()
                            .child(div().text_size(ui_px(12.)).text_color(p.muted).child("Network interface"))
                            .child(div().rounded_md().border_1().border_color(p.border).child(interface_picker)),
                    )
                    .child(
                        div()
                            .flex_1()
                            .min_w(ui_px(180.))
                            .flex()
                            .flex_col()
                            .gap_1()
                            .child(div().text_size(ui_px(12.)).text_color(p.muted).child("Listen address"))
                            .child(div().font_family(mono_font()).child(Input::new(&address_input).h(ui_px(34.)))),
                    )
                    .child(
                        Button::Primary
                            .component("devices-start-listener", address.is_ok(), p)
                            .label("Start listener")
                            .on_click(cx.listener(|hub, _, window, cx| {
                                hub.dispatch(Command::Device(DeviceCommand::StartListener), window, cx);
                            })),
                    ),
            )
            .when(!self.model.field.listener_error().is_empty() || !self.model.field.paired_phones().is_empty(), |el| {
                el.child(Button::Quiet.component("devices-forget-pairing", true, p)
                    .label("Stop and forget")
                    .on_click(cx.listener(|hub, _, window, cx| {
                        hub.dispatch(Command::Device(DeviceCommand::ConfirmForget), window, cx);
                    })))
            })
            .child(
                div()
                    .text_size(ui_px(12.))
                    .text_color(p.dim)
                    .child(if local_only {
                        "This address is for local testing. Choose a reachable interface to pair an iPhone."
                    } else if !address_val.is_empty() && address.is_err() {
                        "Enter an IP address and port, such as 192.168.1.20:8710."
                    } else {
                        "Choose Wi-Fi, USB tether or Tailscale. Hub reopens this address on launch."
                    }),
            )
    }
}
