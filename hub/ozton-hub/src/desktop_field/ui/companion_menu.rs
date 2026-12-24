use std::net::SocketAddr;

use super::super::Workspace;
use crate::{clipboard, companion, Form};

impl Workspace {
    pub(crate) fn companion_menu(
        &mut self,
        ui: &mut Form,
        feedback: &mut crate::desktop_feedback::Feedback,
    ) {
        if let Some(listener) = &self.listener {
            let url = listener.url();
            ui.monospace(&url);
            if listener.address.ip().is_loopback() {
                ui.label("Local testing only");
            } else if ui.button("Show pairing QR") {
                match companion::PairingCode::for_listener(listener) {
                    Ok(code) => {
                        self.pairing_code = Some(code);
                        self.listener_error.clear();
                    }
                    Err(error) => {
                        feedback.error(error.into());
                        self.listener_error = error.into();
                    }
                }
            }
            if self.publishers.is_empty() {
                ui.label(if listener.has_recent_status_poll() {
                    "Companion connected. Waiting for field observations."
                } else {
                    "Waiting for a companion connection"
                });
            }
            ui.menu("Manual pairing", |ui| {
                if ui.button("Copy Hub URL") {
                    if clipboard::set_text(&url) {
                        feedback.success("Hub URL copied".into());
                    } else {
                        feedback.error("Clipboard unavailable".into());
                    }
                }
                if ui.button("Copy pairing token") {
                    if clipboard::set_text(&listener.token) {
                        feedback.success("Pairing token copied".into());
                    } else {
                        feedback.error("Clipboard unavailable".into());
                    }
                }
                if let Some(fingerprint) = &listener.certificate_fingerprint {
                    if ui.button("Copy certificate fingerprint") {
                        if clipboard::set_text(fingerprint) {
                            feedback.success("Certificate fingerprint copied".into());
                        } else {
                            feedback.error("Clipboard unavailable".into());
                        }
                    }
                }
            });
            if ui.button("Stop listener") {
                self.stop_listener();
                self.pairing_code = None;
                self.listener_error.clear();
                feedback.info("Companion listener stopped".into());
            }
        } else if let Some(project) = &self.companion_project {
            address_picker(ui, &mut self.listen_address);
            ui.text(&mut self.listen_address, "Hub address:port");
            if ui.enabled_action(
                !self.listen_address.trim().is_empty(),
                "Start private listener",
            ) {
                let result = self
                    .listen_address
                    .trim()
                    .parse::<SocketAddr>()
                    .map_err(|error| error.to_string())
                    .and_then(|address| companion::Listener::start_recording(address, project));
                match result {
                    Ok(listener) => {
                        self.listener = Some(listener);
                        self.listener_error.clear();
                        feedback.success("Companion listener started".into());
                    }
                    Err(error) => {
                        feedback.error(error.clone());
                        self.listener_error = error;
                    }
                }
            }
        } else {
            ui.label("Open a project to record iPhone sessions.");
        }
        if !self.listener_error.is_empty() {
            ui.colored_label(ui.p.red, &self.listener_error);
        }
    }

    pub(crate) fn pairing_window(&mut self, ui: &mut Form) {
        let (Some(code), Some(listener)) = (&self.pairing_code, &self.listener) else {
            return;
        };
        ui.heading("Pair an iPhone");
        ui.label("In Ozton on iPhone, open Hub → Scan pairing QR.");
        let code = code.code();
        let modules = code.width() + 8;
        let colors = code.to_colors();
        use gpui::{prelude::*, *};
        ui.push(
            canvas(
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
            .size(px(280.)),
        );
        ui.monospace(listener.url());
        ui.weak("This code gives access until the listener stops.");
        if ui.button("Done") {
            self.pairing_code = None;
        }
    }
}
fn address_picker(ui: &mut Form, address: &mut String) {
    const DEFAULT_PORT: u16 = 8710;
    let port = address
        .trim()
        .parse::<SocketAddr>()
        .map_or(DEFAULT_PORT, |current| current.port());

    ui.menu("Choose network interface", |ui| {
        #[cfg(unix)]
        match private_interfaces() {
            Ok(interfaces) if interfaces.is_empty() => {
                ui.label("Connect to Wi-Fi or enable the iPhone USB tether.");
            }
            Ok(interfaces) => {
                for (name, ip) in interfaces {
                    let name = match name.as_str() {
                        "oztoniphone" => "iPhone USB tether",
                        _ => &name,
                    };
                    if ui.button(format!("{name} · {ip}")) {
                        *address = SocketAddr::from((ip, port)).to_string();
                    }
                }
            }
            Err(_) => {
                ui.label("Network interfaces unavailable. Enter the Hub address below.");
            }
        }
        #[cfg(not(unix))]
        ui.label("Enter the Hub address below.");
        if ui.button("This computer only · 127.0.0.1") {
            *address = SocketAddr::from((std::net::Ipv4Addr::LOCALHOST, port)).to_string();
        }
    });
}

#[cfg(unix)]
fn private_interfaces() -> nix::Result<Vec<(String, std::net::Ipv4Addr)>> {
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
