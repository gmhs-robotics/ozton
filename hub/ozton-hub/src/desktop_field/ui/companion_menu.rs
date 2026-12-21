use std::{net::SocketAddr, time::Duration};

use eframe::egui as eg;

use super::super::{camera::CameraView, Source, Workspace};
use crate::{clipboard, companion, theme};

impl Workspace {
    pub(crate) fn companion_menu(&mut self, ui: &mut eg::Ui) {
        if let Some(listener) = &self.listener {
            let url = listener.url();
            ui.monospace(&url);
            if listener.address.ip().is_loopback() {
                ui.label("Local testing only");
            } else if ui.button("Show pairing QR").clicked() {
                match companion::PairingCode::for_listener(listener) {
                    Ok(code) => {
                        self.pairing_code = Some(code);
                        self.listener_error.clear();
                        ui.close_menu();
                    }
                    Err(error) => self.listener_error = error.into(),
                }
            }
            if self.publishers.is_empty() {
                ui.label(if listener.has_recent_status_poll() {
                    "Companion connected. Waiting for field observations."
                } else {
                    "Waiting for a companion connection"
                });
                ui.ctx().request_repaint_after(Duration::from_secs(1));
            }
            ui.menu_button("Manual pairing", |ui| {
                if ui.button("Copy Hub URL").clicked() {
                    clipboard::set_text(&url);
                }
                if ui.button("Copy pairing token").clicked() {
                    clipboard::set_text(&listener.token);
                }
                if let Some(fingerprint) = &listener.certificate_fingerprint {
                    if ui.button("Copy certificate fingerprint").clicked() {
                        clipboard::set_text(fingerprint);
                    }
                }
            });
            if ui.button("Stop listener").clicked() {
                self.listener = None;
                self.pairing_code = None;
                self.listener_error.clear();
            }
        } else if let Some(project) = &self.companion_project {
            address_picker(ui, &mut self.listen_address);
            ui.add(
                eg::TextEdit::singleline(&mut self.listen_address).hint_text("Hub address:port"),
            );
            if ui
                .add_enabled(
                    !self.listen_address.trim().is_empty(),
                    eg::Button::new("Start private listener"),
                )
                .clicked()
            {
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
                    }
                    Err(error) => self.listener_error = error,
                }
            }
        } else {
            ui.label("Open a project to record iPhone sessions.");
        }
        if !self.listener_error.is_empty() {
            ui.colored_label(theme::Palette::from_ui(ui).red, &self.listener_error);
        }
        let mut open = None;
        for publisher in self.publishers.keys() {
            if ui.button(format!("Open {publisher}")).clicked() {
                open = Some(publisher.clone());
                ui.close_menu();
            }
        }
        if let Some(publisher) = open {
            if let Some(id) = self.tabs.iter().find_map(|tab| match &tab.source {
                Source::Camera(camera) if camera.publisher == publisher => Some(tab.id),
                _ => None,
            }) {
                self.focus(id);
            } else {
                self.add(Source::Camera(CameraView::new(publisher)));
            }
        }
    }

    pub(super) fn pairing_window(&mut self, ctx: &eg::Context) {
        let (Some(code), Some(listener)) = (&self.pairing_code, &self.listener) else {
            return;
        };
        let mut open = true;
        eg::Window::new("Pair an iPhone")
            .open(&mut open)
            .anchor(eg::Align2::CENTER_CENTER, eg::Vec2::ZERO)
            .collapsible(false)
            .resizable(false)
            .show(ctx, |ui| {
                ui.label("In Ozton on iPhone, open Hub → Scan pairing QR.");
                draw_qr(ui, code.code());
                ui.monospace(listener.url());
                ui.weak("This code gives access until the listener stops.");
            });
        if !open {
            self.pairing_code = None;
        }
    }
}

fn draw_qr(ui: &mut eg::Ui, code: &qrcode::QrCode) {
    const QUIET_ZONE: usize = 4;
    let grid = code.width() + 2 * QUIET_ZONE;
    let scale = ui.pixels_per_point();
    let module = (280.0 * scale / grid as f32).floor().max(1.0) / scale;
    let size = eg::Vec2::splat(grid as f32 * module);
    let (response, painter) = ui.allocate_painter(size, eg::Sense::hover());
    let rect = response.rect;
    let origin = eg::pos2(
        (rect.min.x * scale).round() / scale,
        (rect.min.y * scale).round() / scale,
    );
    painter.rect_filled(
        eg::Rect::from_min_size(origin, size),
        0.0,
        eg::Color32::WHITE,
    );
    for (index, color) in code.to_colors().into_iter().enumerate() {
        if color == qrcode::Color::Dark {
            let column = index % code.width() + QUIET_ZONE;
            let row = index / code.width() + QUIET_ZONE;
            let corner = origin + eg::vec2(column as f32, row as f32) * module;
            painter.rect_filled(
                eg::Rect::from_min_size(corner, eg::Vec2::splat(module)),
                0.0,
                eg::Color32::BLACK,
            );
        }
    }
}

fn address_picker(ui: &mut eg::Ui, address: &mut String) {
    const DEFAULT_PORT: u16 = 8710;
    let port = address
        .trim()
        .parse::<SocketAddr>()
        .map_or(DEFAULT_PORT, |current| current.port());

    ui.menu_button("Choose network interface", |ui| {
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
                    if ui.button(format!("{name} · {ip}")).clicked() {
                        *address = SocketAddr::from((ip, port)).to_string();
                        ui.close_menu();
                    }
                }
            }
            Err(_) => {
                ui.label("Network interfaces unavailable. Enter the Hub address below.");
            }
        }
        #[cfg(not(unix))]
        ui.label("Enter the Hub address below.");
        if ui.button("This computer only · 127.0.0.1").clicked() {
            *address = SocketAddr::from((std::net::Ipv4Addr::LOCALHOST, port)).to_string();
            ui.close_menu();
        }
        ui.ctx().request_repaint_after(Duration::from_secs(1));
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
