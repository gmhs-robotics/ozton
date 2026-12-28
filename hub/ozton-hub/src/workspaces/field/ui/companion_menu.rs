use super::super::Workspace;
use crate::{
    shell::commands::{Command, DeviceCommand, PairingValue},
    workspaces::field::companion_network::{available_interfaces, interface_target},
    Form,
};

impl Workspace {
    pub(crate) fn companion_menu(&mut self, ui: &mut Form) {
        if let Some(listener) = &self.listener {
            let url = listener.url();
            ui.monospace(&url);
            if listener.address.ip().is_loopback() {
                ui.label("Local testing only");
            } else {
                ui.command_button(
                    true,
                    false,
                    "Show pairing QR",
                    Command::Device(DeviceCommand::ShowPairingCode),
                );
            }
            if self.publishers.is_empty() {
                ui.label(if listener.has_recent_status_poll() {
                    "Companion connected. Waiting for field observations."
                } else {
                    "Waiting for a companion connection"
                });
            }
            ui.menu("Manual pairing", |ui| {
                ui.command_button(
                    true,
                    false,
                    "Copy Hub URL",
                    Command::Device(DeviceCommand::CopyPairingValue(PairingValue::Url)),
                );
                ui.command_button(
                    true,
                    false,
                    "Copy pairing token",
                    Command::Device(DeviceCommand::CopyPairingValue(PairingValue::Token)),
                );
                if listener.certificate_fingerprint.is_some() {
                    ui.command_button(
                        true,
                        false,
                        "Copy certificate fingerprint",
                        Command::Device(DeviceCommand::CopyPairingValue(PairingValue::Fingerprint)),
                    );
                }
            });
            ui.command_button(
                true,
                false,
                "Stop and forget",
                Command::Device(DeviceCommand::StopListener),
            );
        } else if self.companion_project.is_some() {
            address_picker(ui, &mut self.listen_address);
            ui.text(&mut self.listen_address, "Hub address:port");
            ui.command_button(
                !self.listen_address.trim().is_empty(),
                false,
                "Start private listener",
                Command::Device(DeviceCommand::StartListener),
            );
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
        ui.weak("Keep this code private. Stop and forget revokes access for all phones.");
        ui.command_button(
            true,
            false,
            "Done",
            Command::Device(DeviceCommand::HidePairingCode),
        );
    }
}
fn address_picker(ui: &mut Form, address: &mut String) {
    ui.menu("Choose network interface", |ui| {
        for (label, ip) in available_interfaces() {
            if ui.button(format!("{label} · {ip}")) {
                *address = interface_target(ip, address).to_string();
            }
        }
    });
}
