use std::net::SocketAddr;

use eframe::egui as eg;

use super::super::{Source, Workspace, camera::CameraView};
use crate::{clipboard, companion, theme};

impl Workspace {
    pub(crate) fn companion_menu(&mut self, ui: &mut eg::Ui) {
        if let Some(listener) = &self.listener {
            let url = listener.url();
            ui.monospace(&url);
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
            if ui.button("Stop listener").clicked() {
                self.listener = None;
            }
        } else if let Some(project) = &self.companion_project {
            if self.listen_address.is_empty() {
                self.listen_address = "127.0.0.1:8710".to_owned();
            }
            ui.label("Hub Wi-Fi, USB tether, Tailscale IPv4, or loopback address and port");
            ui.text_edit_singleline(&mut self.listen_address);
            if ui.button("Start private listener").clicked() {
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
            if !self.listener_error.is_empty() {
                ui.colored_label(theme::Palette::from_ui(ui).red, &self.listener_error);
            }
        } else {
            ui.label("Open a project to record iPhone sessions.");
        }
        if self.listener.is_some() && self.publishers.is_empty() {
            ui.label("Waiting for an iPhone or a synthetic feed");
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
}
