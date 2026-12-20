use std::net::SocketAddr;

use egui_macroquad::egui as eg;

use super::super::{Source, Workspace, camera::CameraView};
use crate::{clipboard, companion, desktop_feedback::Feedback, field_map, theme};

impl Workspace {
    pub(super) fn companion_menu(&mut self, ui: &mut eg::Ui, feedback: &mut Feedback) {
        if let Some(listener) = &self.listener {
            let url = format!("http://{}", listener.address);
            ui.monospace(&url);
            if ui.button("Copy Hub URL").clicked() {
                clipboard::set_text(&url);
            }
            if ui.button("Copy pairing token").clicked() {
                clipboard::set_text(&listener.token);
            }
            if ui.button("Stop listener").clicked() {
                self.listener = None;
            }
        } else {
            if self.listen_address.is_empty() {
                self.listen_address = "127.0.0.1:8710".to_owned();
            }
            ui.label("Loopback or this host’s Tailscale IPv4 and port");
            ui.text_edit_singleline(&mut self.listen_address);
            if ui.button("Start private listener").clicked() {
                let result = self
                    .listen_address
                    .trim()
                    .parse::<SocketAddr>()
                    .map_err(|error| error.to_string())
                    .and_then(companion::Listener::start);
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
        ui.separator();
        if ui.button("Save practice tag kit…").clicked() {
            ui.close_menu();
            let map = &field_map::practice_map().identity;
            if let Some(path) = rfd::FileDialog::new()
                .set_file_name(format!("{}-v{}.pdf", map.id, map.revision))
                .add_filter("PDF", &["pdf"])
                .save_file()
            {
                match std::fs::write(&path, field_map::print::practice_kit()) {
                    Ok(()) => {
                        feedback.success(format!("Practice tag kit saved to {}", path.display()))
                    }
                    Err(error) => {
                        feedback.error(format!("Could not save practice tag kit: {error}"))
                    }
                }
            }
        }
    }
}
