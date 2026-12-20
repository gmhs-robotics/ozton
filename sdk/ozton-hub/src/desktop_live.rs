//! Read-only controller telemetry and the live field workspace.
mod usb;

use std::{
    path::{Path, PathBuf},
    sync::{mpsc, Arc},
    time::Duration,
};

use egui_macroquad::egui as eg;

use crate::{
    theme::{self, Palette},
    App,
};

const STALE_AFTER: Duration = Duration::from_millis(1500);

#[derive(Default)]
pub struct Live {
    ports: Vec<ozton_v5::V5DeviceInfo>,
    selected: Option<String>,
    scan: Option<mpsc::Receiver<Result<Vec<ozton_v5::V5DeviceInfo>, String>>>,
    stream: Option<usb::Stream>,
    connected: bool,
    retrying: bool,
    scanned: bool,
    last_capture: Option<PathBuf>,
    last_view: Option<Arc<usb::View>>,
    review_on_close: bool,
    review_ready: Option<PathBuf>,
    pending_autoconnect: bool,
}

impl Live {
    pub(super) fn view(&self) -> Option<Arc<usb::View>> {
        self.stream
            .as_ref()
            .and_then(|stream| stream.view.lock().ok().map(|v| Arc::clone(&v)))
            .or_else(|| self.last_view.clone())
    }

    pub fn capture_path(&self) -> Option<&Path> {
        self.stream
            .as_ref()
            .map(|stream| stream.capture.as_path())
            .or(self.last_capture.as_deref())
    }

    pub fn port(&self) -> Option<&str> {
        self.stream
            .as_ref()
            .map(|stream| stream.port.as_str())
            .or(self.selected.as_deref())
    }

    pub fn active_port(&self) -> Option<&str> {
        self.stream.as_ref().map(|stream| stream.port.as_str())
    }

    pub fn stop(&mut self) {
        self.pending_autoconnect = false;
        if let Some(stream) = &mut self.stream {
            self.connected = false;
            stream.disconnect();
        }
    }

    pub fn stop_and_review(&mut self) {
        if let Some(stream) = &mut self.stream {
            self.review_on_close = true;
            self.connected = false;
            stream.disconnect();
        }
    }

    pub fn take_review(&mut self) -> Option<PathBuf> {
        self.review_ready.take()
    }

    pub fn active(&self) -> bool {
        self.stream.is_some()
    }

    pub fn connected(&self) -> bool {
        self.connected
    }

    pub(crate) fn stopping(&self) -> bool {
        self.stream.as_ref().is_some_and(usb::Stream::stopping)
    }

    pub(crate) fn ensure_scanned(&mut self) {
        if !self.scanned && self.scan.is_none() {
            self.scan = Some(usb::scan());
        }
    }

    pub fn autoconnect(&mut self) {
        if self.active() {
            return;
        }
        self.pending_autoconnect = true;
        if self.scan.is_none() {
            self.scan = Some(usb::scan());
        }
    }

    pub fn poll(
        &mut self,
        root: Option<&Path>,
        occupied: &[String],
    ) -> Option<Result<&'static str, String>> {
        if let Some(scan) = &self.scan {
            match scan.try_recv() {
                Ok(result) => {
                    self.scan = None;
                    self.scanned = true;
                    match result {
                        Ok(ports) => {
                            if !self
                                .selected
                                .as_ref()
                                .is_some_and(|port| ports.iter().any(|d| &d.system_port == port))
                            {
                                self.selected = ports.first().map(|d| d.system_port.clone());
                            }
                            self.ports = ports;
                        }
                        Err(error) => {
                            self.pending_autoconnect = false;
                            return Some(Err(error));
                        }
                    }
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.scan = None;
                    self.scanned = true;
                    self.pending_autoconnect = false;
                    return Some(Err("Controller discovery stopped unexpectedly".into()));
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        if self.pending_autoconnect && self.scan.is_none() && !self.active() {
            self.pending_autoconnect = false;
            let port = self
                .selected
                .as_ref()
                .filter(|port| !occupied.contains(port))
                .cloned()
                .or_else(|| {
                    self.ports
                        .iter()
                        .map(|device| &device.system_port)
                        .find(|port| !occupied.contains(port))
                        .cloned()
                });
            if let Some(port) = port {
                let name = crate::desktop_field::capture_name("usb");
                let path = if let Some(root) = root {
                    let runs = root.join("runs");
                    if let Err(error) = std::fs::create_dir_all(&runs) {
                        return Some(Err(format!("Could not create runs folder: {error}")));
                    }
                    runs.join(name)
                } else {
                    std::env::temp_dir().join(name)
                };
                self.connect(port, path);
            }
        }
        let stream = self.stream.as_ref()?;
        let result = match stream.events.try_recv() {
            Ok(usb::Event::Opened) => {
                self.connected = !stream.stopping();
                self.retrying = false;
                return self.connected.then_some(Ok("USB device connected"));
            }
            Ok(usb::Event::Retrying) => {
                self.retrying = !stream.stopping();
                return None;
            }
            Ok(usb::Event::Recovered) => {
                self.retrying = false;
                return None;
            }
            Ok(usb::Event::Closed(result)) => result
                .map(|()| "Controller disconnected")
                .map_err(|error| format!("Controller connection ended. {error}")),
            Err(mpsc::TryRecvError::Disconnected) => {
                Err("Controller reader stopped unexpectedly".into())
            }
            Err(mpsc::TryRecvError::Empty) => return None,
        };
        self.connected = false;
        self.retrying = false;
        self.last_capture = Some(stream.capture.clone());
        self.last_view = stream.view.lock().ok().map(|view| Arc::clone(&view));
        if self.review_on_close {
            self.review_ready = self.last_capture.clone();
        }
        self.review_on_close = false;
        self.stream = None;
        Some(result)
    }

    fn connect(&mut self, port: String, path: PathBuf) {
        self.selected = Some(port.clone());
        self.last_capture = None;
        self.last_view = None;
        self.review_on_close = false;
        self.stream = Some(usb::Stream::open(port, path));
    }

    fn latest(&self) -> Option<usb::Sample> {
        self.stream
            .as_ref()?
            .latest
            .lock()
            .ok()
            .and_then(|sample| *sample)
    }

    pub fn pose(&self) -> Option<[f32; 3]> {
        let sample = self.latest()?;
        (self.connected
            && !self.retrying
            && sample.trusted
            && sample.received.elapsed() < STALE_AFTER)
            .then_some(sample.position)
    }

    pub(crate) fn toolbar(
        &mut self,
        ui: &mut eg::Ui,
        uploading: bool,
        root: Option<&Path>,
        occupied: &[String],
    ) {
        let p = Palette::from_ui(ui);
        if let Some(stream) = self.stream.as_mut() {
            ui.monospace(&stream.port);
            if self.retrying {
                ui.colored_label(p.yellow, "Waiting for radio reply · retrying");
            }
            if !self.connected || self.retrying {
                ui.spinner();
            }
            if ui
                .add_enabled(!stream.stopping(), eg::Button::new("Disconnect"))
                .on_hover_text("Release the USB controller")
                .clicked()
            {
                stream.disconnect();
                self.connected = false;
            }
        } else {
            if ui
                .add_enabled(self.scan.is_none(), eg::Button::new("Find V5 devices"))
                .on_hover_text("Scan USB for V5 Brains and Controllers")
                .clicked()
            {
                self.scan = Some(usb::scan());
            }
            if self.scan.is_some() {
                ui.spinner();
            }
            if !self.ports.is_empty() {
                let selected_label = self
                    .selected
                    .as_deref()
                    .and_then(|port| self.ports.iter().find(|d| d.system_port == port))
                    .map(ozton_v5::V5DeviceInfo::label);
                eg::ComboBox::from_id_salt("live_controller")
                    .selected_text(selected_label.as_deref().unwrap_or("Choose V5 device"))
                    .show_ui(ui, |ui| {
                        for device in &self.ports {
                            ui.add_enabled_ui(!occupied.contains(&device.system_port), |ui| {
                                ui.selectable_value(
                                    &mut self.selected,
                                    Some(device.system_port.clone()),
                                    device.label(),
                                )
                            });
                        }
                    });
                if ui
                    .add_enabled_ui(
                        !uploading
                            && self
                                .selected
                                .as_ref()
                                .is_some_and(|port| !occupied.contains(port))
                            && self.scan.is_none(),
                        |ui| theme::primary(ui, "Connect"),
                    )
                    .inner
                    .on_disabled_hover_text(if uploading {
                        "Wait for the firmware upload"
                    } else {
                        "Choose a V5 device not in use by another tab"
                    })
                    .on_hover_text("Capture binary telemetry from the selected device")
                    .clicked()
                {
                    if let Some(port) = self.selected.clone() {
                        let name = crate::desktop_field::capture_name("usb");
                        let capture = if let Some(root) = root {
                            let runs = root.join("runs");
                            match std::fs::create_dir_all(&runs) {
                                Ok(()) => Some(runs.join(&name)),
                                Err(error) => {
                                    ui.colored_label(p.red, error.to_string());
                                    None
                                }
                            }
                        } else {
                            rfd::FileDialog::new()
                                .set_file_name(&name)
                                .add_filter("Ozton recording", &["log"])
                                .save_file()
                        };
                        if let Some(path) = capture {
                            self.connect(port, path);
                        }
                    }
                }
            } else if self.scan.is_none() && self.scanned {
                ui.colored_label(p.dim, "No USB V5 devices found");
            }
        }
    }

    pub(crate) fn inspector(&self, ui: &mut eg::Ui) {
        let p = Palette::from_ui(ui);
        let sample = self.latest();
        let (status, color) = if !self.connected {
            (
                if self.active() {
                    "Opening USB link"
                } else {
                    "Disconnected"
                },
                p.dim,
            )
        } else if self.retrying {
            ("Waiting for controller radio reply", p.yellow)
        } else {
            match sample {
                None => ("Waiting for localization", p.yellow),
                Some(sample) if sample.received.elapsed() >= STALE_AFTER => {
                    ("Telemetry stale", p.yellow)
                }
                Some(sample) if !sample.trusted => ("Pose untrusted", p.yellow),
                Some(_) => ("Receiving pose", p.green),
            }
        };
        theme::panel(ui).show(ui, |ui| {
            ui.set_min_width(ui.available_width());
            ui.heading("Localization");
            ui.colored_label(color, status);
            ui.separator();
            let pose = self.pose();
            eg::Grid::new("live_pose")
                .spacing([18.0, 8.0])
                .show(ui, |ui| {
                    for (label, value, unit) in [
                        ("Field X", pose.map(|p| p[0]), "m"),
                        ("Field Y", pose.map(|p| p[1]), "m"),
                        ("Heading", pose.map(|p| p[2].to_degrees()), "°"),
                    ] {
                        ui.label(label);
                        ui.monospace(
                            value.map_or("—".into(), |value| format!("{value:.2} {unit}")),
                        );
                        ui.end_row();
                    }
                });
        });
        if self.retrying {
            ui.label("Start logging-enabled firmware on the paired Brain. Capture remains open and retries automatically.");
        } else if self.connected {
            ui.add_space(7.0);
            ui.label(
                eg::RichText::new(
                    "Run logging-enabled firmware and register the robot’s start pose.",
                )
                .color(p.dim),
            );
        } else if !self.active() {
            ui.add_space(7.0);
            ui.label(
                eg::RichText::new(
                    "Connect a V5 Brain directly or a paired V5 Controller over USB.",
                )
                .color(p.dim),
            );
        }
    }
}

impl App {
    pub(crate) fn save_recording_copy(&mut self, source: PathBuf) {
        if self.field.capture_active(&source) {
            self.fail("Stop the capture before saving a separate copy");
            return;
        }
        if !source.is_file() {
            self.fail(format!(
                "USB capture file is unavailable: {}",
                source.display()
            ));
            return;
        }
        let name = source
            .file_name()
            .map(|name| name.to_string_lossy().into_owned())
            .unwrap_or_else(|| "usb-capture.log".into());
        let Some(destination) = rfd::FileDialog::new()
            .set_file_name(&name)
            .add_filter("Ozton recording", &["log"])
            .save_file()
        else {
            return;
        };
        let same_file = source
            .canonicalize()
            .ok()
            .zip(destination.canonicalize().ok())
            .is_some_and(|(source, destination)| source == destination);
        if same_file {
            self.succeed("USB capture is already saved at that location");
            return;
        }
        match std::fs::copy(&source, &destination) {
            Ok(_) => self.succeed(format!("USB log copied to {}", destination.display())),
            Err(error) => self.fail(format!("Could not copy USB log: {error}")),
        }
    }
}
