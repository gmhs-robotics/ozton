//! Read-only controller telemetry and the live field workspace.
mod usb;

use std::{
    path::{Path, PathBuf},
    sync::{mpsc, Arc},
    time::{Duration, SystemTime, UNIX_EPOCH},
};

use egui_macroquad::egui as eg;

use crate::{
    theme::{self, Palette},
    App,
};

const STALE_AFTER: Duration = Duration::from_millis(1500);

#[derive(Default)]
pub struct Live {
    ports: Vec<String>,
    selected: Option<String>,
    scan: Option<mpsc::Receiver<Result<Vec<String>, String>>>,
    stream: Option<usb::Stream>,
    connected: bool,
    retrying: bool,
    scanned: bool,
    last_capture: Option<PathBuf>,
    review_on_close: bool,
    review_ready: Option<PathBuf>,
    pending_autoconnect: bool,
}

impl Live {
    pub(super) fn view(&self) -> Option<Arc<usb::View>> {
        Some(self.stream.as_ref()?.view.lock().ok()?.clone())
    }

    pub fn capture_path(&self) -> Option<&Path> {
        self.stream
            .as_ref()
            .map(|stream| stream.capture.as_path())
            .or(self.last_capture.as_deref())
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

    pub fn autoconnect(&mut self) {
        if self.active() {
            return;
        }
        self.pending_autoconnect = true;
        if self.scan.is_none() {
            self.scan = Some(usb::scan());
        }
    }

    pub fn poll(&mut self, root: Option<&Path>) -> Option<Result<&'static str, String>> {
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
                                .is_some_and(|port| ports.contains(port))
                            {
                                self.selected = ports.first().cloned();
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
            if let Some(port) = self
                .selected
                .clone()
                .or_else(|| self.ports.first().cloned())
            {
                let stamp = SystemTime::now()
                    .duration_since(UNIX_EPOCH)
                    .unwrap_or_default()
                    .as_millis();
                let name = format!("usb-{stamp}.log");
                let capture = if let Some(root) = root {
                    let runs = root.join("runs");
                    std::fs::create_dir_all(&runs)
                        .ok()
                        .map(|()| runs.join(&name))
                } else {
                    Some(std::env::temp_dir().join(&name))
                };
                if let Some(path) = capture {
                    self.last_capture = None;
                    self.review_on_close = false;
                    self.stream = Some(usb::Stream::open(port, path));
                }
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
        if self.review_on_close {
            self.review_ready = self.last_capture.clone();
        }
        self.review_on_close = false;
        self.stream = None;
        Some(result)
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

    fn toolbar(&mut self, ui: &mut eg::Ui, uploading: bool, root: Option<&Path>) {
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
                eg::ComboBox::from_id_salt("live_controller")
                    .selected_text(self.selected.as_deref().unwrap_or("Choose V5 device"))
                    .show_ui(ui, |ui| {
                        for port in &self.ports {
                            ui.selectable_value(&mut self.selected, Some(port.clone()), port);
                        }
                    });
                if ui
                    .add_enabled_ui(
                        !uploading && self.selected.is_some() && self.scan.is_none(),
                        |ui| theme::primary(ui, "Connect"),
                    )
                    .inner
                    .on_disabled_hover_text(if uploading {
                        "Wait for the firmware upload"
                    } else {
                        "Choose a controller"
                    })
                    .on_hover_text("Capture binary telemetry from the selected device")
                    .clicked()
                {
                    if let Some(port) = self.selected.clone() {
                        let stamp = SystemTime::now()
                            .duration_since(UNIX_EPOCH)
                            .unwrap_or_default()
                            .as_millis();
                        let name = format!("usb-{stamp}.log");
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
                            self.last_capture = None;
                            self.review_on_close = false;
                            self.stream = Some(usb::Stream::open(port, path));
                        }
                    }
                }
            } else if self.scan.is_none() && self.scanned {
                ui.colored_label(p.dim, "No USB V5 devices found");
            }
        }
    }

    fn inspector(&self, ui: &mut eg::Ui) {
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
        if self.live.active() {
            self.fail("Stop the USB capture before saving a separate copy");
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

    pub(crate) fn live_ui(&mut self, ctx: &eg::Context) {
        if !self.live.scanned && self.live.scan.is_none() {
            self.live.scan = Some(usb::scan());
        }
        let view = self.live.view();
        let root = self.root().map(Path::to_path_buf);
        eg::TopBottomPanel::top("live_controls").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                self.live.toolbar(ui, self.deployment.busy() || self.terminal.busy(), root.as_deref());
                if self.live.active() {
                    if ui.button("Stop & review").clicked() {
                        self.live.stop_and_review();
                    }
                }
                let capture = self.live.capture_path().map(Path::to_path_buf);
                if ui
                    .add_enabled(
                        capture.is_some() && !self.recordings.busy(),
                        eg::Button::new("Review capture"),
                    )
                    .clicked()
                {
                    if let Some(path) = capture.clone() {
                        self.load_run(path);
                    }
                }
                if let Some(path) = capture {
                    let active = self.live.active();
                    let connected = self.live.connected;
                    let finalizing = self
                        .live
                        .stream
                        .as_ref()
                        .is_some_and(usb::Stream::stopping);
                    let exists = path.is_file();
                    ui.separator();
                    ui.horizontal_wrapped(|ui| {
                        let p = Palette::from_ui(ui);
                        let (label, color) = if active && connected {
                            ("RECORDING · AUTO-SAVING", p.green)
                        } else if active && finalizing {
                            ("FINALIZING LOG", p.yellow)
                        } else if active {
                            ("OPENING LOG", p.yellow)
                        } else if exists {
                            ("SAVED", p.green)
                        } else {
                            ("LOG UNAVAILABLE", p.red)
                        };
                        ui.colored_label(color, label);
                        let mut path_str = path.display().to_string();
                        ui.add(
                            eg::TextEdit::singleline(&mut path_str)
                                .font(eg::TextStyle::Monospace)
                                .desired_width(260.0),
                        )
                        .on_hover_text(path.display().to_string());
                        if ui.small_button("Copy path").clicked() {
                            if crate::clipboard::set_text(&path.display().to_string()) {
                                self.succeed("Log path copied");
                            } else {
                                self.fail("Clipboard unavailable");
                            }
                        }
                        if ui.small_button("Open folder").clicked() {
                            crate::clipboard::open_folder(&path);
                        }
                        let save_copy = ui
                            .add_enabled(!active && exists, eg::Button::new("Save copy…"))
                            .on_disabled_hover_text(
                                "Stop the capture first; the original is already being saved automatically.",
                            );
                        if save_copy.clicked() {
                            self.save_recording_copy(path);
                        }
                    });
                }
                if let Some(view) = &view {
                    ui.label(format!("{} records · {:.1} KiB · {} corrupt", view.rows, view.bytes as f64 / 1024.0, view.rejected));
                }
            });
            if self.live.capture_path().is_none() {
                ui.horizontal_wrapped(|ui| {
                    let p = Palette::from_ui(ui);
                    let destination = root.as_ref().map_or_else(
                        || "Connect will ask where to save the .log file.".to_owned(),
                        |root| format!("Project logs auto-save to {}/runs/.", root.display()),
                    );
                    ui.label(eg::RichText::new("USB captures save automatically.").strong());
                    ui.label(eg::RichText::new(destination).small().color(p.dim));
                });
            }
            ui.horizontal_wrapped(|ui| self.replay.toolbar(ui));
        });
        if let Some(view) = &view {
            self.replay.seek(view.session.duration);
        }
        eg::SidePanel::right("live_inspector")
            .resizable(true)
            .default_width(345.0)
            .width_range(230.0..=480.0)
            .show(ctx, |ui| {
                self.live.inspector(ui);
                if let Some(view) = &view {
                    ui.separator();
                    self.replay.inspector(ui, &view.session, &view.report);
                }
            });
        if let Some(view) = &view {
            eg::TopBottomPanel::bottom("live_graphs")
                .resizable(true)
                .default_height(195.0)
                .show(ctx, |ui| self.replay.live_timeline(ui, &view.session));
        }
        eg::CentralPanel::default()
            .frame(eg::Frame::NONE)
            .show(ctx, |ui| {
                let rect = ui.available_rect_before_wrap();
                self.viewport = Some(rect);
                let response = ui.allocate_rect(rect, eg::Sense::click_and_drag());
                self.replay.camera_input(ui, &response, rect);
            });
    }
}
