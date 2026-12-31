//! USB telemetry and local operator control.
pub(crate) mod control;
mod usb;

use std::{
    path::{Path, PathBuf},
    sync::{mpsc, Arc},
    time::Duration,
};

use crate::{
    shell::commands::{Command, SessionCommand},
    ui::Button,
    App, Form,
};

const STALE_AFTER: Duration = Duration::from_millis(1500);

#[derive(Clone, Copy)]
pub(crate) enum UsbCaptureCommand {
    Refresh,
    Connect,
    Stop,
}

enum ConnectTarget {
    OnlyAvailable,
    Port(String),
}

#[derive(Default)]
pub struct Live {
    ports: Vec<ozton_v5::V5DeviceInfo>,
    selected: Option<String>,
    scan: Option<mpsc::Receiver<Result<Vec<ozton_v5::V5DeviceInfo>, crate::HubError>>>,
    stream: Option<usb::Stream>,
    connected: bool,
    retrying: bool,
    scanned: bool,

    pending_autoconnect: Option<ConnectTarget>,
}

impl Live {
    pub(crate) fn view(&self) -> Option<Arc<usb::View>> {
        self.stream
            .as_ref()
            .and_then(|stream| stream.view.lock().ok().map(|v| Arc::clone(&v)))
    }

    pub(crate) fn feed(&self) -> Option<ozton_workspace::field::Feed> {
        self.stream
            .as_ref()
            .filter(|_| self.connected)
            .map(|stream| stream.feed.clone())
    }

    pub(crate) fn devices(&self) -> Vec<serde_json::Value> {
        self.ports
            .iter()
            .map(|device| serde_json::json!({"port":device.system_port,"label":device.label()}))
            .collect()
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
        self.pending_autoconnect = None;
        if let Some(stream) = &mut self.stream {
            self.connected = false;
            stream.disconnect();
        }
    }

    pub fn active(&self) -> bool {
        self.stream.is_some() || self.pending_autoconnect.is_some()
    }

    pub(crate) fn field_status(&self) -> Option<control::Status> {
        let stream = self.stream.as_ref().filter(|_| self.connected)?;
        Some(
            stream
                .control
                .lock()
                .ok()?
                .status(std::time::Instant::now()),
        )
    }

    pub(crate) fn set_field(&self, command: crate::workspaces::field::competition::Action) -> bool {
        self.connected
            && self.stream.as_ref().is_some_and(|stream| {
                stream
                    .control
                    .lock()
                    .is_ok_and(|mut state| state.request(command))
            })
    }

    pub fn connected(&self) -> bool {
        self.connected
    }

    pub(crate) fn stopping(&self) -> bool {
        self.stream.as_ref().is_some_and(usb::Stream::stopping)
    }

    pub(crate) fn invalidate_devices(&mut self) {
        if !self.active() {
            self.scanned = false;
        }
    }

    pub(crate) fn ensure_scanned(&mut self) {
        if !self.scanned && self.scan.is_none() {
            self.scan = Some(usb::scan());
        }
    }

    pub(crate) fn discover(connect: bool) -> Self {
        Self {
            scan: Some(usb::scan()),
            pending_autoconnect: connect.then_some(ConnectTarget::OnlyAvailable),
            ..Self::default()
        }
    }

    fn only_available(&self, occupied: &[String]) -> Option<String> {
        let mut available = self
            .ports
            .iter()
            .filter(|device| !occupied.contains(&device.system_port));
        let first = available.next()?;
        available
            .next()
            .is_none()
            .then(|| first.system_port.clone())
    }

    pub fn autoconnect(&mut self, port: String) {
        if self.active() {
            return;
        }
        self.pending_autoconnect = Some(ConnectTarget::Port(port));
        if self.scan.is_none() {
            self.scan = Some(usb::scan());
        }
    }

    pub fn poll(
        &mut self,
        _root: Option<&Path>,
        occupied: &[String],
    ) -> Option<Result<&'static str, crate::HubError>> {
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
                            self.pending_autoconnect = None;
                            return Some(Err(error));
                        }
                    }
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.scan = None;
                    self.scanned = true;
                    self.pending_autoconnect = None;
                    return Some(Err("Controller discovery stopped unexpectedly".into()));
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }
        if self.scan.is_none() && self.stream.is_none() {
            let target = match self.pending_autoconnect.take() {
                Some(ConnectTarget::OnlyAvailable) => self.only_available(occupied),
                Some(ConnectTarget::Port(port)) => Some(port),
                None => None,
            };
            if let Some(port) = target {
                // Never substitute another robot if the uploaded device disappeared.
                if occupied.contains(&port) || !self.ports.iter().any(|d| d.system_port == port) {
                    return Some(Err(format!(
                        "Cannot connect to {port}. Check the USB device and reconnect."
                    )
                    .into()));
                }
                self.selected = Some(port.clone());
                self.connect(port);
            }
        }
        let stream = self.stream.as_ref()?;
        let result = match stream.events.try_recv() {
            Ok(usb::Event::Opened) => {
                self.connected = !stream.stopping();
                self.retrying = false;
                return self.connected.then_some(Ok("USB device connected"));
            }
            Ok(usb::Event::ControlError(message)) => return Some(Err(message.into())),
            Ok(usb::Event::Retrying) => {
                self.retrying = !stream.stopping();
                return None;
            }
            Ok(usb::Event::Recovered) => {
                self.retrying = false;
                return None;
            }
            Ok(usb::Event::Closed(result)) => {
                result.map(|()| "Controller disconnected").map_err(|error| {
                    crate::HubError::from(format!("Controller connection ended. {error}"))
                })
            }
            Err(mpsc::TryRecvError::Disconnected) => {
                Err("Controller reader stopped unexpectedly".into())
            }
            Err(mpsc::TryRecvError::Empty) => return None,
        };
        self.connected = false;
        self.retrying = false;

        self.stream = None;
        Some(result)
    }

    fn connect(&mut self, port: String) {
        self.selected = Some(port.clone());
        self.stream = Some(usb::Stream::open(port));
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
            && sample.registered != Some(false)
            && sample.trusted
            && sample.received.elapsed() < STALE_AFTER)
            .then_some(sample.position)
    }

    pub(crate) fn toolbar(&mut self, ui: &mut Form, id: u64, uploading: bool, occupied: &[String]) {
        let p = ui.p;
        if let Some(stream) = self.stream.as_mut() {
            ui.weak("USB telemetry");
            if self.retrying {
                ui.colored_label(p.yellow, "Waiting for radio reply · retrying");
            }
            if !self.connected || self.retrying {
                ui.weak("Working…");
            }
            ui.command_button(
                !stream.stopping(),
                false,
                "Disconnect",
                Command::Session(id, SessionCommand::Usb(UsbCaptureCommand::Stop)),
            );
        } else {
            ui.command_button(
                self.scan.is_none(),
                false,
                "Refresh V5 devices",
                Command::Session(id, SessionCommand::Usb(UsbCaptureCommand::Refresh)),
            );
            if self.scan.is_some() {
                ui.weak("Working…");
            }
            if !self.ports.is_empty() {
                let selected_label = self
                    .selected
                    .as_deref()
                    .and_then(|port| self.ports.iter().find(|d| d.system_port == port))
                    .map(ozton_v5::V5DeviceInfo::label);
                ui.menu(
                    selected_label.as_deref().unwrap_or("Choose V5 device"),
                    |ui| {
                        for device in &self.ports {
                            ui.enabled(!occupied.contains(&device.system_port), |ui| {
                                ui.choice(
                                    &mut self.selected,
                                    Some(device.system_port.clone()),
                                    device.label(),
                                )
                            });
                        }
                    },
                );
                ui.command_button_kind(
                    !uploading
                        && self
                            .selected
                            .as_ref()
                            .is_some_and(|port| !occupied.contains(port))
                        && self.scan.is_none(),
                    Button::Primary,
                    if id == 0 {
                        "Add and connect"
                    } else {
                        "Connect"
                    },
                    Command::Session(id, SessionCommand::Usb(UsbCaptureCommand::Connect)),
                );
            } else if self.scan.is_none() && self.scanned {
                ui.colored_label(p.dim, "No USB V5 devices found");
            }
        }
    }

    pub(crate) fn dispatch_capture(
        &mut self,
        command: UsbCaptureCommand,
        _root: Option<&Path>,
        blocked: bool,
        occupied: &[String],
    ) -> Result<bool, crate::HubError> {
        match command {
            UsbCaptureCommand::Stop if self.active() && !self.stopping() => self.stop(),
            UsbCaptureCommand::Refresh if !self.active() && self.scan.is_none() => {
                self.scan = Some(usb::scan());
            }
            UsbCaptureCommand::Connect if !self.active() && !blocked && self.scan.is_none() => {
                let Some(port) = self
                    .selected
                    .clone()
                    .filter(|port| !occupied.contains(port))
                else {
                    return Ok(false);
                };
                self.connect(port);
            }
            _ => return Ok(false),
        }
        Ok(true)
    }

    pub(crate) fn inspector(&self, ui: &mut Form) {
        let p = ui.p;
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
                Some(sample) if sample.registered == Some(false) => {
                    ("Start pose missing", p.yellow)
                }
                Some(sample) if !sample.trusted => ("Pose untrusted", p.yellow),
                Some(_) => ("Receiving pose", p.green),
            }
        };
        ui.colored_label(color, status);
        if self.retrying {
            ui.label("Start logging-enabled firmware on the paired Brain. Capture remains open and retries automatically.");
        } else if self.connected
            && sample.is_some_and(|pose| {
                pose.registered == Some(false) && pose.received.elapsed() < STALE_AFTER
            })
        {
            ui.label("USB is receiving data. Register the start pose in robot code to show it on the field.");
        } else if self.connected && sample.is_none() {
            ui.label("Run logging-enabled firmware and register the robot’s start pose.");
        } else if !self.active() {
            ui.label("Connect a V5 Brain directly or a paired V5 Controller over USB.");
        }
    }
}

impl App {
    pub(crate) fn save_recording_copy(&mut self, source: PathBuf) {
        let source = source.canonicalize().unwrap_or(source);
        if self.field.capture_busy(&source) {
            self.fail("Pause recording and wait for saving to finish before copying it");
            return;
        }
        if !source.is_file() {
            self.fail(format!(
                "Recording file is unavailable: {}",
                source.display()
            ));
            return;
        }
        let name = source
            .file_name()
            .map(|name| name.to_string_lossy().into_owned())
            .unwrap_or_else(|| "recording.log".into());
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
            self.succeed("Recording is already saved at that location");
            return;
        }
        let target = destination
            .canonicalize()
            .unwrap_or_else(|_| destination.clone());
        if self.field.capture_state(&target).is_some() {
            self.fail("Choose another location. That file belongs to an open Field session.");
            return;
        }
        match copy_recording(&source, &destination) {
            Ok(()) => {
                self.refresh_runs();
                self.succeed(format!("Recording copied to {}", destination.display()));
            }
            Err(error) => self.fail(format!("Could not copy recording: {error}")),
        }
    }
}

fn copy_recording(source: &Path, destination: &Path) -> std::io::Result<()> {
    let directory = destination.parent().unwrap_or_else(|| Path::new("."));
    let mut temporary = tempfile::NamedTempFile::new_in(directory)?;
    std::io::copy(&mut std::fs::File::open(source)?, &mut temporary)?;
    temporary.as_file().sync_all()?;
    temporary.persist(destination)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_failed_copy_preserves_the_existing_destination() {
        let directory = tempfile::tempdir().unwrap();
        let source = directory.path().join("source.log");
        let destination = directory.path().join("copy.log");
        std::fs::write(&destination, b"original").unwrap();
        assert!(copy_recording(&source, &destination).is_err());
        assert_eq!(std::fs::read(&destination).unwrap(), b"original");
        std::fs::write(&source, b"recorded").unwrap();
        copy_recording(&source, &destination).unwrap();
        assert_eq!(std::fs::read(destination).unwrap(), b"recorded");
    }

    #[test]
    fn pending_capture_reserves_usb_and_never_substitutes_a_missing_port() {
        let mut live = Live {
            pending_autoconnect: Some(ConnectTarget::Port("uploaded".into())),
            selected: Some("unrelated".into()),
            ..Live::default()
        };
        assert!(live.active());
        assert!(matches!(live.poll(None, &[]), Some(Err(_))));
        assert!(!live.active());
        assert!(live.feed().is_none());
        live.pending_autoconnect = Some(ConnectTarget::Port("uploaded".into()));
        live.stop();
        assert!(!live.active());
        assert!(live.poll(None, &[]).is_none());
    }

    #[test]
    fn usb_discovery_only_selects_a_single_free_port() {
        let live = Live {
            ports: ["first", "second"]
                .map(|port| ozton_v5::V5DeviceInfo {
                    kind: ozton_v5::DeviceKind::Controller,
                    system_port: port.into(),
                    user_port: None,
                })
                .to_vec(),
            ..Live::default()
        };
        assert!(live.only_available(&[]).is_none());
        assert_eq!(
            live.only_available(&["second".into()]).as_deref(),
            Some("first")
        );
        assert!(live
            .only_available(&["first".into(), "second".into()])
            .is_none());
    }

    #[test]
    fn no_control_without_an_acknowledged_controller_link() {
        use crate::workspaces::field::{Source, Workspace};
        let mut field = Workspace::default();
        let first = field.attach(Source::Usb(Live::default())).unwrap();
        let phone = field.add_phone("Tripod".into()).unwrap();
        assert_eq!(field.visible(), [first]);
        assert_eq!(field.add_phone("Tripod".into()).unwrap(), phone);
        assert!(field.live_targets(phone).is_empty());
        assert!(field.attach(Source::Usb(Live::default())).is_err());
        field.begin_live();
        let other = field.add_phone("Tripod".into()).unwrap();
        assert_ne!(field.session_id(phone), field.session_id(other));
        assert!(field.attach(Source::Usb(Live::default())).is_ok());
    }
}
