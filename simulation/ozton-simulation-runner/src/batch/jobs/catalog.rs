use ozton_log::{Decoder, Packet, Value as FieldValue};
use ozton_simulator::{
    competition::{AUTONOMOUS, DRIVER, RunMode},
    launch::Settings,
    local_socket::{UnixListener, UnixStream, temp_root},
    protocol::{CMD_RUN_MATCH, CMD_SET_COMP, CMD_SET_SPEED, CMD_USB_WRITE, MSG_SERIAL, SimSpeed},
};

use super::*;
use crate::{
    batch::rollout::process::Robot,
    recording::{SceneDecoder, SceneFrame},
};

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Routine {
    pub label: String,
    #[serde(flatten)]
    pub binding: Choice,
}

impl Routine {
    pub fn sole_label(entries: &[Self]) -> Option<&str> {
        let first = entries.first()?;
        entries
            .iter()
            .all(|entry| entry.label == first.label)
            .then_some(&first.label)
    }

    fn from_packet(packet: &Packet) -> Option<Self> {
        let field = |name| {
            packet.fields().find_map(|(key, value)| match value {
                FieldValue::Text(value) if key == name => Some(value.to_owned()),
                _ => None,
            })
        };
        let entry = Self {
            label: field("label")?,
            binding: Choice {
                setup: field("setup")?,
                alliance: field("alliance")?,
                side: field("side")?,
            },
        };
        (!entry.label.trim().is_empty()
            && !entry.label.contains(['\r', '\n'])
            && matches!(entry.binding.setup.as_str(), "skills" | "match")
            && matches!(entry.binding.alliance.as_str(), "blue" | "red")
            && matches!(entry.binding.side.as_str(), "left" | "right"))
        .then_some(entry)
    }
}

pub fn routes(root: &Path, rebuild: bool) -> Result<Vec<Routine>, RunError> {
    let cancel = CancellationToken::new();
    Ok(binary::prepare(root, &cancel, rebuild, |_| {})?
        .routes
        .clone())
}

impl Binary {
    pub(super) fn discover_routes(
        &self,
        root: &Path,
        cancel: &CancellationToken,
    ) -> Result<Vec<Routine>, RunError> {
        self.verify()?;
        let _slot = budget::acquire(cancel)?;
        let dir = tempfile::Builder::new()
            .prefix("ozton-routes-")
            .tempdir_in(temp_root())?;
        let socket_path = dir.path().join("ipc.sock");
        let listener = UnixListener::bind(&socket_path)?;
        listener.set_nonblocking(true)?;
        let mut settings = Settings::default();
        for (key, value) in [
            ("OZTON_SIM_MODE", "disabled"),
            ("OZTON_SIM_FIELD", "empty"),
            ("OZTON_SIM_PLACEMENT", ""),
            ("OZTON_SIM_SPEED", "realtime"),
            ("OZTON_SIM_SCENE", "0"),
            ("OZTON_SIM_DISPLAY", "0"),
        ] {
            settings.set(key, value);
        }
        settings.set("OZTON_SIM_SOCKET", socket_path.to_string_lossy());
        let mut command = Command::new(&self.path);
        settings.configure_child(&mut command)?;
        command.current_dir(root).stdout(Stdio::null());
        let (_robot, mut stream) = Robot::connect(&mut command, listener, dir.path(), 0, || {
            cancel.is_cancelled()
        })?;
        let mut entries = Vec::new();
        exchange(
            &mut stream,
            b"routes\n",
            || cancel.is_cancelled(),
            |packet| {
                match packet.kind() {
                    "SIM_ROUTE" => {
                        let entry = Routine::from_packet(packet).ok_or_else(|| {
                            RunError::Sim("Invalid route description over virtual USB".into())
                        })?;
                        if entries.contains(&entry) {
                            return Err(RunError::Sim(format!(
                                "Duplicate route binding for {:?}",
                                entry.label
                            )));
                        }
                        entries.push(entry);
                    }
                    "SIM_ROUTES_END" => return Ok(true),
                    _ => {}
                }
                Ok(false)
            },
        )?;
        self.verify_project(root)?;
        Ok(entries)
    }
}

pub fn select_and_start(
    stream: &mut UnixStream,
    route: &Route,
    mode: RunMode,
    speed: SimSpeed,
    mut cancelled: impl FnMut() -> bool,
) -> Result<Vec<u8>, RunError> {
    let Some(choice) = &route.binding else {
        return Ok(Vec::new());
    };
    let line = format!(
        "select\t{}\t{}\t{}\t{}\n",
        choice.setup, choice.alliance, choice.side, route.label
    );
    if line.len() > 4097 || route.label.contains(['\r', '\n']) {
        return Err(RunError::Sim("Invalid virtual USB route selection".into()));
    }
    let captured = exchange(stream, line.as_bytes(), &mut cancelled, |packet| {
        if packet.kind() != "SIM_ROUTE_SELECTION" {
            return Ok(false);
        }
        if packet
            .fields()
            .any(|(key, value)| key == "accepted" && value == FieldValue::Bool(true))
        {
            Ok(true)
        } else {
            Err(RunError::Sim(format!(
                "Firmware rejected route {:?} while disabled",
                route.label
            )))
        }
    })?;
    if cancelled() {
        return Err(RunError::Sim("Simulation cancelled".into()));
    }
    stream.write_all(&encode_frame(CMD_SET_SPEED, &speed.encode()))?;
    match mode {
        RunMode::Autonomous => {
            stream.write_all(&encode_frame(CMD_SET_COMP, &[AUTONOMOUS as u8]))?
        }
        RunMode::Driver => stream.write_all(&encode_frame(CMD_SET_COMP, &[DRIVER as u8]))?,
        RunMode::Match(timing) => {
            stream.write_all(&encode_frame(CMD_RUN_MATCH, &serde_json::to_vec(&timing)?))?
        }
        RunMode::Disabled => {}
    }
    Ok(captured)
}

fn exchange(
    stream: &mut UnixStream,
    request: &[u8],
    mut cancelled: impl FnMut() -> bool,
    mut handle: impl FnMut(&Packet) -> Result<bool, RunError>,
) -> Result<Vec<u8>, RunError> {
    // The IMU calibrates on the simulated clock, even when Ultra runs below real time.
    let mut clock = ClockWatch {
        first_us: None,
        latest_us: None,
        advanced: Instant::now(),
    };
    let mut scene = SceneDecoder::default();
    stream.write_all(&encode_frame(CMD_USB_WRITE, request))?;
    let mut frames = FrameDecoder::with_capacity(16_384);
    let mut serial = Decoder::default();
    let mut bytes = [0; 16_384];
    let mut captured = Vec::new();
    loop {
        if clock.stalled(Instant::now()) {
            return Err(RunError::Sim(
                "Simulation clock stalled during virtual USB startup".into(),
            ));
        }
        if clock.elapsed() >= Duration::from_secs(10) {
            return Err(RunError::Sim(
                "Firmware did not answer on virtual USB after 10 simulated seconds while disabled"
                    .into(),
            ));
        }
        if cancelled() {
            return Err(RunError::Sim("Simulation cancelled".into()));
        }
        let count = match stream.read(&mut bytes) {
            Ok(0) => {
                return Err(RunError::Sim(
                    "Firmware disconnected before answering on virtual USB".into(),
                ));
            }
            Ok(count) => count,
            Err(error)
                if matches!(
                    error.kind(),
                    ErrorKind::Interrupted | ErrorKind::TimedOut | ErrorKind::WouldBlock
                ) =>
            {
                continue;
            }
            Err(error) => return Err(error.into()),
        };
        if captured.len() + count > 64 * 1024 * 1024 {
            return Err(RunError::Sim(
                "Too much telemetry before virtual USB replied".into(),
            ));
        }
        captured.extend_from_slice(&bytes[..count]);
        frames.push(&bytes[..count]);
        while let Some((kind, body)) = frames.next_telemetry()? {
            if let Some(group) = scene.receive(kind, body)?
                && let Some(SceneFrame::Truth(snapshot)) = group.frame
            {
                clock.observe(snapshot.time_us, Instant::now());
            }
            if kind == MSG_SERIAL {
                serial.push(body);
                for packet in serial.by_ref() {
                    if handle(&packet)? {
                        return Ok(captured);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests;
