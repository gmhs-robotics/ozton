use std::{
    sync::{Arc, Mutex, mpsc},
    thread,
    time::{Duration, Instant},
};

use ozton_diagnostics::wire::{Decoder, USB_PREFIX, Value};
use vex_v5_serial::{
    Connection,
    protocol::cdc2::controller::{UserDataPacket, UserDataPayload, UserDataReplyPacket},
    serial::{SerialDevice, find_devices},
};

const POLL_INTERVAL: Duration = Duration::from_millis(35);
const REPLY_TIMEOUT: Duration = Duration::from_millis(300);

#[derive(Clone, Copy)]
pub(super) struct Sample {
    pub position: [f32; 3],
    pub trusted: bool,
    pub received: Instant,
}

pub(super) fn scan() -> mpsc::Receiver<Result<Vec<String>, String>> {
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        let result = find_devices()
            .map(|devices| {
                let mut ports: Vec<String> = devices
                    .into_iter()
                    .filter_map(|d| match d {
                        SerialDevice::Controller { system_port } => Some(system_port),
                        _ => None,
                    })
                    .collect();
                ports.sort();
                ports.dedup();
                ports
            })
            .map_err(|e| format!("Controller discovery failed. {e}"));
        let _ = tx.send(result);
    });
    rx
}

pub(super) enum Event {
    Opened,
    Closed(Result<(), String>),
}

pub(super) struct Stream {
    pub port: String,
    pub events: mpsc::Receiver<Event>,
    pub latest: Arc<Mutex<Option<Sample>>>,
    stop: Option<mpsc::Sender<()>>,
}

impl Stream {
    pub fn open(port: String) -> Self {
        let (send, events) = mpsc::channel();
        let (stop, cancel) = mpsc::channel();
        let latest = Arc::new(Mutex::new(None));
        let sample = Arc::clone(&latest);
        let system_port = port.clone();
        thread::spawn(move || {
            let run = || -> Result<(), String> {
                let rt = tokio::runtime::Builder::new_current_thread()
                    .enable_all()
                    .build()
                    .map_err(|e| e.to_string())?;
                rt.block_on(async {
                    let device = SerialDevice::Controller { system_port };
                    let mut serial = device.connect(REPLY_TIMEOUT).map_err(|e| e.to_string())?;
                    if send.send(Event::Opened).is_err() {
                        return Ok(());
                    }
                    let mut lines = PoseLines::default();
                    loop {
                        if !matches!(cancel.try_recv(), Err(mpsc::TryRecvError::Empty)) {
                            return Ok(());
                        }
                        let reply = serial
                            .handshake::<UserDataReplyPacket>(
                                REPLY_TIMEOUT,
                                1,
                                UserDataPacket::new(UserDataPayload {
                                    channel: 1,
                                    write: None,
                                }),
                            )
                            .await
                            .map_err(|e| e.to_string())?;
                        let reply = reply.payload.map_err(|e| e.to_string())?;
                        if let Some(data) = reply.data {
                            if let Some(pose) = lines.push(&data) {
                                if let Ok(mut latest) = sample.lock() {
                                    *latest = Some(pose);
                                }
                            }
                        }
                        tokio::time::sleep(POLL_INTERVAL).await;
                    }
                })
            };
            let result = run();
            let _ = send.send(Event::Closed(result));
        });
        Self {
            port,
            events,
            latest,
            stop: Some(stop),
        }
    }

    pub fn disconnect(&mut self) {
        self.stop.take();
    }

    pub fn stopping(&self) -> bool {
        self.stop.is_none()
    }
}

#[derive(Default)]
struct PoseLines {
    line: String,
}

impl PoseLines {
    fn push(&mut self, text: &str) -> Option<Sample> {
        let mut latest = None;
        for chunk in text.split_inclusive('\n') {
            // The pose frame is under 224 ASCII bytes. Bound unrelated stdout too.
            self.line.push_str(chunk);
            if chunk.ends_with('\n') {
                if let Some(sample) = self.decode_line() {
                    latest = Some(sample);
                }
                self.line.clear();
            } else if self.line.len() > 512 {
                self.line.clear();
            }
        }
        latest
    }

    fn decode_line(&self) -> Option<Sample> {
        let (_, hex) = self.line.rsplit_once(USB_PREFIX)?;
        let hex = hex.trim_end();
        if !hex.is_ascii() || hex.len() % 2 != 0 || hex.len() > 224 {
            return None;
        }
        let bytes: Vec<_> = (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16))
            .collect::<Result<_, _>>()
            .ok()?;
        let mut decoder = Decoder::default();
        decoder.push(&bytes);
        let frame = decoder
            .next()
            .filter(|p| p.kind() == "LIVE_POSE" && p.bytes() == bytes)?;
        let mut position = [f32::NAN; 3];
        let mut trusted = false;
        for field in frame.fields() {
            match field {
                ("x_m", Value::Number(x)) => position[0] = x as f32,
                ("y_m", Value::Number(y)) => position[1] = y as f32,
                ("heading_rad", Value::Number(h)) => position[2] = h as f32,
                ("trusted", Value::Bool(value)) => trusted = value,
                _ => {}
            }
        }
        position.iter().all(|x| x.is_finite()).then(|| Sample {
            position,
            trusted,
            received: Instant::now(),
        })
    }
}

#[cfg(test)]
#[test]
fn reads_pose_from_controller_chunks_with_console_noise() {
    use std::fmt::Write;
    let mut packet = Vec::new();
    ozton_diagnostics::wire::encode(
        &mut packet,
        "LIVE_POSE",
        None,
        [
            ("x_m", Value::Number(0.25)),
            ("y_m", Value::Number(-0.5)),
            ("heading_rad", Value::Number(1.25)),
            ("trusted", Value::Bool(true)),
        ],
    )
    .unwrap();
    let mut line = format!("console message\npartial message {USB_PREFIX}");
    for byte in packet {
        write!(line, "{byte:02x}").unwrap();
    }
    line.push('\n');
    let mut decoder = PoseLines::default();
    assert!(decoder.push(&line[..47]).is_none());
    let sample = decoder.push(&line[47..]).unwrap();
    assert!(sample.trusted);
    assert_eq!(sample.position, [0.25, -0.5, 1.25]);
}
