use std::{
    collections::VecDeque,
    fs::{File, OpenOptions},
    io::{BufWriter, Write},
    path::{Path, PathBuf},
    sync::{Arc, Mutex, mpsc},
    thread,
    time::{Duration, Instant},
};

use ozton_diagnostics::wire::{self, Packet, Value, transport::Receiver};
use vex_v5_serial::{
    Connection,
    protocol::{
        Decode, DecodeError,
        cdc::cmds::USER_CDC,
        cdc2::{
            Cdc2ReplyPacket,
            controller::{UserDataPacket, UserDataPayload},
            ecmds::USER_READ,
        },
    },
    serial::{SerialDevice, find_devices},
};

const POLL_INTERVAL: Duration = Duration::from_millis(5);
const REPLY_TIMEOUT: Duration = Duration::from_millis(300);
const CONTROLLER_REPLY_TIMEOUT: Duration = Duration::from_millis(900);
const RETRY_MIN: Duration = Duration::from_millis(100);
const RETRY_MAX: Duration = Duration::from_secs(2);

// The pinned serial library reports "Packet timeout" for missing USER_READ replies.
fn packet_timeout(error: &impl std::fmt::Display) -> bool {
    error.to_string().eq_ignore_ascii_case("Packet timeout")
}
#[derive(Default)]
struct LinkRetry {
    consecutive: u32,
}
impl LinkRetry {
    fn missed(&mut self) -> Duration {
        self.consecutive = self.consecutive.saturating_add(1);
        RETRY_MIN
            .saturating_mul(1 << (self.consecutive - 1).min(5))
            .min(RETRY_MAX)
    }
    fn received(&mut self) -> u32 {
        std::mem::take(&mut self.consecutive)
    }
}
const VIEW_INTERVAL: Duration = Duration::from_millis(350);
const VIEW_ROWS: usize = 120_000;

#[derive(Default)]
pub(crate) struct View {
    pub rows: u64,
    pub bytes: u64,
    pub rejected: u64,
    pub session: Arc<crate::log::Session>,
    pub report: Arc<serde_json::Value>,
}

#[derive(Default)]
struct Window {
    rows: VecDeque<crate::log::Row>,
    registration: Option<crate::log::Row>,
    path_reference: Vec<crate::log::Row>,
    total: usize,
}

impl Window {
    fn push(&mut self, packet: &Packet) {
        self.total += 1;
        let row = crate::log::Row::from_packet(packet, self.total);
        if row.kind == "LOCALIZATION_REGISTER" {
            self.registration = Some(row.clone());
            self.path_reference.clear();
        }
        if row.kind == "PATH_PLAN" {
            self.path_reference.clear();
        }
        if matches!(row.kind.as_str(), "PATH_PLAN" | "PATH_SAMPLE")
            && self.path_reference.len() < 256
        {
            self.path_reference.push(row.clone());
        }
        if self.rows.len() == VIEW_ROWS {
            self.rows.pop_front();
        }
        self.rows.push_back(row);
    }

    fn snapshot(&self, bytes: u64, rejected: u64) -> View {
        let mut rows: Vec<_> = self.rows.iter().cloned().collect();
        if let Some(registration) = &self.registration {
            if rows.first().is_some_and(|r| r.line > registration.line) {
                rows.insert(0, registration.clone());
            }
        }
        let first_window_line = self.rows.front().map_or(0, |r| r.line);
        rows.extend(
            self.path_reference
                .iter()
                .filter(|r| r.line < first_window_line)
                .cloned(),
        );
        rows.sort_by_key(|r| r.line);
        let session = Arc::new(crate::log::Session::from_rows(rows, rejected as usize));
        let report = Arc::new(ozton_analysis::analysis::summary(&session));
        View {
            rows: self.total as u64,
            bytes,
            rejected,
            session,
            report,
        }
    }
}

#[derive(Clone, Copy)]
pub(super) struct Sample {
    pub position: [f32; 3],
    pub trusted: bool,
    pub received: Instant,
}

pub(super) fn scan() -> mpsc::Receiver<Result<Vec<ozton_v5::V5DeviceInfo>, String>> {
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        let result = ozton_v5::connection::list_devices()
            .map(|devices| {
                let mut known: Vec<_> = devices
                    .into_iter()
                    .filter(|d| {
                        matches!(
                            d.kind,
                            ozton_v5::DeviceKind::Brain | ozton_v5::DeviceKind::Controller
                        )
                    })
                    .collect();
                known.sort_by(|a, b| a.system_port.cmp(&b.system_port));
                known.dedup_by(|a, b| a.system_port == b.system_port);
                known
            })
            .map_err(|e| format!("Controller discovery failed. {e}"));
        match &result {
            Ok(devices) => {
                let labels: Vec<String> =
                    devices.iter().map(ozton_v5::V5DeviceInfo::label).collect();
                crate::desktop_journal::event(
                    "INFO",
                    "usb",
                    format!("discovered devices: {labels:?}"),
                );
            }
            Err(error) => crate::desktop_journal::event("ERROR", "usb", error),
        }
        let _ = tx.send(result);
    });
    rx
}

pub(super) enum Event {
    Opened,
    Retrying,
    Recovered,
    Closed(Result<(), String>),
}

pub(super) struct Stream {
    pub port: String,
    pub events: mpsc::Receiver<Event>,
    pub latest: Arc<Mutex<Option<Sample>>>,
    pub view: Arc<Mutex<Arc<View>>>,
    pub capture: PathBuf,
    stop: Option<mpsc::Sender<()>>,
}

impl Stream {
    pub fn open(port: String, capture: PathBuf) -> Self {
        let (send, events) = mpsc::channel();
        let (stop, cancel) = mpsc::channel();
        let latest = Arc::new(Mutex::new(None));
        let sample = Arc::clone(&latest);
        let system_port = port.clone();
        let view = Arc::new(Mutex::new(Arc::new(View::default())));
        let published = Arc::clone(&view);
        let capture_path = capture.clone();
        thread::spawn(move || {
            crate::desktop_journal::event(
                "INFO",
                "usb",
                format!("opening port={system_port} capture={}", capture.display()),
            );
            let run = || -> Result<(), String> {
                let rt = tokio::runtime::Builder::new_current_thread()
                    .enable_all()
                    .build()
                    .map_err(|e| e.to_string())?;
                rt.block_on(async {
                    let device = find_devices().map_err(|e| e.to_string())?.into_iter().find(|d| match d {
                        SerialDevice::Controller { system_port: p } | SerialDevice::Brain { system_port: p, .. } => p == &system_port,
                        _ => false,
                    }).ok_or("Selected V5 device disappeared")?;
                    let direct = matches!(&device, SerialDevice::Brain { .. });
                    let reply_timeout = if direct { REPLY_TIMEOUT } else { CONTROLLER_REPLY_TIMEOUT };
                    let mut serial = Some(
                        device
                            .connect(reply_timeout)
                            .map_err(|e| format!("opening USB device: {e}"))?,
                    );
                    let mut recording = Capture::open(&capture).map_err(|e| e.to_string())?;
                    crate::desktop_journal::event("INFO", "usb", format!("opened direct_brain={direct}"));
                    if send.send(Event::Opened).is_err() {
                        return Ok(());
                    }
                    let mut buffer = [0u8; 4096];
                    let mut last_sync = Instant::now();
                    let mut last_view = Instant::now();
                    let mut last_diagnostic = Instant::now();
                    let mut raw_bytes = 0u64;
                    let mut timeouts = 0u64;
                    let mut polls = 0u64;
                    let mut nonempty = 0u64;
                    let mut padding = 0u64;
                    let mut peak_chunk = 0usize;
                    let mut poses = 0u64;
                    let mut last_pose_time: Option<Instant> = None;
                    let mut interval_bytes = 0u64;
                    let mut retry = LinkRetry::default();
                    let mut direct_eofs = 0u32;
                    loop {
                        if !matches!(cancel.try_recv(), Err(mpsc::TryRecvError::Empty)) {
                            recording.finish().map_err(|e| e.to_string())?;
                            if let Ok(mut view) = published.lock() { *view = Arc::new(recording.snapshot()); }
                            return Ok(());
                        }
                        let mut backoff = POLL_INTERVAL;
                        let data = if direct {
                            if serial.is_none() {
                                let found = find_devices().ok().and_then(|devices| {
                                    devices
                                        .iter()
                                        .find(|d| matches!(d, SerialDevice::Brain { system_port: p, .. } if p == &system_port))
                                        .or_else(|| devices.iter().find(|d| matches!(d, SerialDevice::Brain { .. })))
                                        .cloned()
                                });
                                if let Some(dev) = found {
                                    match dev.connect(reply_timeout) {
                                        Ok(conn) => {
                                            serial = Some(conn);
                                            direct_eofs = 0;
                                            let missed = retry.received();
                                            crate::desktop_journal::event("INFO", "usb", format!("direct Brain USB reconnected after {missed} attempt(s)"));
                                            let _ = send.send(Event::Recovered);
                                        }
                                        Err(_) => {
                                            backoff = retry.missed();
                                        }
                                    }
                                } else {
                                    backoff = retry.missed();
                                }
                                Vec::new()
                            } else {
                                let read_res = {
                                    let conn = serial.as_mut().unwrap();
                                    tokio::time::timeout(REPLY_TIMEOUT, conn.read_user(&mut buffer)).await
                                };
                                match read_res {
                                    Ok(Ok(n)) if n > 0 => {
                                        direct_eofs = 0;
                                        if retry.received() > 0 {
                                            let _ = send.send(Event::Recovered);
                                        }
                                        buffer[..n].to_vec()
                                    }
                                    Ok(Ok(_)) => {
                                        direct_eofs = direct_eofs.saturating_add(1);
                                        if direct_eofs >= 5 {
                                            serial = None;
                                            direct_eofs = 0;
                                            backoff = retry.missed();
                                            if let Ok(mut latest) = sample.lock() { *latest = None; }
                                            let _ = send.send(Event::Retrying);
                                            crate::desktop_journal::event("WARN", "usb", "direct Brain USB stream hit EOF; reconnecting");
                                        }
                                        Vec::new()
                                    }
                                    Ok(Err(e)) if packet_timeout(&e) => {
                                        timeouts += 1;
                                        Vec::new()
                                    }
                                    Ok(Err(e)) => {
                                        serial = None;
                                        direct_eofs = 0;
                                        backoff = retry.missed();
                                        if let Ok(mut latest) = sample.lock() { *latest = None; }
                                        let _ = send.send(Event::Retrying);
                                        crate::desktop_journal::event("WARN", "usb", format!("direct Brain read error ({e}); reconnecting"));
                                        Vec::new()
                                    }
                                    Err(_) => {
                                        timeouts += 1;
                                        Vec::new()
                                    }
                                }
                            }
                        } else {
                            let result = serial.as_mut().unwrap().handshake::<RawReply>(
                                reply_timeout,
                                1,
                                UserDataPacket::new(UserDataPayload { channel: 1, write: None }),
                            ).await;
                            match result {
                                Ok(reply) => {
                                    let reply = reply.payload.map_err(|e| format!("controller USER_READ rejected: {e}"))?;
                                    let missed = retry.received();
                                    if missed > 0 {
                                        crate::desktop_journal::event("INFO", "usb", format!("controller USER_READ recovered after {missed} timeout(s), total={timeouts}"));
                                        let _ = send.send(Event::Recovered);
                                    }
                                    reply.data
                                }
                                Err(error) if packet_timeout(&error) => {
                                    timeouts += 1;
                                    backoff = retry.missed();
                                    if retry.consecutive == 1 {
                                        if let Ok(mut latest) = sample.lock() { *latest = None; }
                                        let _ = send.send(Event::Retrying);
                                        crate::desktop_journal::event("WARN", "usb", format!("controller USER_READ timeout; keeping capture open, retrying in {} ms", backoff.as_millis()));
                                    } else if retry.consecutive.is_power_of_two() {
                                        crate::desktop_journal::event("WARN", "usb", format!("controller still waiting: consecutive={} total={timeouts}, retry in {} ms", retry.consecutive, backoff.as_millis()));
                                    }
                                    Vec::new()
                                }
                                Err(error) => return Err(format!("controller USER_READ failed: {error}")),
                            }
                        };
                        raw_bytes += data.len() as u64;
                        interval_bytes += data.len() as u64;
                        polls += 1;
                        if !data.is_empty() { nonempty += 1; }
                        padding += data.iter().filter(|&&byte| byte == 0).count() as u64;
                        peak_chunk = peak_chunk.max(data.len());
                        if let Some(pose) = recording.push(&data).map_err(|e| e.to_string())? {
                            poses += 1;
                            last_pose_time = Some(Instant::now());
                            if let Ok(mut latest) = sample.lock() { *latest = Some(pose); }
                        }
                        if last_diagnostic.elapsed() >= Duration::from_secs(5) {
                            let rate = interval_bytes as f64 / last_diagnostic.elapsed().as_secs_f64();
                            let pose_age_ms = last_pose_time.map(|t| t.elapsed().as_millis());
                            crate::desktop_journal::event("INFO", "usb", format!("port={system_port} raw_bytes={raw_bytes} rate_Bps={rate:.1} polls={polls} nonempty={nonempty} zero_padding={padding} max_chunk={peak_chunk} poses={poses} pose_age_ms={pose_age_ms:?} saved_bytes={} rows={} rejected={} timeouts={timeouts}", recording.bytes, recording.window.total, recording.receiver.rejected));
                            last_diagnostic = Instant::now();
                            interval_bytes = 0;
                        }
                        if last_view.elapsed() >= VIEW_INTERVAL {
                            recording.file.flush().map_err(|e| e.to_string())?;
                            let next = Arc::new(recording.snapshot());
                            if let Ok(mut view) = published.lock() { *view = next; }
                            last_view = Instant::now();
                        }
                        if last_sync.elapsed() >= Duration::from_secs(1) {
                            recording.checkpoint().map_err(|e| e.to_string())?;
                            last_sync = Instant::now();
                        }
                        if !direct || data.is_empty() {
                            let until = Instant::now() + backoff;
                            while Instant::now() < until {
                                if !matches!(cancel.try_recv(), Err(mpsc::TryRecvError::Empty)) {
                                    recording.finish().map_err(|e| e.to_string())?;
                                    if let Ok(mut view) = published.lock() { *view = Arc::new(recording.snapshot()); }
                                    return Ok(());
                                }
                                tokio::time::sleep(until.saturating_duration_since(Instant::now()).min(Duration::from_millis(50))).await;
                            }
                        }
                    }
                })
            };
            let result = run();
            match &result {
                Ok(()) => crate::desktop_journal::event(
                    "INFO",
                    "usb",
                    format!("closed port={system_port} capture={}", capture.display()),
                ),
                Err(error) => crate::desktop_journal::event(
                    "ERROR",
                    "usb",
                    format!("port={system_port} capture={}: {error}", capture.display()),
                ),
            }
            let _ = send.send(Event::Closed(result));
        });
        Self {
            port,
            events,
            latest,
            view,
            capture: capture_path,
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

// The upstream reply decodes stdout as a NUL-terminated UTF-8 String.
// Decode the same CDC packet as bytes instead; the envelope tolerates padding.
struct RawPayload {
    data: Vec<u8>,
}
impl Decode for RawPayload {
    fn decode(data: &mut &[u8]) -> Result<Self, DecodeError> {
        let _channel = u8::decode(data)?;
        let bytes = data.to_vec();
        *data = &[];
        Ok(Self { data: bytes })
    }
}
type RawReply = Cdc2ReplyPacket<USER_CDC, USER_READ, RawPayload>;

struct Capture {
    receiver: Receiver,
    file: BufWriter<File>,
    window: Window,
    bytes: u64,
}
impl Capture {
    fn open(path: &Path) -> std::io::Result<Self> {
        let mut file = BufWriter::new(OpenOptions::new().write(true).create_new(true).open(path)?);
        file.write_all(wire::FILE_HEADER)?;
        file.flush()?;
        Ok(Self {
            receiver: Receiver::default(),
            file,
            window: Window::default(),
            bytes: wire::FILE_HEADER.len() as u64,
        })
    }
    fn push(&mut self, data: &[u8]) -> std::io::Result<Option<Sample>> {
        let mut result = Ok(());
        let mut latest = None;
        let file = &mut self.file;
        let window = &mut self.window;
        let bytes = &mut self.bytes;
        let rejected = self.receiver.rejected;
        self.receiver.push(data, |packet| {
            if result.is_ok() {
                result = file.write_all(packet.bytes());
                if result.is_ok() {
                    *bytes += packet.bytes().len() as u64;
                    window.push(&packet);
                }
            }
            if let Some(pose) = pose(&packet) {
                latest = Some(pose);
            }
        });
        result?;
        let lost = self.receiver.rejected.saturating_sub(rejected);
        if lost > 0 {
            let mut gap = Vec::new();
            wire::encode(
                &mut gap,
                "USB_GAP",
                None,
                [("corrupt_frames", Value::Unsigned(lost))],
            )?;
            self.file.write_all(&gap)?;
            self.bytes += gap.len() as u64;
        }
        Ok(latest)
    }
    fn snapshot(&self) -> View {
        self.window.snapshot(self.bytes, self.receiver.rejected)
    }
    fn checkpoint(&mut self) -> std::io::Result<()> {
        self.file.flush()?;
        self.file.get_ref().sync_data()
    }
    fn finish(&mut self) -> std::io::Result<()> {
        self.checkpoint()
    }
}
impl Drop for Capture {
    fn drop(&mut self) {
        if let Err(error) = self.checkpoint() {
            crate::desktop_journal::event(
                "ERROR",
                "usb",
                format!("final capture checkpoint: {error}"),
            );
        }
        crate::desktop_journal::event(
            "INFO",
            "usb",
            format!(
                "capture finalized bytes={} rows={} rejected={}",
                self.bytes, self.window.total, self.receiver.rejected
            ),
        );
    }
}

fn pose(frame: &Packet) -> Option<Sample> {
    if frame.kind() != "ROBOT_POSE" {
        return None;
    }
    let mut position = [f32::NAN; 3];
    let mut trusted = false;
    let mut from_robot = false;
    for field in frame.fields() {
        match field {
            ("source", Value::Text("robot")) => from_robot = true,
            ("x_m", Value::Number(x)) => position[0] = x as f32,
            ("y_m", Value::Number(y)) => position[1] = y as f32,
            ("heading_rad", Value::Number(h)) => position[2] = h as f32,
            ("trusted", Value::Bool(value)) => trusted = value,
            _ => {}
        }
    }
    (from_robot && position.iter().all(|x| x.is_finite())).then(|| Sample {
        position,
        trusted,
        received: Instant::now(),
    })
}

#[cfg(test)]
#[test]
fn capture_matches_sd_recording_byte_for_byte() {
    let directory = tempfile::tempdir().unwrap();
    let path = directory.path().join("capture.log");
    let mut capture = Capture::open(&path).unwrap();
    let mut frame = Vec::new();
    wire::encode(
        &mut frame,
        "ROBOT_POSE",
        None,
        [
            ("source", Value::Text("robot")),
            ("x_m", Value::Number(0.25)),
            ("y_m", Value::Number(-0.5)),
            ("heading_rad", Value::Number(1.25)),
            ("trusted", Value::Bool(true)),
        ],
    )
    .unwrap();
    let mut envelope = Vec::new();
    wire::transport::wrap(&frame, &mut envelope);
    let mut sample = None;
    for chunk in envelope.chunks(3) {
        sample = capture.push(chunk).unwrap().or(sample);
        capture.push(&[0]).unwrap();
    }
    assert_eq!(sample.unwrap().position, [0.25, -0.5, 1.25]);
    assert_eq!(capture.snapshot().rows, 1);
    assert_eq!(capture.snapshot().session.rows[0].kind, "ROBOT_POSE");
    capture.finish().unwrap();
    let mut expected = wire::FILE_HEADER.to_vec();
    expected.extend_from_slice(&frame);
    assert_eq!(std::fs::read(path).unwrap(), expected);
}

#[cfg(test)]
#[test]
fn controller_retry_backs_off_and_resets_on_reply() {
    let mut retry = LinkRetry::default();
    assert_eq!(retry.missed(), Duration::from_millis(100));
    assert_eq!(retry.missed(), Duration::from_millis(200));
    for _ in 0..12 {
        retry.missed();
    }
    assert_eq!(retry.missed(), RETRY_MAX);
    assert_eq!(retry.received(), 15);
    assert_eq!(retry.missed(), RETRY_MIN);
    assert!(packet_timeout(&"Packet timeout"));
    assert!(!packet_timeout(&"USB device disconnected"));
}
